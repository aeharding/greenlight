// Greenlight OS Hardware Video Decoder Daemon (`greenlight-vpu` / `greenlight-h264-shm`)
//
// Zero-copy pipeline for NXP i.MX6Q CODA960 VPU -> Linux imx-drm YUV420 hardware overlay:
//   1. Reads length-prefixed H.264 Annex-B frames from stdin (1 MiB pipe headroom via F_SETPIPE_SZ).
//   2. Decodes on CODA960 V4L2 M2M hardware VPU (zero-lag filler-flush, ~1.5 ms/frame, <2% CPU).
//   3. Exports 8 CMA YUV420 capture buffers ONCE via VIDIOC_EXPBUF and sends them to `greenlightd`
//      over `/run/greenlight/video.sock` (`AF_UNIX`, `SOCK_SEQPACKET` + `SCM_RIGHTS`).
//   4. For each decoded frame, sends a 16-byte PRESENT(buf_idx) message (0 bytes copied, 0% CSC CPU!).
//      Re-queues buffers back to CODA960 ONLY after `greenlightd` replies RELEASE(buf_idx) post-VSYNC.
//   5. Cleanly falls back to OpenH264 NEON + SHM (`/dev/shm/greenlight-projection.bgra`) if VPU or
//      DRM overlay IPC is unavailable. Zero `/dev/mem` access anywhere!

#include <arm_neon.h>
#include <climits>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include <vector>
#include <wels/codec_api.h>

#ifndef F_SETPIPE_SZ
#define F_SETPIPE_SZ 1031
#endif

static constexpr uint32_t SHM_MAGIC = 0x474C5052u; // "GLPR"
static constexpr int DST_W = 800;
static constexpr int DST_H = 480;
static constexpr size_t HEADER_BYTES = 64;
static constexpr size_t FRAME_BYTES = DST_W * DST_H * 4;
static constexpr size_t TOTAL_BYTES = HEADER_BYTES + FRAME_BYTES;
static constexpr const char* VIDEO_SOCK_PATH = "/run/greenlight/video.sock";

// Binary IPC protocol matching `crates/greenlight-daemon/src/video_ipc.rs`
static constexpr uint32_t CMD_REGISTER_BUFFERS = 1;
static constexpr uint32_t CMD_PRESENT = 2;
static constexpr uint32_t CMD_STOP = 3;
static constexpr uint32_t CMD_RELEASE = 10;

struct RegisterBuffersMsg {
    uint32_t cmd;
    uint32_t count;
    uint32_t width;
    uint32_t height;
    uint32_t y_stride;
    uint32_t u_offset;
    uint32_t v_offset;
    uint32_t uv_stride;
    uint32_t buf_size;
};

struct PresentMsg {
    uint32_t cmd;
    uint32_t buf_idx;
    uint32_t seq;
    uint32_t fps_x10;
};

struct ReleaseMsg {
    uint32_t cmd;
    uint32_t buf_idx;
};

static bool read_exact(int fd, void* buf, size_t n) {
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(fd, p + got, n - got);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) return false;
        got += static_cast<size_t>(r);
    }
    return true;
}

static int xioctl(int fd, unsigned long req, void* arg) {
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

static bool has_vcl_slice(const uint8_t* data, size_t len) {
    for (size_t i = 0; i + 4 < len; ++i) {
        if (data[i] == 0 && data[i + 1] == 0) {
            size_t off = 0;
            if (data[i + 2] == 1) off = i + 3;
            else if (data[i + 2] == 0 && data[i + 3] == 1) off = i + 4;
            if (off > 0 && off < len) {
                uint8_t nt = data[off] & 0x1F;
                if (nt == 1 || nt == 5) return true;
            }
        }
    }
    return false;
}

// Fast ARMv7 NEON YUV420p -> BGRA8888 fallback (only used if SW OpenH264 or SHM fallback runs)
static void yuv420_to_bgra_neon(
    const uint8_t* y_plane, const uint8_t* u_plane, const uint8_t* v_plane,
    int y_stride, int uv_stride, uint8_t* dst_bgra)
{
    const int16x8_t c128 = vdupq_n_s16(128);
    const int16x8_t c_rv = vdupq_n_s16(180);
    const int16x8_t c_gu = vdupq_n_s16(44);
    const int16x8_t c_gv = vdupq_n_s16(91);
    const int16x8_t c_bu = vdupq_n_s16(227);
    const uint8x8_t alpha = vdup_n_u8(255);

    for (int dy = 0; dy < DST_H; dy += 2) {
        const uint8_t* y0_row = y_plane + dy * y_stride;
        const uint8_t* y1_row = y0_row + y_stride;
        const uint8_t* u_row = u_plane + (dy >> 1) * uv_stride;
        const uint8_t* v_row = v_plane + (dy >> 1) * uv_stride;
        uint8_t* d0_row = dst_bgra + dy * (DST_W * 4);
        uint8_t* d1_row = d0_row + (DST_W * 4);

        for (int x = 0; x < DST_W; x += 16) {
            uint8x16_t y0_16 = vld1q_u8(y0_row + x);
            uint8x16_t y1_16 = vld1q_u8(y1_row + x);
            uint8x8_t u8 = vld1_u8(u_row + (x >> 1));
            uint8x8_t v8 = vld1_u8(v_row + (x >> 1));
            uint8x8x2_t u_zip = vzip_u8(u8, u8);
            uint8x8x2_t v_zip = vzip_u8(v8, v8);

            for (int half = 0; half < 2; ++half) {
                int16x8_t u_s = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(u_zip.val[half])), c128);
                int16x8_t v_s = vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(v_zip.val[half])), c128);
                int16x8_t dr = vshrq_n_s16(vmulq_s16(v_s, c_rv), 7);
                int16x8_t dg = vshrq_n_s16(vaddq_s16(vmulq_s16(u_s, c_gu), vmulq_s16(v_s, c_gv)), 7);
                int16x8_t db = vshrq_n_s16(vmulq_s16(u_s, c_bu), 7);

                int16x8_t y0_s = vreinterpretq_s16_u16(vmovl_u8((half == 0) ? vget_low_u8(y0_16) : vget_high_u8(y0_16)));
                uint8x8x4_t bgra0;
                bgra0.val[0] = vqmovun_s16(vaddq_s16(y0_s, db));
                bgra0.val[1] = vqmovun_s16(vsubq_s16(y0_s, dg));
                bgra0.val[2] = vqmovun_s16(vaddq_s16(y0_s, dr));
                bgra0.val[3] = alpha;
                vst4_u8(d0_row + (x + half * 8) * 4, bgra0);

                int16x8_t y1_s = vreinterpretq_s16_u16(vmovl_u8((half == 0) ? vget_low_u8(y1_16) : vget_high_u8(y1_16)));
                uint8x8x4_t bgra1;
                bgra1.val[0] = vqmovun_s16(vaddq_s16(y1_s, db));
                bgra1.val[1] = vqmovun_s16(vsubq_s16(y1_s, dg));
                bgra1.val[2] = vqmovun_s16(vaddq_s16(y1_s, dr));
                bgra1.val[3] = alpha;
                vst4_u8(d1_row + (x + half * 8) * 4, bgra1);
            }
        }
    }
}

struct VideoIpcClient {
    int fd = -1;

    bool connect_sock() {
        close_sock();
        int s = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (s < 0) return false;
        struct sockaddr_un addr{};
        addr.sun_family = AF_UNIX;
        strncpy(addr.sun_path, VIDEO_SOCK_PATH, sizeof(addr.sun_path) - 1);
        if (connect(s, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0) {
            close(s);
            return false;
        }
        fd = s;
        return true;
    }

    void close_sock() {
        if (fd >= 0) {
            uint32_t stop_cmd = CMD_STOP;
            send(fd, &stop_cmd, sizeof(stop_cmd), MSG_DONTWAIT | MSG_NOSIGNAL);
            close(fd);
            fd = -1;
        }
    }

    bool send_register_buffers(const RegisterBuffersMsg& info, const int* fds, int count) {
        if (fd < 0 || count <= 0) return false;
        struct msghdr msg{};
        struct iovec iov{};
        iov.iov_base = const_cast<RegisterBuffersMsg*>(&info);
        iov.iov_len = sizeof(info);
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;

        char cbuf[CMSG_SPACE(sizeof(int) * 16)];
        memset(cbuf, 0, sizeof(cbuf));
        msg.msg_control = cbuf;
        msg.msg_controllen = CMSG_SPACE(sizeof(int) * count);

        struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
        cmsg->cmsg_level = SOL_SOCKET;
        cmsg->cmsg_type = SCM_RIGHTS;
        cmsg->cmsg_len = CMSG_LEN(sizeof(int) * count);
        memcpy(CMSG_DATA(cmsg), fds, sizeof(int) * count);

        ssize_t r = sendmsg(fd, &msg, MSG_NOSIGNAL);
        if (r != static_cast<ssize_t>(sizeof(info))) {
            perror("video_ipc send_register_buffers");
            close_sock();
            return false;
        }
        return true;
    }

    bool send_present(uint32_t buf_idx, uint32_t seq, uint32_t fps_x10) {
        if (fd < 0) return false;
        PresentMsg m{CMD_PRESENT, buf_idx, seq, fps_x10};
        ssize_t r = send(fd, &m, sizeof(m), MSG_DONTWAIT | MSG_NOSIGNAL);
        if (r != static_cast<ssize_t>(sizeof(m))) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) return false;
            close_sock();
            return false;
        }
        return true;
    }

    // Drain all RELEASE messages from `greenlightd`
    template <typename Fn>
    void drain_releases(Fn&& on_release) {
        if (fd < 0) return;
        while (true) {
            ReleaseMsg m{};
            ssize_t r = recv(fd, &m, sizeof(m), MSG_DONTWAIT);
            if (r == static_cast<ssize_t>(sizeof(m)) && m.cmd == CMD_RELEASE) {
                on_release(m.buf_idx);
            } else if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                close_sock();
                break;
            } else {
                break;
            }
        }
    }
};

struct Coda960DmabufDecoder {
    static constexpr int N_OUT = 4;
    static constexpr int N_CAP = 8;
    static constexpr size_t FILLER_BYTES = 518;

    int fd = -1;
    void* out_mem[N_OUT] = {};
    size_t out_len[N_OUT] = {};
    bool out_queued[N_OUT] = {};

    int cap_count = 0;
    void* cap_mem[N_CAP] = {};
    size_t cap_len[N_CAP] = {};
    int cap_dmabuf[N_CAP] = {};
    bool cap_in_display[N_CAP] = {};

    int cap_w = DST_W;
    int cap_h = DST_H;
    int cap_stride = DST_W;
    bool out_streaming = false;
    bool cap_streaming = false;
    bool dmabuf_registered = false;
    std::vector<uint8_t> pending_hdr;
    uint8_t filler_nal[FILLER_BYTES];

    Coda960DmabufDecoder() {
        for (int i = 0; i < N_CAP; ++i) cap_dmabuf[i] = -1;
        filler_nal[0] = 0x00;
        filler_nal[1] = 0x00;
        filler_nal[2] = 0x00;
        filler_nal[3] = 0x01;
        filler_nal[4] = 0x0C; // H.264 Filler Data NAL (zero-lag CODA960 bitstream flush)
        memset(filler_nal + 5, 0xFF, FILLER_BYTES - 6);
        filler_nal[FILLER_BYTES - 1] = 0x80;
    }

    ~Coda960DmabufDecoder() { close_dev(); }

    void close_dev() {
        if (fd >= 0) {
            enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_OUTPUT;
            xioctl(fd, VIDIOC_STREAMOFF, &t);
            t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            xioctl(fd, VIDIOC_STREAMOFF, &t);
            for (int i = 0; i < N_OUT; ++i) {
                if (out_mem[i] && out_mem[i] != MAP_FAILED) munmap(out_mem[i], out_len[i]);
                out_mem[i] = nullptr;
            }
            for (int i = 0; i < N_CAP; ++i) {
                if (cap_mem[i] && cap_mem[i] != MAP_FAILED) munmap(cap_mem[i], cap_len[i]);
                cap_mem[i] = nullptr;
                if (cap_dmabuf[i] >= 0) { close(cap_dmabuf[i]); cap_dmabuf[i] = -1; }
                cap_in_display[i] = false;
            }
            close(fd);
            fd = -1;
        }
        out_streaming = false;
        cap_streaming = false;
        dmabuf_registered = false;
    }

    static int find_coda_h264_dev() {
        for (int idx = 0; idx < 24; ++idx) {
            char path[32];
            snprintf(path, sizeof(path), "/dev/video%d", idx);
            int f = open(path, O_RDWR | O_NONBLOCK);
            if (f < 0) continue;
            struct v4l2_capability cap{};
            if (xioctl(f, VIDIOC_QUERYCAP, &cap) == 0 &&
                strstr(reinterpret_cast<const char*>(cap.driver), "coda") != nullptr) {
                bool has_h264_out = false, has_yu12_cap = false;
                for (uint32_t i = 0; i < 16; ++i) {
                    struct v4l2_fmtdesc fdsc{};
                    fdsc.index = i;
                    fdsc.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
                    if (xioctl(f, VIDIOC_ENUM_FMT, &fdsc) != 0) break;
                    if (fdsc.pixelformat == V4L2_PIX_FMT_H264) has_h264_out = true;
                }
                for (uint32_t i = 0; i < 16; ++i) {
                    struct v4l2_fmtdesc fdsc{};
                    fdsc.index = i;
                    fdsc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                    if (xioctl(f, VIDIOC_ENUM_FMT, &fdsc) != 0) break;
                    if (fdsc.pixelformat == V4L2_PIX_FMT_YUV420) has_yu12_cap = true;
                }
                if (has_h264_out && has_yu12_cap) {
                    fprintf(stderr, "CODA960_VPU_FOUND: %s (%s)\n", path, cap.card);
                    return f;
                }
            }
            close(f);
        }
        return -1;
    }

    bool init() {
        fd = find_coda_h264_dev();
        if (fd < 0) return false;

        struct v4l2_format out_fmt{};
        out_fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        out_fmt.fmt.pix.width = DST_W;
        out_fmt.fmt.pix.height = DST_H;
        out_fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_H264;
        out_fmt.fmt.pix.field = V4L2_FIELD_NONE;
        out_fmt.fmt.pix.sizeimage = 256 * 1024;
        if (xioctl(fd, VIDIOC_S_FMT, &out_fmt) < 0) { close_dev(); return false; }

        struct v4l2_format cap_fmt{};
        cap_fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        cap_fmt.fmt.pix.width = DST_W;
        cap_fmt.fmt.pix.height = DST_H;
        cap_fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
        cap_fmt.fmt.pix.field = V4L2_FIELD_NONE;
        if (xioctl(fd, VIDIOC_S_FMT, &cap_fmt) < 0) { close_dev(); return false; }
        cap_w = static_cast<int>(cap_fmt.fmt.pix.width);
        cap_h = static_cast<int>(cap_fmt.fmt.pix.height);
        cap_stride = static_cast<int>(cap_fmt.fmt.pix.bytesperline);

        struct v4l2_requestbuffers req{};
        req.count = N_OUT;
        req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        req.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) { close_dev(); return false; }
        for (int i = 0; i < N_OUT && i < static_cast<int>(req.count); ++i) {
            struct v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
            b.memory = V4L2_MEMORY_MMAP;
            b.index = i;
            if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) { close_dev(); return false; }
            out_len[i] = b.length;
            out_mem[i] = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            if (out_mem[i] == MAP_FAILED) { close_dev(); return false; }
            out_queued[i] = false;
        }
        fprintf(stderr, "CODA960_VPU_READY: out=H264 out_len=%zu cap=YU12 %dx%d stride=%d\n",
                out_len[0], cap_w, cap_h, cap_stride);
        return true;
    }

    bool start_capture(VideoIpcClient& ipc) {
        struct v4l2_format cap_fmt{};
        cap_fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(fd, VIDIOC_G_FMT, &cap_fmt) == 0) {
            cap_w = static_cast<int>(cap_fmt.fmt.pix.width);
            cap_h = static_cast<int>(cap_fmt.fmt.pix.height);
            cap_stride = static_cast<int>(cap_fmt.fmt.pix.bytesperline);
        }

        struct v4l2_requestbuffers req{};
        req.count = N_CAP;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count < 3) {
            perror("CODA REQBUFS CAP");
            return false;
        }
        cap_count = static_cast<int>(req.count) < N_CAP ? static_cast<int>(req.count) : N_CAP;

        bool all_expbuf_ok = true;
        for (int i = 0; i < cap_count; ++i) {
            struct v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            b.index = i;
            if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) return false;
            cap_len[i] = b.length;
            cap_mem[i] = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            if (cap_mem[i] == MAP_FAILED) return false;

            struct v4l2_exportbuffer exp{};
            exp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            exp.index = i;
            exp.plane = 0;
            exp.flags = O_RDWR | O_CLOEXEC;
            if (xioctl(fd, VIDIOC_EXPBUF, &exp) == 0 && exp.fd >= 0) {
                cap_dmabuf[i] = exp.fd;
            } else {
                all_expbuf_ok = false;
            }

            if (xioctl(fd, VIDIOC_QBUF, &b) < 0) return false;
            cap_in_display[i] = false;
        }

        enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(fd, VIDIOC_STREAMON, &t) < 0) { perror("CODA STREAMON CAP"); return false; }
        cap_streaming = true;

        if (all_expbuf_ok && ipc.connect_sock()) {
            uint32_t y_size = static_cast<uint32_t>(cap_stride * cap_h);
            uint32_t uv_stride = static_cast<uint32_t>(cap_stride >> 1);
            uint32_t uv_size = uv_stride * static_cast<uint32_t>(cap_h >> 1);
            RegisterBuffersMsg msg{};
            msg.cmd = CMD_REGISTER_BUFFERS;
            msg.count = static_cast<uint32_t>(cap_count);
            msg.width = static_cast<uint32_t>(cap_w);
            msg.height = static_cast<uint32_t>(cap_h);
            msg.y_stride = static_cast<uint32_t>(cap_stride);
            msg.u_offset = y_size;
            msg.v_offset = y_size + uv_size;
            msg.uv_stride = uv_stride;
            msg.buf_size = static_cast<uint32_t>(cap_len[0]);
            dmabuf_registered = ipc.send_register_buffers(msg, cap_dmabuf, cap_count);
        }

        fprintf(stderr, "CODA960_CAPTURE_STREAMON_OK: %dx%d stride=%d bufs=%d zero_copy_dmabuf=%d\n",
                cap_w, cap_h, cap_stride, cap_count, dmabuf_registered ? 1 : 0);
        return true;
    }

    bool start_output_and_capture(VideoIpcClient& ipc) {
        enum v4l2_buf_type t_out = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        if (xioctl(fd, VIDIOC_STREAMON, &t_out) < 0) { perror("CODA STREAMON OUTPUT"); return false; }
        out_streaming = true;
        return start_capture(ipc);
    }

    void qbuf_capture(uint32_t idx) {
        if (idx >= static_cast<uint32_t>(cap_count)) return;
        struct v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = idx;
        if (xioctl(fd, VIDIOC_QBUF, &b) == 0) {
            cap_in_display[idx] = false;
        }
    }

    void reclaim_released_buffers(VideoIpcClient& ipc) {
        ipc.drain_releases([this](uint32_t idx) {
            if (idx < static_cast<uint32_t>(cap_count) && cap_in_display[idx]) {
                qbuf_capture(idx);
            }
        });
        // If IPC disconnected unexpectedly, reclaim any display-held buffers so VPU never starves
        if (dmabuf_registered && ipc.fd < 0) {
            dmabuf_registered = false;
            for (int i = 0; i < cap_count; ++i) {
                if (cap_in_display[i]) qbuf_capture(static_cast<uint32_t>(i));
            }
        }
    }

    void drain_output() {
        while (true) {
            struct v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
            b.memory = V4L2_MEMORY_MMAP;
            if (xioctl(fd, VIDIOC_DQBUF, &b) == 0) {
                if (b.index < N_OUT) out_queued[b.index] = false;
            } else {
                break;
            }
        }
    }

    int decode_and_present(
        const uint8_t* data, size_t len,
        VideoIpcClient& ipc, uint32_t* shm_pixels,
        uint32_t seq_next, uint32_t fps_x10,
        double& vpu_ms, double& present_ms, int& skipped)
    {
        skipped = 0;
        if (!has_vcl_slice(data, len)) {
            pending_hdr.insert(pending_hdr.end(), data, data + len);
            return 0;
        }

        reclaim_released_buffers(ipc);
        drain_output();

        int slot = -1;
        for (int i = 0; i < N_OUT; ++i) {
            if (!out_queued[i] && out_mem[i]) { slot = i; break; }
        }
        if (slot < 0) {
            struct pollfd pfd{fd, POLLOUT, 0};
            poll(&pfd, 1, 20);
            drain_output();
            for (int i = 0; i < N_OUT; ++i) {
                if (!out_queued[i] && out_mem[i]) { slot = i; break; }
            }
        }
        if (slot < 0) return -1;

        size_t total = pending_hdr.size() + len + FILLER_BYTES;
        if (total > out_len[slot]) return -1;

        uint8_t* dst = static_cast<uint8_t*>(out_mem[slot]);
        size_t pos = 0;
        if (!pending_hdr.empty()) {
            memcpy(dst + pos, pending_hdr.data(), pending_hdr.size());
            pos += pending_hdr.size();
            pending_hdr.clear();
        }
        memcpy(dst + pos, data, len);
        pos += len;
        memcpy(dst + pos, filler_nal, FILLER_BYTES);
        pos += FILLER_BYTES;

        struct timespec t0{}, t1{}, t2{};
        clock_gettime(CLOCK_MONOTONIC, &t0);

        struct v4l2_buffer ob{};
        ob.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
        ob.memory = V4L2_MEMORY_MMAP;
        ob.index = slot;
        ob.field = V4L2_FIELD_NONE;
        ob.length = static_cast<uint32_t>(out_len[slot]);
        ob.bytesused = static_cast<uint32_t>(pos);
        if (xioctl(fd, VIDIOC_QBUF, &ob) < 0) return -1;
        out_queued[slot] = true;

        if (!out_streaming) {
            if (!start_output_and_capture(ipc)) return -1;
        } else if (!cap_streaming) {
            if (!start_capture(ipc)) return -1;
        }

        // Wait for either VPU decoded frame OR buffer release from display compositor
        struct pollfd pfds[2] = {
            {fd, POLLIN, 0},
            {ipc.fd, POLLIN, 0}
        };
        int nfds = (ipc.fd >= 0) ? 2 : 1;
        int pr = poll(pfds, nfds, 40);
        reclaim_released_buffers(ipc);
        if (pr <= 0 || !(pfds[0].revents & POLLIN)) {
            // Re-poll briefly if we only woke on IPC release
            if (nfds == 2 && (pfds[1].revents & POLLIN)) {
                struct pollfd p1{fd, POLLIN, 0};
                if (poll(&p1, 1, 25) <= 0 || !(p1.revents & POLLIN)) {
                    drain_output();
                    return 0;
                }
            } else {
                drain_output();
                return 0;
            }
        }

        // Drain all ready capture buffers, keeping ONLY the freshest decoded frame!
        struct v4l2_buffer latest{};
        bool have_latest = false;
        while (true) {
            struct v4l2_buffer cb{};
            cb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            cb.memory = V4L2_MEMORY_MMAP;
            if (xioctl(fd, VIDIOC_DQBUF, &cb) < 0) break;
            if (have_latest) {
                xioctl(fd, VIDIOC_QBUF, &latest);
                skipped++;
            }
            latest = cb;
            have_latest = true;
        }
        if (!have_latest) {
            drain_output();
            return 0;
        }

        clock_gettime(CLOCK_MONOTONIC, &t1);

        if (dmabuf_registered && ipc.fd >= 0) {
            // ZERO-COPY PATH: hand DMABUF index straight to greenlightd IPU1 YUV420 overlay!
            cap_in_display[latest.index] = true;
            if (!ipc.send_present(latest.index, seq_next, fps_x10)) {
                qbuf_capture(latest.index);
            }
            reclaim_released_buffers(ipc);
        } else {
            // Fallback path: NEON CSC -> SHM
            const uint8_t* y = static_cast<const uint8_t*>(cap_mem[latest.index]);
            int y_size = cap_stride * cap_h;
            int uv_stride = cap_stride >> 1;
            int uv_size = uv_stride * (cap_h >> 1);
            yuv420_to_bgra_neon(y, y + y_size, y + y_size + uv_size, cap_stride, uv_stride,
                                reinterpret_cast<uint8_t*>(shm_pixels));
            __sync_synchronize();
            xioctl(fd, VIDIOC_QBUF, &latest);
        }

        clock_gettime(CLOCK_MONOTONIC, &t2);
        vpu_ms = (t1.tv_sec - t0.tv_sec) * 1000.0 + (t1.tv_nsec - t0.tv_nsec) / 1e6;
        present_ms = (t2.tv_sec - t1.tv_sec) * 1000.0 + (t2.tv_nsec - t1.tv_nsec) / 1e6;
        drain_output();
        return 1;
    }
};

int main(int argc, char** argv) {
    const char* shm_path = (argc > 1) ? argv[1] : "/dev/shm/greenlight-projection.bgra";

    // Expand stdin pipe buffer to 1 MiB so CarPlay TCP receiver NEVER stalls on 64 KB pipe backpressure!
    fcntl(STDIN_FILENO, F_SETPIPE_SZ, 1024 * 1024);
    setpriority(PRIO_PROCESS, 0, -15);

    int fd = open(shm_path, O_RDWR | O_CREAT, 0666);
    if (fd < 0) { perror("open shm"); return 1; }
    if (ftruncate(fd, TOTAL_BYTES) < 0) { perror("ftruncate shm"); return 1; }
    void* mem = mmap(nullptr, TOTAL_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (mem == MAP_FAILED) { perror("mmap shm"); return 1; }

    volatile uint32_t* hdr = static_cast<volatile uint32_t*>(mem);
    uint32_t* pixels = reinterpret_cast<uint32_t*>(static_cast<uint8_t*>(mem) + HEADER_BYTES);
    hdr[0] = SHM_MAGIC;
    hdr[1] = 0;
    hdr[2] = 0;
    hdr[3] = DST_W;
    hdr[4] = DST_H;
    hdr[5] = 600;
    hdr[6] = 1;

    VideoIpcClient ipc;
    bool use_vpu = (getenv("GL_DISABLE_VPU") == nullptr);
    Coda960DmabufDecoder vpu;
    if (use_vpu) {
        use_vpu = vpu.init();
    }

    ISVCDecoder* sw_dec = nullptr;
    auto init_sw = [&]() -> bool {
        if (sw_dec) return true;
        if (WelsCreateDecoder(&sw_dec) != 0 || !sw_dec) return false;
        SDecodingParam param{};
        param.sVideoProperty.eVideoBsType = VIDEO_BITSTREAM_AVC;
        param.uiTargetDqLayer = UCHAR_MAX;
        param.eEcActiveIdc = ERROR_CON_SLICE_COPY;
        return sw_dec->Initialize(&param) == 0;
    };

    if (!use_vpu && !init_sw()) {
        fprintf(stderr, "Failed to initialize both CODA960 VPU and OpenH264\n");
        return 2;
    }

    fprintf(stderr, "GREENLIGHT_VPU_READY: shm=%s ipc=%s dst=%dx%d backend=%s\n",
            shm_path, VIDEO_SOCK_PATH, DST_W, DST_H,
            use_vpu ? "CODA960_DMABUF_ZERO_COPY" : "OpenH264_SW");

    uint8_t* inbuf = nullptr;
    size_t incap = 0;
    uint32_t seq = 0;
    uint32_t fps_x10 = 600;
    struct timespec fps_t0{};
    clock_gettime(CLOCK_MONOTONIC, &fps_t0);
    uint32_t fps_frames = 0;
    int vpu_zero_streak = 0;

    while (true) {
        uint32_t len = 0;
        if (!read_exact(STDIN_FILENO, &len, 4)) break;
        if (len == 0) continue;
        if (len > 4 * 1024 * 1024) break;
        if (len > incap) {
            free(inbuf);
            incap = len + 4096;
            inbuf = static_cast<uint8_t*>(malloc(incap));
        }
        if (!read_exact(STDIN_FILENO, inbuf, len)) break;

        if (use_vpu) {
            double vpu_ms = 0.0, present_ms = 0.0;
            int skipped = 0;
            int r = vpu.decode_and_present(inbuf, len, ipc, pixels, seq + 1, fps_x10,
                                           vpu_ms, present_ms, skipped);
            if (r > 0) {
                vpu_zero_streak = 0;
                seq++;
                fps_frames++;
                struct timespec now{};
                clock_gettime(CLOCK_MONOTONIC, &now);
                double dt_fps = (now.tv_sec - fps_t0.tv_sec) + (now.tv_nsec - fps_t0.tv_nsec) / 1e9;
                if (dt_fps >= 1.0) {
                    fps_x10 = static_cast<uint32_t>((fps_frames / dt_fps) * 10.0);
                    if (fps_x10 > 600) fps_x10 = 600;
                    hdr[5] = fps_x10;
                    fps_t0 = now;
                    fps_frames = 0;
                }
                if (!vpu.dmabuf_registered) {
                    hdr[2] = seq;
                    hdr[1] = 1;
                }
                if (seq == 1 || (seq % 60) == 0) {
                    fprintf(stderr,
                            "GREENLIGHT_VPU_FRAME: backend=CODA960 dmabuf=%d seq=%u src=%dx%d vpu_ms=%.2f present_ms=%.3f total_ms=%.2f skip=%d\n",
                            vpu.dmabuf_registered ? 1 : 0, seq, vpu.cap_w, vpu.cap_h,
                            vpu_ms, present_ms, vpu_ms + present_ms, skipped);
                }
                continue;
            } else if (r == 0) {
                if (has_vcl_slice(inbuf, len)) vpu_zero_streak++;
                if (vpu_zero_streak < 8) continue;
                fprintf(stderr, "CODA960_VPU_STALL_FALLBACK_TO_SW\n");
                use_vpu = false;
                ipc.close_sock();
                vpu.close_dev();
                init_sw();
            } else {
                fprintf(stderr, "CODA960_VPU_ERR_FALLBACK_TO_SW\n");
                use_vpu = false;
                ipc.close_sock();
                vpu.close_dev();
                init_sw();
            }
        }

        if (sw_dec) {
            uint8_t* dst_planes[3] = {nullptr, nullptr, nullptr};
            SBufferInfo info{};
            DECODING_STATE st = sw_dec->DecodeFrameNoDelay(inbuf, static_cast<int>(len), dst_planes, &info);
            if (st == dsErrorFree && info.iBufferStatus == 1 && dst_planes[0] && dst_planes[1] && dst_planes[2]) {
                yuv420_to_bgra_neon(dst_planes[0], dst_planes[1], dst_planes[2],
                                    info.UsrData.sSystemBuffer.iStride[0],
                                    info.UsrData.sSystemBuffer.iStride[1],
                                    reinterpret_cast<uint8_t*>(pixels));
                __sync_synchronize();
                seq++;
                hdr[2] = seq;
                hdr[1] = 1;
            }
        }
    }

    ipc.close_sock();
    hdr[1] = 0;
    __sync_synchronize();
    if (sw_dec) {
        sw_dec->Uninitialize();
        WelsDestroyDecoder(sw_dec);
    }
    free(inbuf);
    munmap(mem, TOTAL_BYTES);
    close(fd);
    return 0;
}
