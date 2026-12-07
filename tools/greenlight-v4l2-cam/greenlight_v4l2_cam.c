/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * greenlight-v4l2-cam — ADV7180 -> IPU2 CSI1 V4L2 -> /dev/shm/greenlight-camera.bgra
 *
 * Captures real BT.656 UYVY/YUYV frames from /dev/video7 (setting 720x480 UYVY
 * interlaced via VIDIOC_S_FMT directly so v4l2-ctl/libv4l2 are not required in
 * initramfs), converts and scales to 800x480 BGRA, and publishes into
 * Greenlight OS's shared-memory surface (64-byte GLPR ProjectionHeader + BGRA
 * pixels) for 60 fps compositing under dynamic parking guides.
 *
 * Copyright (C) 2026 Greenlight OS Contributors
 */
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#define SHM_PATH "/dev/shm/greenlight-camera.bgra"
#define SHM_MAGIC 0x474C5052u /* "GLPR" */
#define DEFAULT_DEV "/dev/video7"
#define REQ_SRC_W 720u
#define REQ_SRC_H 480u
#define OUT_W 800
#define OUT_H 480
#define HDR_BYTES 64
#define FRAME_BYTES (OUT_W * OUT_H * 4)
#define SHM_BYTES (HDR_BYTES + FRAME_BYTES)
#define NUM_MMAP_BUFS 4u

typedef struct {
    uint32_t magic;
    uint32_t active;
    uint32_t frame_seq;
    uint32_t width;
    uint32_t height;
    uint32_t fps_x10;
    uint32_t provider_kind;
    uint32_t reserved[9];
} ProjectionHeader;

static volatile sig_atomic_t g_stop = 0;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static int rv_tbl[256];
static int gu_tbl[256];
static int gv_tbl[256];
static int bu_tbl[256];
static int y_tbl[256];

static void init_yuv_tables(void) {
    for (int i = 0; i < 256; i++) {
        int c = i - 16;
        int d = i - 128;
        y_tbl[i] = 298 * c + 128;
        rv_tbl[i] = 409 * d;
        gu_tbl[i] = 100 * d;
        gv_tbl[i] = 208 * d;
        bu_tbl[i] = 516 * d;
    }
}

static inline uint32_t yuv_to_bgra_fast(int y, int u, int v) {
    int yv = y_tbl[y];
    int r = (yv + rv_tbl[v]) >> 8;
    int g = (yv - gu_tbl[u] - gv_tbl[v]) >> 8;
    int b = (yv + bu_tbl[u]) >> 8;
    if ((unsigned)r > 255u) {
        r = (r < 0) ? 0 : 255;
    }
    if ((unsigned)g > 255u) {
        g = (g < 0) ? 0 : 255;
    }
    if ((unsigned)b > 255u) {
        b = (b < 0) ? 0 : 255;
    }
    return 0xFF000000u | ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
}

static int xioctl(int fd, unsigned long req, void *arg) {
    int r;
    do {
        r = ioctl(fd, req, arg);
    } while (r == -1 && errno == EINTR);
    return r;
}

int main(int argc, char **argv) {
    const char *dev = (argc > 1 && argv[1][0] != '\0') ? argv[1] : DEFAULT_DEV;
    setvbuf(stderr, NULL, _IOLBF, 0);
    setvbuf(stdout, NULL, _IOLBF, 0);

    init_yuv_tables();
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    fprintf(stderr, "V4L2_CAM_START: dev=%s shm=%s\n", dev, SHM_PATH);

    int shm_fd = open(SHM_PATH, O_RDWR | O_CREAT, 0660);
    if (shm_fd < 0) {
        fprintf(stderr, "V4L2_CAM_ERR: open %s failed: %s\n", SHM_PATH, strerror(errno));
        return 1;
    }
    if (ftruncate(shm_fd, SHM_BYTES) != 0) {
        fprintf(stderr, "V4L2_CAM_ERR: ftruncate %s failed: %s\n", SHM_PATH, strerror(errno));
        close(shm_fd);
        return 1;
    }
    uint8_t *shm = mmap(NULL, SHM_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (shm == MAP_FAILED) {
        fprintf(stderr, "V4L2_CAM_ERR: mmap shm failed: %s\n", strerror(errno));
        return 1;
    }

    ProjectionHeader *hdr = (ProjectionHeader *)shm;
    uint32_t *out_px = (uint32_t *)(shm + HDR_BYTES);

    int fd = open(dev, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "V4L2_CAM_ERR: open %s failed: %s\n", dev, strerror(errno));
        munmap(shm, SHM_BYTES);
        return 1;
    }

    /* Configure 720x480 UYVY interlaced directly via VIDIOC_S_FMT (replaces external v4l2-ctl). */
    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = REQ_SRC_W;
    fmt.fmt.pix.height = REQ_SRC_H;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_UYVY;
    fmt.fmt.pix.field = V4L2_FIELD_INTERLACED;
    if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
        fprintf(stderr, "V4L2_CAM_WARN: VIDIOC_S_FMT 720x480 UYVY interlaced failed (%s); falling back to VIDIOC_G_FMT\n",
                strerror(errno));
        memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(fd, VIDIOC_G_FMT, &fmt) < 0) {
            fprintf(stderr, "V4L2_CAM_ERR: VIDIOC_G_FMT failed: %s\n", strerror(errno));
            close(fd);
            munmap(shm, SHM_BYTES);
            return 1;
        }
    }

    int src_w = (int)fmt.fmt.pix.width;
    int src_h = (int)fmt.fmt.pix.height;
    int bpl = (int)fmt.fmt.pix.bytesperline;
    uint32_t pixfmt = fmt.fmt.pix.pixelformat;
    uint32_t field = fmt.fmt.pix.field;
    fprintf(stderr, "V4L2_CAM_FMT: dev=%s %dx%d bpl=%d sizeimage=%u field=%u fmt=%c%c%c%c\n",
            dev, src_w, src_h, bpl, fmt.fmt.pix.sizeimage, field,
            (char)(pixfmt & 0xff), (char)((pixfmt >> 8) & 0xff),
            (char)((pixfmt >> 16) & 0xff), (char)((pixfmt >> 24) & 0xff));

    if (src_w <= 0 || src_h <= 0 || bpl < src_w * 2) {
        fprintf(stderr, "V4L2_CAM_ERR: invalid capture geometry (%dx%d bpl=%d)\n", src_w, src_h, bpl);
        close(fd);
        munmap(shm, SHM_BYTES);
        return 1;
    }
    if (pixfmt != V4L2_PIX_FMT_UYVY && pixfmt != V4L2_PIX_FMT_YUYV) {
        fprintf(stderr, "V4L2_CAM_ERR: unsupported pixel format 0x%08x (need UYVY or YUYV)\n", pixfmt);
        close(fd);
        munmap(shm, SHM_BYTES);
        return 1;
    }
    int is_yuyv = (pixfmt == V4L2_PIX_FMT_YUYV);

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = NUM_MMAP_BUFS;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0) {
        fprintf(stderr, "V4L2_CAM_ERR: VIDIOC_REQBUFS(%u) failed: %s\n", NUM_MMAP_BUFS, strerror(errno));
        close(fd);
        munmap(shm, SHM_BYTES);
        return 1;
    }

    void *bufs[8] = {0};
    size_t blens[8] = {0};
    unsigned nbufs = (req.count < 8u) ? req.count : 8u;
    size_t min_frame_bytes = (size_t)bpl * (size_t)src_h;
    for (unsigned i = 0; i < nbufs; i++) {
        struct v4l2_buffer b;
        memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = i;
        if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) {
            fprintf(stderr, "V4L2_CAM_ERR: VIDIOC_QUERYBUF[%u] failed: %s\n", i, strerror(errno));
            goto cleanup;
        }
        if (b.length < min_frame_bytes) {
            fprintf(stderr, "V4L2_CAM_ERR: buffer[%u] length %u < required %zu\n", i, b.length, min_frame_bytes);
            goto cleanup;
        }
        blens[i] = b.length;
        bufs[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (bufs[i] == MAP_FAILED) {
            bufs[i] = NULL;
            fprintf(stderr, "V4L2_CAM_ERR: mmap buf[%u] failed: %s\n", i, strerror(errno));
            goto cleanup;
        }
        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
            fprintf(stderr, "V4L2_CAM_ERR: initial VIDIOC_QBUF[%u] failed: %s\n", i, strerror(errno));
            goto cleanup;
        }
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
        fprintf(stderr, "V4L2_CAM_ERR: VIDIOC_STREAMON failed: %s\n", strerror(errno));
        goto cleanup;
    }
    fprintf(stderr, "V4L2_CAM_STREAMON: bufs=%u\n", nbufs);

    /* Precompute nearest-neighbor scaling maps (src_w -> 800, src_h -> 480) */
    int xmap[OUT_W];
    int ymap[OUT_H];
    for (int x = 0; x < OUT_W; x++) {
        xmap[x] = (x * src_w) / OUT_W;
    }
    for (int y = 0; y < OUT_H; y++) {
        ymap[y] = (y * src_h) / OUT_H;
    }

    hdr->magic = SHM_MAGIC;
    hdr->width = OUT_W;
    hdr->height = OUT_H;
    hdr->fps_x10 = 300;
    hdr->provider_kind = 3;

    uint32_t seq = 0;
    uint64_t dma_frames = 0;
    while (!g_stop) {
        struct v4l2_buffer b;
        memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
            if (errno == EAGAIN) {
                usleep(2000);
                continue;
            }
            fprintf(stderr, "V4L2_CAM_ERR: VIDIOC_DQBUF failed: %s\n", strerror(errno));
            break;
        }
        if (b.index >= nbufs || bufs[b.index] == NULL) {
            fprintf(stderr, "V4L2_CAM_ERR: invalid DQBUF index %u\n", b.index);
            break;
        }
        dma_frames++;

        /* Always convert first frame (warm buffer) and every frame while BackupCamera is visible;
         * otherwise keep V4L2 DMA ring hot with ~0.3% CPU for <16 ms FMVSS 111 reverse preemption. */
        volatile uint32_t *demand_ptr = &hdr->reserved[0];
        if (seq == 0 || *demand_ptr != 0) {
            const uint8_t *src = (const uint8_t *)bufs[b.index];
            for (int dy = 0; dy < OUT_H; dy++) {
                const uint8_t *row = src + (size_t)ymap[dy] * (size_t)bpl;
                uint32_t *dst = out_px + (size_t)dy * OUT_W;
                for (int dx = 0; dx < OUT_W; dx++) {
                    int sx = xmap[dx];
                    int pair = (sx & ~1) * 2;
                    int yv, uv, vv;
                    if (is_yuyv) {
                        yv = row[pair + ((sx & 1) ? 2 : 0)];
                        uv = row[pair + 1];
                        vv = row[pair + 3];
                    } else {
                        uv = row[pair + 0];
                        yv = row[pair + ((sx & 1) ? 3 : 1)];
                        vv = row[pair + 2];
                    }
                    dst[dx] = yuv_to_bgra_fast(yv, uv, vv);
                }
            }
            __sync_synchronize();
            hdr->frame_seq = ++seq;
            hdr->active = 1;
            if (seq == 1 || (seq % 150u) == 0) {
                fprintf(stderr, "V4L2_CAM_FRAME: seq=%u dma=%llu bytes=%u\n",
                        seq, (unsigned long long)dma_frames, b.bytesused);
            }
        } else if ((dma_frames % 300u) == 0) {
            fprintf(stderr, "V4L2_CAM_WARM_DMA: dma=%llu published_seq=%u bytes=%u\n",
                    (unsigned long long)dma_frames, seq, b.bytesused);
        }

        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
            fprintf(stderr, "V4L2_CAM_ERR: VIDIOC_QBUF[%u] failed: %s\n", b.index, strerror(errno));
            break;
        }
    }

    hdr->active = 0;
    __sync_synchronize();
    xioctl(fd, VIDIOC_STREAMOFF, &type);
    fprintf(stderr, "V4L2_CAM_STOP: published_seq=%u dma=%llu\n", seq, (unsigned long long)dma_frames);

cleanup:
    for (unsigned i = 0; i < nbufs; i++) {
        if (bufs[i] != NULL) {
            munmap(bufs[i], blens[i]);
        }
    }
    close(fd);
    munmap(shm, SHM_BYTES);
    return g_stop ? 0 : 1;
}
