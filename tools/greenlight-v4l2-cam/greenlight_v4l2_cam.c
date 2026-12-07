/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * greenlight-v4l2-cam — ADV7182 -> IPU2 CSI1 V4L2 -> /dev/shm/greenlight-camera.bgra
 *
 * Captures real BT.656 UYVY/YUYV frames from /dev/video7 (configuring NTSC-M
 * 60 Hz via VIDIOC_S_STD and 720x480 UYVY interlaced via VIDIOC_S_FMT directly
 * so v4l2-ctl/libv4l2 are not required in initramfs), copies each row once from
 * uncached CMA DMA into L1-cached RAM, converts into a cached 800x480 BGRA
 * staging buffer, and burst-publishes into Greenlight OS's shared-memory surface
 * (64-byte GLPR ProjectionHeader + BGRA pixels) for tear-free 30 fps backup
 * camera compositing under dynamic parking guides.
 *
 * Eliminates the i.MX6Q IPUv3 CSI + ADV718x free-run -> live NTSC-M vertical
 * rolling-shutter erratum (Linux Documentation/userspace-api/media/drivers/imx-uapi.rst)
 * via two defense-in-depth layers:
 *   1. Polls ADV7182 STATUS1 (0x10 bit 0 = IN_LOCK) & STATUS3 (0x13 bit 4 = FREE_RUN_ACT)
 *      over /dev/i2c-1 (0x20, non-fatal fallback if absent) while Reverse is active:
 *      publishes camera_signal_state in ProjectionHeader.reserved[2]
 *      (0=legacy, 1=warming_up/unlocked, 2=hardware_locked_ready) and runs an immediate
 *      ~15 ms VIDIOC_STREAMOFF -> re-QBUF -> VIDIOC_STREAMON V-sync snap + 2-frame
 *      transient drop on the first hardware lock of each Reverse session.
 *   2. Enables the i.MX6Q Frame Interval Monitor (V4L2_CID_IMX_FIM_ENABLE) and
 *      subscribes to V4L2_EVENT_IMX_FRAME_INTERVAL_ERROR on /dev/video7 (plus watches
 *      V4L2_BUF_FLAG_ERROR) to automatically recover from mid-stream sync glitches.
 *   3. Immediately re-applies Mazda Gen-1 ADV7182 differential CVBS (0x00=0x0E),
 *      NTSC-M 60 Hz (0x02=0x54), BT.656-3 (0x04=0x57), pure black free-run
 *      (0x0C=0x02, 0x0D=0x88), and ADI Fast Switch (0x80D9=0x44, 0x40E0=0x01) after
 *      every VIDIOC_STREAMON because mainline adv7180_s_stream() calls init_device().
 *
 * Copyright (C) 2026 Greenlight OS Contributors
 */
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "cam_resync_policy.h"

#define SHM_PATH "/dev/shm/greenlight-camera.bgra"
#define SHM_MAGIC 0x474C5052u /* "GLPR" */
#define DEFAULT_DEV "/dev/video7"
#define ADV7182_I2C_DEV "/dev/i2c-1"
#define ADV7182_I2C_ADDR 0x20u
#define REQ_SRC_W 720u
#define REQ_SRC_H 480u
#define OUT_W 800
#define OUT_H 480
#define HDR_BYTES 64
#define FRAME_BYTES (OUT_W * OUT_H * 4)
#define SHM_BYTES (HDR_BYTES + FRAME_BYTES)
#define NUM_MMAP_BUFS 4u
#define MAX_ROW_BYTES 4096u

/* Linux ADV718x & i.MX6Q Frame Interval Monitor UAPI (v4l2-controls.h / imx-media.h) */
#define GL_V4L2_CID_ADV_FAST_SWITCH 0x00981970u /* V4L2_CID_USER_ADV7180_BASE + 0x00 */
#define GL_V4L2_CID_IMX_FIM_ENABLE  0x009819b0u /* V4L2_CID_USER_IMX_BASE + 0 */
#define GL_V4L2_CID_IMX_FIM_NUM     0x009819b1u /* V4L2_CID_USER_IMX_BASE + 1 */
#define GL_V4L2_CID_IMX_FIM_TOL_MIN 0x009819b2u /* V4L2_CID_USER_IMX_BASE + 2 */
#define GL_V4L2_CID_IMX_FIM_TOL_MAX 0x009819b3u /* V4L2_CID_USER_IMX_BASE + 3 */
#define GL_V4L2_CID_IMX_FIM_SKIP    0x009819b4u /* V4L2_CID_USER_IMX_BASE + 4 */
#define GL_V4L2_EVENT_IMX_FIM_ERR   0x08000001u /* V4L2_EVENT_PRIVATE_START + 1 */

/* ProjectionHeader.reserved[2] camera_signal_state contract (cam -> greenlightd) */
#define CAM_SIGNAL_LEGACY  0u
#define CAM_SIGNAL_WARMING 1u
#define CAM_SIGNAL_LOCKED  2u

#define POST_RESTART_DROP_FRAMES 2

typedef struct {
    uint32_t magic;
    uint32_t active;
    uint32_t frame_seq;
    uint32_t width;
    uint32_t height;
    uint32_t fps_x10;
    uint32_t provider_kind;
    /* reserved[0]=demand (daemon->cam), reserved[1]=direct_fb (daemon->cam),
     * reserved[2]=camera_signal_state (cam->daemon: 0=legacy, 1=warming, 2=locked) */
    uint32_t reserved[9];
} ProjectionHeader;

static volatile sig_atomic_t g_stop = 0;

/* Cached RAM staging & row buffers (eliminates uncached CMA stalls & SHM sweep tear!) */
static uint32_t stage_bgra[OUT_W * OUT_H];
static uint8_t line_buf[MAX_ROW_BYTES];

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

static uint64_t mono_ms(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        return 0;
    }
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000L);
}

static int adv7182_open_i2c(void) {
    int i2c_fd = open(ADV7182_I2C_DEV, O_RDWR);
    if (i2c_fd < 0) {
        fprintf(stderr, "V4L2_CAM_WARN: open %s failed (%s); legacy mode (reserved[2]=0)\n",
                ADV7182_I2C_DEV, strerror(errno));
        return -1;
    }
    if (ioctl(i2c_fd, I2C_SLAVE_FORCE, ADV7182_I2C_ADDR) < 0) {
        fprintf(stderr, "V4L2_CAM_WARN: I2C_SLAVE_FORCE 0x%02x failed (%s); legacy mode\n",
                ADV7182_I2C_ADDR, strerror(errno));
        close(i2c_fd);
        return -1;
    }
    return i2c_fd;
}

static int adv7182_write_reg(int i2c_fd, uint8_t reg, uint8_t val) {
    if (i2c_fd < 0) {
        return -1;
    }
    uint8_t buf[2] = { reg, val };
    struct i2c_msg msg;
    memset(&msg, 0, sizeof(msg));
    msg.addr = ADV7182_I2C_ADDR;
    msg.flags = 0;
    msg.len = 2;
    msg.buf = buf;

    struct i2c_rdwr_ioctl_data data;
    data.msgs = &msg;
    data.nmsgs = 1;
    return xioctl(i2c_fd, I2C_RDWR, &data);
}

static int adv7182_read_reg(int i2c_fd, uint8_t reg, uint8_t *val) {
    if (i2c_fd < 0 || val == NULL) {
        return -1;
    }
    uint8_t r = reg;
    uint8_t v = 0;
    struct i2c_msg msgs[2];
    memset(msgs, 0, sizeof(msgs));
    msgs[0].addr = ADV7182_I2C_ADDR;
    msgs[0].flags = 0;
    msgs[0].len = 1;
    msgs[0].buf = &r;
    msgs[1].addr = ADV7182_I2C_ADDR;
    msgs[1].flags = I2C_M_RD;
    msgs[1].len = 1;
    msgs[1].buf = &v;

    struct i2c_rdwr_ioctl_data data;
    data.msgs = msgs;
    data.nmsgs = 2;
    if (xioctl(i2c_fd, I2C_RDWR, &data) < 0) {
        return -1;
    }
    *val = v;
    return 0;
}

/* Re-apply Mazda Gen-1 ADV7182 diff-CVBS, NTSC-M 60 Hz, pure black free-run & Fast Switch
 * registers immediately after every VIDIOC_STREAMON (defense-in-depth alongside adi,adv7182
 * DTS + V4L2_CID_ADV_FAST_SWITCH=1 so differential front-end & black free-run never drift). */
static void adv7182_reapply_regs(int i2c_fd) {
    if (i2c_fd < 0) {
        return;
    }
    static const uint8_t seq[][2] = {
        { 0x0e, 0x00 }, /* Main Map */
        { 0x00, 0x0e }, /* INSEL=0x0E Differential CVBS AIN1(+)/AIN2(-) */
        { 0x02, 0x54 }, /* VID_SEL=0x5 NTSC-M 60 Hz 480-line + reserved bit 2 */
        { 0x04, 0x57 }, /* BT.656-3 (mainline imx-media-csi verified) */
        { 0x17, 0x41 }, /* SH1 shaping filter */
        { 0x1d, 0x40 }, /* EN_LLC=1, TRI_LLC=0 */
        { 0x52, 0xc0 }, /* ADI diff-CVBS IBIAS trim */
        { 0x53, 0x4e }, /* ADI diff-CVBS trim */
        { 0x54, 0x80 }, /* ADI diff-CVBS trim */
        { 0x5a, 0x90 }, /* ADI diff-CVBS clamp adjust */
        { 0x5f, 0xa8 }, /* ADI diff-CVBS resistor circuit */
        { 0x60, 0xb0 }, /* ADI diff-CVBS differential mode (NEVER 0x10 single-ended!) */
        { 0x0c, 0x02 }, /* Stock 3.0.35 pure black free-run (DEF_Y=0 + DEF_VAL_AUTO_EN=1) */
        { 0x0d, 0x88 }, /* Neutral chroma (Cr=0x80, Cb=0x80) */
        { 0x0e, 0x80 }, /* User Sub Map 2 */
        { 0xb6, 0x08 }, /* ADI diff-CVBS AGC adjust 1 */
        { 0xc0, 0xa0 }, /* ADI diff-CVBS AGC adjust 2 */
        { 0xd9, 0x44 }, /* ADI Fast Switch required write */
        { 0x0e, 0x40 }, /* Fast Switch Map */
        { 0xe0, 0x01 }, /* Fast Switch enable */
        { 0x0e, 0x00 }, /* Return to Main Map */
    };
    for (size_t i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
        (void)adv7182_write_reg(i2c_fd, seq[i][0], seq[i][1]);
    }
}

static int set_v4l2_ctrl(int fd, uint32_t id, int32_t value, const char *name) {
    struct v4l2_control ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.id = id;
    ctrl.value = value;
    if (xioctl(fd, VIDIOC_S_CTRL, &ctrl) < 0) {
        fprintf(stderr, "V4L2_CAM_WARN: VIDIOC_S_CTRL %s (0x%08x=%d) unavailable (%s)\n",
                name, id, value, strerror(errno));
        return -1;
    }
    return 0;
}

static int v4l2_poll_pri_ready(void *ctx) {
    int fd = *(const int *)ctx;
    struct pollfd pfd;
    pfd.fd = fd;
    pfd.events = POLLPRI;
    pfd.revents = 0;
    int pr;
    do {
        pr = poll(&pfd, 1, 0);
    } while (pr < 0 && errno == EINTR);
    return (pr > 0 && (pfd.revents & POLLPRI) != 0) ? 1 : 0;
}

static int v4l2_dqevent_once(void *ctx, uint32_t *out_type, uint32_t *out_pending) {
    int fd = *(const int *)ctx;
    struct v4l2_event ev;
    memset(&ev, 0, sizeof(ev));
    if (xioctl(fd, VIDIOC_DQEVENT, &ev) < 0) {
        if (errno == ENOENT || errno == EAGAIN || errno == EWOULDBLOCK) {
            return -1;
        }
        return -1;
    }
    *out_type = ev.type;
    *out_pending = ev.pending;
    return 0;
}

static int drain_fim_events(int fd) {
    return cam_drain_events_nonblocking(
        v4l2_poll_pri_ready, v4l2_dqevent_once, &fd, GL_V4L2_EVENT_IMX_FIM_ERR);
}

/* Returns 1 if ADV7182 has live locked video (IN_LOCK=1 && FREE_RUN_ACT=0), 0 if unlocked/free-run, -1 on I2C err */
static int adv7182_poll_hw_lock(int i2c_fd, uint8_t *out_s1, uint8_t *out_s3) {
    uint8_t s1 = 0, s3 = 0;
    if (adv7182_read_reg(i2c_fd, 0x10u, &s1) < 0 || adv7182_read_reg(i2c_fd, 0x13u, &s3) < 0) {
        return -1;
    }
    if (out_s1 != NULL) {
        *out_s1 = s1;
    }
    if (out_s3 != NULL) {
        *out_s3 = s3;
    }
    return ((s1 & 0x01u) != 0u && (s3 & 0x10u) == 0u) ? 1 : 0;
}

static int restart_stream(int fd, unsigned nbufs, int i2c_fd, const char *reason) {
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMOFF, &type) < 0) {
        fprintf(stderr, "V4L2_CAM_ERR: restart(%s) VIDIOC_STREAMOFF failed: %s\n",
                reason, strerror(errno));
        return -1;
    }
    for (unsigned i = 0; i < nbufs; i++) {
        struct v4l2_buffer b;
        memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = i;
        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
            fprintf(stderr, "V4L2_CAM_ERR: restart(%s) VIDIOC_QBUF[%u] failed: %s\n",
                    reason, i, strerror(errno));
            return -1;
        }
    }
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
        fprintf(stderr, "V4L2_CAM_ERR: restart(%s) VIDIOC_STREAMON failed: %s\n",
                reason, strerror(errno));
        return -1;
    }
    adv7182_reapply_regs(i2c_fd);
    (void)drain_fim_events(fd);
    fprintf(stderr, "V4L2_CAM_RESYNC: reason=%s bufs=%u\n", reason, nbufs);
    return 0;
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

    int fd = open(dev, O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "V4L2_CAM_ERR: open %s failed: %s\n", dev, strerror(errno));
        munmap(shm, SHM_BYTES);
        return 1;
    }

    int i2c_fd = adv7182_open_i2c();

    /* Configure NTSC-M 60 Hz before STREAMON so idle free-run stays 60 Hz 480-line (never 50 Hz PAL). */
    v4l2_std_id std = V4L2_STD_NTSC;
    if (xioctl(fd, VIDIOC_S_STD, &std) < 0) {
        fprintf(stderr, "V4L2_CAM_WARN: VIDIOC_S_STD(NTSC) ignored (%s)\n", strerror(errno));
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
            if (i2c_fd >= 0) close(i2c_fd);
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

    size_t row_bytes = (size_t)src_w * 2u;
    if (src_w <= 0 || src_h <= 0 || bpl < (int)row_bytes || row_bytes > MAX_ROW_BYTES) {
        fprintf(stderr, "V4L2_CAM_ERR: invalid capture geometry (%dx%d bpl=%d)\n", src_w, src_h, bpl);
        if (i2c_fd >= 0) close(i2c_fd);
        close(fd);
        munmap(shm, SHM_BYTES);
        return 1;
    }
    if (pixfmt != V4L2_PIX_FMT_UYVY && pixfmt != V4L2_PIX_FMT_YUYV) {
        fprintf(stderr, "V4L2_CAM_ERR: unsupported pixel format 0x%08x (need UYVY or YUYV)\n", pixfmt);
        if (i2c_fd >= 0) close(i2c_fd);
        close(fd);
        munmap(shm, SHM_BYTES);
        return 1;
    }
    int is_yuyv = (pixfmt == V4L2_PIX_FMT_YUYV);

    /* Keep ADV7182 Fast Switching enabled across kernel adv7180_s_stream() -> ctrl_handler_setup() */
    (void)set_v4l2_ctrl(fd, GL_V4L2_CID_ADV_FAST_SWITCH, 1, "ADV_FAST_SWITCH");

    /* Tune & enable i.MX6Q Frame Interval Monitor (FIM) + subscribe to rolling/sync-error events:
     *   - NUM=16 frames cuts random EOF IRQ jitter by 4x
     *   - TOL_MIN=55 us catches ~63.5 us 1-line rolling offset without tripping on normal IRQ noise
     *   - TOL_MAX=250 us discards isolated Linux IRQ latency spikes from polluting the average
     *   - SKIP=8 skips post-restart settling frames before averaging begins */
    (void)set_v4l2_ctrl(fd, GL_V4L2_CID_IMX_FIM_NUM, 16, "IMX_FIM_NUM");
    (void)set_v4l2_ctrl(fd, GL_V4L2_CID_IMX_FIM_TOL_MIN, 55, "IMX_FIM_TOL_MIN");
    (void)set_v4l2_ctrl(fd, GL_V4L2_CID_IMX_FIM_TOL_MAX, 250, "IMX_FIM_TOL_MAX");
    (void)set_v4l2_ctrl(fd, GL_V4L2_CID_IMX_FIM_SKIP, 8, "IMX_FIM_SKIP");

    int fim_enabled = 0;
    if (set_v4l2_ctrl(fd, GL_V4L2_CID_IMX_FIM_ENABLE, 1, "IMX_FIM_ENABLE") == 0) {
        struct v4l2_event_subscription sub;
        memset(&sub, 0, sizeof(sub));
        sub.type = GL_V4L2_EVENT_IMX_FIM_ERR;
        if (xioctl(fd, VIDIOC_SUBSCRIBE_EVENT, &sub) == 0) {
            fim_enabled = 1;
            fprintf(stderr, "V4L2_CAM_FIM: enabled cid=0x%08x ev=0x%08x num=16 tol=55..250 skip=8 cap=%u\n",
                    GL_V4L2_CID_IMX_FIM_ENABLE, GL_V4L2_EVENT_IMX_FIM_ERR,
                    MAX_FIM_RESYNCS_PER_REVERSE);
        } else {
            fprintf(stderr, "V4L2_CAM_WARN: VIDIOC_SUBSCRIBE_EVENT FIM failed (%s)\n", strerror(errno));
        }
    }

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = NUM_MMAP_BUFS;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0) {
        fprintf(stderr, "V4L2_CAM_ERR: VIDIOC_REQBUFS(%u) failed: %s\n", NUM_MMAP_BUFS, strerror(errno));
        if (i2c_fd >= 0) close(i2c_fd);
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
    adv7182_reapply_regs(i2c_fd);
    if (fim_enabled) {
        (void)drain_fim_events(fd);
    }
    fprintf(stderr, "V4L2_CAM_STREAMON: bufs=%u i2c=%s fim=%d\n",
            nbufs, (i2c_fd >= 0) ? "ok" : "absent", fim_enabled);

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
    hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;

    uint32_t seq = 0;
    uint64_t dma_frames = 0;
    CamResyncState resync;
    cam_resync_init(&resync);
    int post_restart_drop = 0;
    int logged_locked = 0;

    while (!g_stop) {
        volatile uint32_t *demand_ptr = &hdr->reserved[0];
        struct pollfd pfd;
        pfd.fd = fd;
        pfd.events = POLLIN | (fim_enabled ? POLLPRI : 0);
        pfd.revents = 0;

        int pr = poll(&pfd, 1, 200);
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            fprintf(stderr, "V4L2_CAM_ERR: poll failed: %s\n", strerror(errno));
            break;
        }

        int demand = (*demand_ptr != 0u);
        if (cam_resync_on_demand(&resync, demand)) {
            /* Park -> Reverse rising edge: discard any stale FIM events queued while idle. */
            if (fim_enabled) {
                (void)drain_fim_events(fd);
            }
        }
        if (!demand) {
            logged_locked = 0;
            hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
        }

        if (pr == 0) {
            continue;
        }

        /* Drain i.MX6Q FIM rolling/vertical-sync events (bounded per Reverse engagement!) */
        int fim_err = 0;
        if (pfd.revents & POLLPRI) {
            fim_err = drain_fim_events(fd);
        }
        if (fim_err && demand) {
            int fim_hw_locked = -1;
            if (i2c_fd >= 0) {
                fim_hw_locked = adv7182_poll_hw_lock(i2c_fd, NULL, NULL);
            }
            uint64_t now = mono_ms();
            if (cam_resync_should_fim(&resync, demand, i2c_fd >= 0, fim_hw_locked, now)) {
                if (restart_stream(fd, nbufs, i2c_fd, "imx_fim_interval_error") < 0) {
                    break;
                }
                cam_resync_record_fim(&resync, mono_ms());
                post_restart_drop = POST_RESTART_DROP_FRAMES;
                logged_locked = 0;
                hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
                continue;
            } else if (cam_resync_fim_cap_reached(&resync) && !resync.fim_cap_logged) {
                resync.fim_cap_logged = 1;
                fprintf(stderr,
                        "V4L2_CAM_FIM_CAP_REACHED: resyncs=%u (keeping live stream without further FIM resets)\n",
                        resync.fim_resyncs_this_reverse);
            }
        }

        if (!(pfd.revents & POLLIN)) {
            continue;
        }

        struct v4l2_buffer b;
        memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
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

        demand = (*demand_ptr != 0u);
        if (cam_resync_on_demand(&resync, demand)) {
            if (fim_enabled) {
                (void)drain_fim_events(fd);
            }
        }
        if (!demand) {
            logged_locked = 0;
            hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
        }

        /* Recover immediately on IPU NFB4EOF / frame-corrupt flag while Reverse is active */
        if (demand && (b.flags & V4L2_BUF_FLAG_ERROR) != 0u) {
            uint64_t now = mono_ms();
            if (cam_resync_should_buf_err(&resync, demand, now)) {
                if (restart_stream(fd, nbufs, i2c_fd, "v4l2_buf_flag_error") < 0) {
                    break;
                }
                cam_resync_record_buf_err(&resync, mono_ms());
                post_restart_drop = POST_RESTART_DROP_FRAMES;
                logged_locked = 0;
                hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
                continue;
            }
        }

        /* Poll ADV7182 hardware lock (0x10 bit0=IN_LOCK && 0x13 bit4=FREE_RUN_ACT==0) while active */
        int hw_locked = -1;
        uint8_t s1 = 0, s3 = 0;
        if (demand && i2c_fd >= 0) {
            hw_locked = adv7182_poll_hw_lock(i2c_fd, &s1, &s3);
            if (cam_resync_should_in_lock_snap(&resync, demand, hw_locked)) {
                /* First hardware lock of this Reverse session -> 1-shot V-sync snap! */
                if (restart_stream(fd, nbufs, i2c_fd, "adv7182_in_lock") < 0) {
                    break;
                }
                cam_resync_record_in_lock_snap(&resync, mono_ms());
                post_restart_drop = POST_RESTART_DROP_FRAMES;
                logged_locked = 0;
                hdr->reserved[2] = CAM_SIGNAL_WARMING;
                continue;
            }
        }

        /* Drop transient post-restart frames while keeping reserved[2]=warming_up */
        if (post_restart_drop > 0) {
            post_restart_drop--;
            if (i2c_fd >= 0) {
                hdr->reserved[2] = CAM_SIGNAL_WARMING;
            }
            if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
                fprintf(stderr, "V4L2_CAM_ERR: VIDIOC_QBUF[%u] failed: %s\n", b.index, strerror(errno));
                break;
            }
            continue;
        }

        /* Always convert first frame (warm buffer) and every frame while BackupCamera is visible;
         * otherwise keep V4L2 DMA ring hot with ~0.3% CPU for <16 ms FMVSS 111 reverse preemption. */
        if (seq == 0 || demand) {
            const uint8_t *src = (const uint8_t *)bufs[b.index];
            int prev_sy = -1;
            int half_h = src_h / 2;

            for (int dy = 0; dy < OUT_H; dy++) {
                int ly = ymap[dy];
                int sy = ly;
                /* Support sequential field layouts (SEQ_TB / SEQ_BT) alongside linear INTERLACED_BT (field=9) */
                if (field == V4L2_FIELD_SEQ_TB) {
                    sy = (ly & 1) ? (half_h + (ly >> 1)) : (ly >> 1);
                } else if (field == V4L2_FIELD_SEQ_BT) {
                    sy = (ly & 1) ? (ly >> 1) : (half_h + (ly >> 1));
                }
                if (sy >= src_h) {
                    sy = src_h - 1;
                }
                if (sy != prev_sy) {
                    /* Single burst memcpy from uncached CMA DMA into L1-cached line_buf */
                    memcpy(line_buf, src + (size_t)sy * (size_t)bpl, row_bytes);
                    prev_sy = sy;
                }

                uint32_t *dst = stage_bgra + (size_t)dy * OUT_W;
                for (int dx = 0; dx < OUT_W; dx++) {
                    int sx = xmap[dx];
                    int pair = (sx & ~1) * 2;
                    int yv, uv, vv;
                    if (is_yuyv) {
                        yv = line_buf[pair + ((sx & 1) ? 2 : 0)];
                        uv = line_buf[pair + 1];
                        vv = line_buf[pair + 3];
                    } else {
                        uv = line_buf[pair + 0];
                        yv = line_buf[pair + ((sx & 1) ? 3 : 1)];
                        vv = line_buf[pair + 2];
                    }
                    dst[dx] = yuv_to_bgra_fast(yv, uv, vv);
                }
            }

            /* Single burst copy from cached staging buffer into SHM (eliminates rolling sweep tear!) */
            memcpy(out_px, stage_bgra, FRAME_BYTES);

            if (i2c_fd < 0) {
                hdr->reserved[2] = CAM_SIGNAL_LEGACY;
            } else if (demand && hw_locked == 1) {
                hdr->reserved[2] = CAM_SIGNAL_LOCKED;
                if (!logged_locked) {
                    logged_locked = 1;
                    fprintf(stderr, "V4L2_CAM_LOCKED: seq=%u s1=0x%02x s3=0x%02x\n",
                            seq + 1u, s1, s3);
                }
            } else {
                hdr->reserved[2] = CAM_SIGNAL_WARMING;
            }

            __sync_synchronize();
            hdr->frame_seq = ++seq;
            hdr->active = 1;
            if (seq == 1 || (seq % 150u) == 0) {
                fprintf(stderr, "V4L2_CAM_FRAME: seq=%u dma=%llu bytes=%u sig=%u\n",
                        seq, (unsigned long long)dma_frames, b.bytesused, hdr->reserved[2]);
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
    hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
    __sync_synchronize();
    xioctl(fd, VIDIOC_STREAMOFF, &type);
    fprintf(stderr, "V4L2_CAM_STOP: published_seq=%u dma=%llu\n", seq, (unsigned long long)dma_frames);

cleanup:
    for (unsigned i = 0; i < nbufs; i++) {
        if (bufs[i] != NULL) {
            munmap(bufs[i], blens[i]);
        }
    }
    if (i2c_fd >= 0) {
        close(i2c_fd);
    }
    close(fd);
    munmap(shm, SHM_BYTES);
    return g_stop ? 0 : 1;
}
