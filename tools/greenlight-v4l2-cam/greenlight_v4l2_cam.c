/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * greenlight-v4l2-cam — ADV7182 -> IPU2 CSI1 -> IC_PRP -> IC_PRPVF -> /dev/shm/greenlight-camera.bgra
 *
 * Captures real Stock BT.656-4 UYVY/YUYV frames from /dev/video6 (ipu2_ic_prpvf
 * capture, CSI_DATA_DEST=IC, 720x480 UYVY V4L2_FIELD_INTERLACED_BT field=9),
 * copies each row once from uncached CMA DMA into L1-cached RAM, converts
 * directly to native 720x480 RGB565 (zero CPU scaling), and publishes lock-free
 * into a 2-slot ping-pong shared-memory surface (64-byte GLPR header + two
 * 4096-aligned 692,224 B slots) for tear-free 60 fps backup camera compositing
 * under dynamic guides.
 *
 * Eliminates the i.MX6Q IPUv3 CSI + ADV718x free-run -> live NTSC-M vertical
 * rolling-shutter erratum unconditionally via CSI -> IC hardware framing plus
 * clean driver/userspace separation:
 *   1. ADV7182 differential CVBS (0x00=0x0E, 0x52..0x60=0xB0), exact Stock
 *      Mazda 74.00.324A BT.656-4 (0x04=0xD5, 0x31=0x02 NEWAVMODE=0, 0xE5=0x25,
 *      0xE6=0x4F), pure black free-run (0x0C=0x02, 0x0D=0x88), and 1x drive
 *      strength (0xF4=0x00) are owned exclusively by the kernel adv7180 driver
 *      (patch 0012 + DTS). This daemon performs ZERO raw I2C writes (never
 *      glitches BT.656 post-STREAMON and never desyncs state->register_page).
 *   2. Read-only polls ADV7182 STATUS1 (0x10 bit 0 = IN_LOCK) & STATUS3
 *      (0x13 bit 4 = FREE_RUN_ACT) over /dev/i2c-1 (0x20, registers 0x00..0x3F
 *      are page-mirrored so 0x0E is never touched) while Reverse is active:
 *      publishes camera_signal_state in ProjectionHeader.reserved[2]
 *      (0=legacy, 1=warming_up/unlocked, 2=hardware_locked_ready) and runs a
 *      1-shot VIDIOC_STREAMOFF -> re-QBUF -> VIDIOC_STREAMON V-sync snap +
 *      2-frame transient drop on the first hardware lock of each Reverse session.
 *   3. Enables V4L2_CID_ADV_FAST_SWITCH=1 and i.MX6Q Frame Interval Monitor
 *      (V4L2_CID_IMX_FIM_*) with automatic V4L2 subdev fallback for MC-centric
 *      /dev/video6 (adv7182/adv7180 subdev for Fast Switch, ipu2_csi1 subdev
 *      for FIM when active) and non-blocking POLLPRI event drain (plus
 *      V4L2_BUF_FLAG_ERROR recovery), emitting zero spurious warnings.
 *
 * Copyright (C) 2026 Greenlight OS Contributors
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "cam_resync_policy.h"
#include "cam_shm_rgb565.h"

#define SHM_PATH "/dev/shm/greenlight-camera.bgra"
#define DEFAULT_DEV "/dev/video6"
#define V4L2_SYSFS_CLASS_DIR "/sys/class/video4linux"
#define ADV7182_I2C_DEV "/dev/i2c-1"
#define ADV7182_I2C_ADDR 0x20u
#define REQ_SRC_W 720u
#define REQ_SRC_H 480u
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

static volatile sig_atomic_t g_stop = 0;

/* L1-cached row buffers: single burst read from uncached CMA DMA + burst row write into inactive SHM slot */
static uint8_t line_buf[MAX_ROW_BYTES];
static uint16_t line_rgb565[CAM_MAX_WIDTH];
static CamYuvLut g_yuv_lut;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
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

static void cam_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void cam_log(const char *fmt, ...) {
    char msg[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    uint64_t ms = mono_ms();
    fprintf(stderr, "[%llu.%03llu] %s",
            (unsigned long long)(ms / 1000u),
            (unsigned long long)(ms % 1000u),
            msg);
}

static int adv7182_open_i2c(void) {
    int i2c_fd = open(ADV7182_I2C_DEV, O_RDWR);
    if (i2c_fd < 0) {
        cam_log("V4L2_CAM_WARN: open %s failed (%s); legacy mode (reserved[2]=0)\n",
                ADV7182_I2C_DEV, strerror(errno));
        return -1;
    }
    if (ioctl(i2c_fd, I2C_SLAVE_FORCE, ADV7182_I2C_ADDR) < 0) {
        cam_log("V4L2_CAM_WARN: I2C_SLAVE_FORCE 0x%02x failed (%s); legacy mode\n",
                ADV7182_I2C_ADDR, strerror(errno));
        close(i2c_fd);
        return -1;
    }
    return i2c_fd;
}

/* Strictly read-only register read (used ONLY for page-mirrored STATUS1 0x10 & STATUS3 0x13).
 * Never writes register 0x0E or any control register so kernel adv7180 state->register_page
 * and BT.656 timing remain 100% undisturbed. */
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

static int is_v4l_subdev_entry(const char *name) {
    if (name == NULL || strncmp(name, "v4l-subdev", 10) != 0 || name[10] == '\0') {
        return 0;
    }
    for (const char *p = name + 10; *p != '\0'; p++) {
        if (*p < '0' || *p > '9') {
            return 0;
        }
    }
    return 1;
}

static int open_v4l_subdev_by_names(const char *const *targets, size_t n_targets,
                                    char *out_dev, size_t out_cap) {
    DIR *dir = opendir(V4L2_SYSFS_CLASS_DIR);
    if (dir == NULL) {
        return -1;
    }
    int found_fd = -1;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        if (!is_v4l_subdev_entry(ent->d_name)) {
            continue;
        }
        char name_path[128];
        int n = snprintf(name_path, sizeof(name_path), "%s/%s/name",
                         V4L2_SYSFS_CLASS_DIR, ent->d_name);
        if (n <= 0 || (size_t)n >= sizeof(name_path)) {
            continue;
        }
        int nfd = open(name_path, O_RDONLY);
        if (nfd < 0) {
            continue;
        }
        char buf[128];
        ssize_t r = read(nfd, buf, sizeof(buf) - 1u);
        close(nfd);
        if (r <= 0) {
            continue;
        }
        buf[r] = '\0';
        while (r > 0 && (buf[r - 1] == '\n' || buf[r - 1] == '\r' || buf[r - 1] == ' ')) {
            buf[--r] = '\0';
        }
        int matched = 0;
        for (size_t i = 0; i < n_targets; i++) {
            if (strcmp(buf, targets[i]) == 0) {
                matched = 1;
                break;
            }
        }
        if (!matched) {
            continue;
        }
        char dev_path[64];
        int dn = snprintf(dev_path, sizeof(dev_path), "/dev/%s", ent->d_name);
        if (dn <= 0 || (size_t)dn >= sizeof(dev_path)) {
            continue;
        }
        int sfd = open(dev_path, O_RDWR | O_NONBLOCK);
        if (sfd >= 0) {
            if (out_dev != NULL && out_cap > 0u) {
                snprintf(out_dev, out_cap, "%s", dev_path);
            }
            found_fd = sfd;
            break;
        }
    }
    closedir(dir);
    return found_fd;
}

static int set_v4l2_ctrl_quiet(int fd, uint32_t id, int32_t value) {
    struct v4l2_control ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.id = id;
    ctrl.value = value;
    return xioctl(fd, VIDIOC_S_CTRL, &ctrl);
}

static int set_v4l2_ctrl(int fd, uint32_t id, int32_t value, const char *name) {
    if (set_v4l2_ctrl_quiet(fd, id, value) < 0) {
        cam_log("V4L2_CAM_WARN: VIDIOC_S_CTRL %s (0x%08x=%d) unavailable (%s)\n",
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

static int restart_stream(int fd, unsigned nbufs, const char *reason) {
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMOFF, &type) < 0) {
        cam_log("V4L2_CAM_ERR: restart(%s) VIDIOC_STREAMOFF failed: %s\n",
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
            cam_log("V4L2_CAM_ERR: restart(%s) VIDIOC_QBUF[%u] failed: %s\n",
                    reason, i, strerror(errno));
            return -1;
        }
    }
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
        cam_log("V4L2_CAM_ERR: restart(%s) VIDIOC_STREAMON failed: %s\n",
                reason, strerror(errno));
        return -1;
    }
    (void)drain_fim_events(fd);
    cam_log("V4L2_CAM_RESYNC: reason=%s bufs=%u\n", reason, nbufs);
    return 0;
}

int main(int argc, char **argv) {
    const char *dev = (argc > 1 && argv[1][0] != '\0') ? argv[1] : DEFAULT_DEV;
    setvbuf(stderr, NULL, _IOLBF, 0);
    setvbuf(stdout, NULL, _IOLBF, 0);

    cam_yuv_lut_init(&g_yuv_lut);
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    cam_log("V4L2_CAM_START: dev=%s shm=%s fmt=rgb565_pingpong stride=%u\n",
            dev, SHM_PATH, CAM_SHM_SLOT_STRIDE);

    int shm_fd = open(SHM_PATH, O_RDWR | O_CREAT, 0660);
    if (shm_fd < 0) {
        cam_log("V4L2_CAM_ERR: open %s failed: %s\n", SHM_PATH, strerror(errno));
        return 1;
    }
    struct stat shm_st;
    if (fstat(shm_fd, &shm_st) != 0) {
        cam_log("V4L2_CAM_ERR: fstat %s failed: %s\n", SHM_PATH, strerror(errno));
        close(shm_fd);
        return 1;
    }
    /* Grow SHM if smaller than 2-slot RGB565 size; never shrink an already-mapped file (avoids SIGBUS). */
    if (shm_st.st_size < (off_t)CAM_SHM_TOTAL_BYTES) {
        if (ftruncate(shm_fd, (off_t)CAM_SHM_TOTAL_BYTES) != 0) {
            cam_log("V4L2_CAM_ERR: ftruncate %s failed: %s\n", SHM_PATH, strerror(errno));
            close(shm_fd);
            return 1;
        }
    }
    uint8_t *shm = mmap(NULL, CAM_SHM_TOTAL_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    close(shm_fd);
    if (shm == MAP_FAILED) {
        cam_log("V4L2_CAM_ERR: mmap shm failed: %s\n", strerror(errno));
        return 1;
    }

    CamProjectionHeader *hdr = (CamProjectionHeader *)shm;

    int fd = open(dev, O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        cam_log("V4L2_CAM_ERR: open %s failed: %s\n", dev, strerror(errno));
        munmap(shm, CAM_SHM_TOTAL_BYTES);
        return 1;
    }

    int i2c_fd = adv7182_open_i2c();

    /* Configure NTSC-M 60 Hz before STREAMON on legacy video nodes; MC-centric /dev/video6
     * (V4L2_CAP_IO_MC) omits .vidioc_s_std (-ENOTTY/-EINVAL) and inherits kernel adv7180 NTSC-M. */
    v4l2_std_id std = V4L2_STD_NTSC;
    if (xioctl(fd, VIDIOC_S_STD, &std) < 0 && errno != ENOTTY && errno != EINVAL) {
        cam_log("V4L2_CAM_WARN: VIDIOC_S_STD(NTSC) ignored (%s)\n", strerror(errno));
    }

    /* Configure 720x480 UYVY INTERLACED_BT (field=9) directly via VIDIOC_S_FMT so imx-ic-prpencvf
     * sets interweave_swap=true against ipu2_ic_prpvf:1 field:seq-bt (fallback: INTERLACED -> G_FMT). */
    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = REQ_SRC_W;
    fmt.fmt.pix.height = REQ_SRC_H;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_UYVY;
    fmt.fmt.pix.field = V4L2_FIELD_INTERLACED_BT;
    if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
        memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = REQ_SRC_W;
        fmt.fmt.pix.height = REQ_SRC_H;
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_UYVY;
        fmt.fmt.pix.field = V4L2_FIELD_INTERLACED;
        if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
            cam_log("V4L2_CAM_WARN: VIDIOC_S_FMT 720x480 UYVY interlaced failed (%s); falling back to VIDIOC_G_FMT\n",
                    strerror(errno));
            memset(&fmt, 0, sizeof(fmt));
            fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            if (xioctl(fd, VIDIOC_G_FMT, &fmt) < 0) {
                cam_log("V4L2_CAM_ERR: VIDIOC_G_FMT failed: %s\n", strerror(errno));
                if (i2c_fd >= 0) close(i2c_fd);
                close(fd);
                munmap(shm, CAM_SHM_TOTAL_BYTES);
                return 1;
            }
        }
    }

    int src_w = (int)fmt.fmt.pix.width;
    int src_h = (int)fmt.fmt.pix.height;
    int bpl = (int)fmt.fmt.pix.bytesperline;
    uint32_t pixfmt = fmt.fmt.pix.pixelformat;
    uint32_t field = fmt.fmt.pix.field;
    cam_log("V4L2_CAM_FMT: dev=%s %dx%d bpl=%d sizeimage=%u field=%u fmt=%c%c%c%c\n",
            dev, src_w, src_h, bpl, fmt.fmt.pix.sizeimage, field,
            (char)(pixfmt & 0xff), (char)((pixfmt >> 8) & 0xff),
            (char)((pixfmt >> 16) & 0xff), (char)((pixfmt >> 24) & 0xff));

    size_t row_bytes = (size_t)src_w * 2u;
    size_t rgb565_row_bytes = (size_t)src_w * sizeof(uint16_t);
    size_t rgb565_frame_bytes = rgb565_row_bytes * (size_t)src_h;
    if (src_w <= 0 || src_h <= 0
        || (uint32_t)src_w > CAM_MAX_WIDTH
        || (uint32_t)src_h > CAM_MAX_HEIGHT
        || bpl < (int)row_bytes
        || row_bytes > MAX_ROW_BYTES
        || rgb565_frame_bytes > CAM_SHM_SLOT_STRIDE) {
        cam_log("V4L2_CAM_ERR: invalid capture geometry (%dx%d bpl=%d frame=%zu stride=%u)\n",
                src_w, src_h, bpl, rgb565_frame_bytes, CAM_SHM_SLOT_STRIDE);
        if (i2c_fd >= 0) close(i2c_fd);
        close(fd);
        munmap(shm, CAM_SHM_TOTAL_BYTES);
        return 1;
    }
    if (pixfmt != V4L2_PIX_FMT_UYVY && pixfmt != V4L2_PIX_FMT_YUYV) {
        cam_log("V4L2_CAM_ERR: unsupported pixel format 0x%08x (need UYVY or YUYV)\n", pixfmt);
        if (i2c_fd >= 0) close(i2c_fd);
        close(fd);
        munmap(shm, CAM_SHM_TOTAL_BYTES);
        return 1;
    }
    int is_yuyv = (pixfmt == V4L2_PIX_FMT_YUYV);

    /* Keep ADV7182 Fast Switching enabled across kernel adv7180_s_stream() -> ctrl_handler_setup().
     * On MC-centric /dev/video6 (V4L2_CAP_IO_MC), subdev controls are not inherited on the video node,
     * so transparently fall back to the adv7182/adv7180 V4L2 subdev with zero spurious warnings. */
    if (set_v4l2_ctrl_quiet(fd, GL_V4L2_CID_ADV_FAST_SWITCH, 1) == 0) {
        cam_log("V4L2_CAM_CTRL: ADV_FAST_SWITCH=1 via=video\n");
    } else if (errno == EINVAL || errno == ENOTTY) {
        static const char *const adv_names[] = { "adv7182 1-0020", "adv7180 1-0020" };
        char adv_sd_path[64] = "";
        int adv_sd_fd = open_v4l_subdev_by_names(adv_names, 2u, adv_sd_path, sizeof(adv_sd_path));
        if (adv_sd_fd >= 0) {
            if (set_v4l2_ctrl(adv_sd_fd, GL_V4L2_CID_ADV_FAST_SWITCH, 1, "ADV_FAST_SWITCH") == 0) {
                cam_log("V4L2_CAM_CTRL: ADV_FAST_SWITCH=1 via=subdev(%s)\n", adv_sd_path);
            }
            close(adv_sd_fd);
        }
    } else {
        cam_log("V4L2_CAM_WARN: VIDIOC_S_CTRL ADV_FAST_SWITCH (0x%08x=1) unavailable (%s)\n",
                GL_V4L2_CID_ADV_FAST_SWITCH, strerror(errno));
    }

    /* Tune & enable i.MX6Q Frame Interval Monitor (FIM) + subscribe to rolling/sync-error events:
     *   - NUM=16 frames cuts random EOF IRQ jitter by 4x
     *   - TOL_MIN=55 us catches ~63.5 us 1-line rolling offset without tripping on normal IRQ noise
     *   - TOL_MAX=2500 us discards >=2.5 ms Linux IRQ stalls while NEVER blinding FIM to multi-line
     *     rolls (e.g., 6-line 381 us or 27-line 1777 us vertical roll — 250 us blinded FIM in Drive #4!)
     *   - SKIP=8 skips post-restart settling frames before averaging begins
     * On MC-centric /dev/video6 (CSI1 -> IC_PRP -> IC_PRPVF), FIM controls return -EINVAL/-ENOTTY
     * on the video node because they live on the ipu2_csi1 subdev (and are only registered when the
     * IDMAC pad is active; CSI->IC direct handshake is hardware frame-locked with 0.0 row drift). */
    int fim_ctrl_fd = -1;
    int csi_sd_fd = -1;
    char csi_sd_path[64] = "";
    const char *fim_via = "none";

    if (set_v4l2_ctrl_quiet(fd, GL_V4L2_CID_IMX_FIM_NUM, 16) == 0) {
        fim_ctrl_fd = fd;
        fim_via = "video";
    } else if (errno == EINVAL || errno == ENOTTY) {
        static const char *const csi_names[] = { "ipu2_csi1" };
        csi_sd_fd = open_v4l_subdev_by_names(csi_names, 1u, csi_sd_path, sizeof(csi_sd_path));
        if (csi_sd_fd >= 0) {
            if (set_v4l2_ctrl_quiet(csi_sd_fd, GL_V4L2_CID_IMX_FIM_NUM, 16) == 0) {
                fim_ctrl_fd = csi_sd_fd;
                fim_via = csi_sd_path;
            } else {
                close(csi_sd_fd);
                csi_sd_fd = -1;
            }
        }
    }

    int fim_enabled = 0;
    if (fim_ctrl_fd >= 0) {
        (void)set_v4l2_ctrl(fim_ctrl_fd, GL_V4L2_CID_IMX_FIM_TOL_MIN, 55, "IMX_FIM_TOL_MIN");
        (void)set_v4l2_ctrl(fim_ctrl_fd, GL_V4L2_CID_IMX_FIM_TOL_MAX, 2500, "IMX_FIM_TOL_MAX");
        (void)set_v4l2_ctrl(fim_ctrl_fd, GL_V4L2_CID_IMX_FIM_SKIP, 8, "IMX_FIM_SKIP");
        int fim_en_ok = (set_v4l2_ctrl(fim_ctrl_fd, GL_V4L2_CID_IMX_FIM_ENABLE, 1, "IMX_FIM_ENABLE") == 0);
        if (csi_sd_fd >= 0) {
            close(csi_sd_fd);
            csi_sd_fd = -1;
        }
        if (fim_en_ok) {
            struct v4l2_event_subscription sub;
            memset(&sub, 0, sizeof(sub));
            sub.type = GL_V4L2_EVENT_IMX_FIM_ERR;
            if (xioctl(fd, VIDIOC_SUBSCRIBE_EVENT, &sub) == 0) {
                fim_enabled = 1;
                cam_log("V4L2_CAM_FIM: enabled via=%s cid=0x%08x ev=0x%08x num=16 tol=55..2500 skip=8 cap=%u\n",
                        fim_via, GL_V4L2_CID_IMX_FIM_ENABLE, GL_V4L2_EVENT_IMX_FIM_ERR,
                        MAX_FIM_RESYNCS_PER_REVERSE);
            } else {
                cam_log("V4L2_CAM_WARN: VIDIOC_SUBSCRIBE_EVENT FIM failed (%s)\n", strerror(errno));
            }
        }
    } else {
        struct v4l2_event_subscription sub;
        memset(&sub, 0, sizeof(sub));
        sub.type = GL_V4L2_EVENT_IMX_FIM_ERR;
        int ev_sub_ok = (xioctl(fd, VIDIOC_SUBSCRIBE_EVENT, &sub) == 0);
        if (ev_sub_ok) {
            fim_enabled = 1;
        }
        cam_log("V4L2_CAM_FIM: standby via=csi_ic ev_sub=%s (IDMAC FIM controls inactive on CSI->IC path)\n",
                ev_sub_ok ? "ok" : "absent");
    }

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = NUM_MMAP_BUFS;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0) {
        cam_log("V4L2_CAM_ERR: VIDIOC_REQBUFS(%u) failed: %s\n", NUM_MMAP_BUFS, strerror(errno));
        if (i2c_fd >= 0) close(i2c_fd);
        close(fd);
        munmap(shm, CAM_SHM_TOTAL_BYTES);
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
            cam_log("V4L2_CAM_ERR: VIDIOC_QUERYBUF[%u] failed: %s\n", i, strerror(errno));
            goto cleanup;
        }
        if (b.length < min_frame_bytes) {
            cam_log("V4L2_CAM_ERR: buffer[%u] length %u < required %zu\n", i, b.length, min_frame_bytes);
            goto cleanup;
        }
        blens[i] = b.length;
        bufs[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (bufs[i] == MAP_FAILED) {
            bufs[i] = NULL;
            cam_log("V4L2_CAM_ERR: mmap buf[%u] failed: %s\n", i, strerror(errno));
            goto cleanup;
        }
        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
            cam_log("V4L2_CAM_ERR: initial VIDIOC_QBUF[%u] failed: %s\n", i, strerror(errno));
            goto cleanup;
        }
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
        cam_log("V4L2_CAM_ERR: VIDIOC_STREAMON failed: %s\n", strerror(errno));
        goto cleanup;
    }
    if (fim_enabled) {
        (void)drain_fim_events(fd);
    }
    cam_log("V4L2_CAM_STREAMON: bufs=%u i2c=%s fim=%d\n",
            nbufs, (i2c_fd >= 0) ? "ok" : "absent", fim_enabled);

    hdr->magic = CAM_SHM_MAGIC;
    hdr->width = (uint32_t)src_w;
    hdr->height = (uint32_t)src_h;
    hdr->fps_x10 = 300u;
    hdr->provider_kind = 3u;
    hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
    hdr->reserved[3] = 0u;
    hdr->reserved[4] = CAM_PIXFMT_RGB565_PINGPONG;
    hdr->reserved[5] = CAM_SHM_SLOT_STRIDE;
    __sync_synchronize();

    uint32_t seq = 0u;
    uint32_t current_slot = 1u; /* First published frame lands in slot 0 */
    uint64_t dma_frames = 0u;
    uint64_t rate_window_ms = mono_ms();
    uint64_t rate_window_dma = 0u;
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
            cam_log("V4L2_CAM_ERR: poll failed: %s\n", strerror(errno));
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
                if (restart_stream(fd, nbufs, "imx_fim_interval_error") < 0) {
                    break;
                }
                cam_resync_record_fim(&resync, mono_ms());
                rate_window_ms = mono_ms();
                rate_window_dma = dma_frames;
                post_restart_drop = POST_RESTART_DROP_FRAMES;
                logged_locked = 0;
                hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
                continue;
            } else if (cam_resync_fim_cap_reached(&resync) && !resync.fim_cap_logged) {
                resync.fim_cap_logged = 1;
                cam_log(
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
            cam_log("V4L2_CAM_ERR: VIDIOC_DQBUF failed: %s\n", strerror(errno));
            break;
        }
        if (b.index >= nbufs || bufs[b.index] == NULL) {
            cam_log("V4L2_CAM_ERR: invalid DQBUF index %u\n", b.index);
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
                if (restart_stream(fd, nbufs, "v4l2_buf_flag_error") < 0) {
                    break;
                }
                cam_resync_record_buf_err(&resync, mono_ms());
                rate_window_ms = mono_ms();
                rate_window_dma = dma_frames;
                post_restart_drop = POST_RESTART_DROP_FRAMES;
                logged_locked = 0;
                hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
                continue;
            }
        }

        /* Read-only poll of ADV7182 hardware lock (0x10 bit0=IN_LOCK && 0x13 bit4=FREE_RUN_ACT==0) */
        int hw_locked = -1;
        uint8_t s1 = 0, s3 = 0;
        if (demand && i2c_fd >= 0) {
            hw_locked = adv7182_poll_hw_lock(i2c_fd, &s1, &s3);
            if (cam_resync_should_in_lock_snap(&resync, demand, hw_locked)) {
                /* First hardware lock of this Reverse session -> 1-shot V-sync snap! */
                if (restart_stream(fd, nbufs, "adv7182_in_lock") < 0) {
                    break;
                }
                cam_resync_record_in_lock_snap(&resync, mono_ms());
                rate_window_ms = mono_ms();
                rate_window_dma = dma_frames;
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
                cam_log("V4L2_CAM_ERR: VIDIOC_QBUF[%u] failed: %s\n", b.index, strerror(errno));
                break;
            }
            continue;
        }

        /* Always convert first frame (warm buffer) and every frame while BackupCamera is visible;
         * otherwise keep V4L2 DMA ring hot with ~0.3% CPU for <16 ms FMVSS 111 reverse preemption. */
        if (seq == 0u || demand) {
            const uint8_t *src = (const uint8_t *)bufs[b.index];
            uint32_t next_slot = cam_shm_next_slot(current_slot);
            uint16_t *slot_px = cam_shm_slot_pixels(shm, next_slot);
            int half_h = src_h / 2;

            for (int dy = 0; dy < src_h; dy++) {
                int sy = dy;
                /* Support sequential field layouts (SEQ_TB / SEQ_BT) alongside linear INTERLACED_BT (field=9) */
                if (field == V4L2_FIELD_SEQ_TB) {
                    sy = (dy & 1) ? (half_h + (dy >> 1)) : (dy >> 1);
                } else if (field == V4L2_FIELD_SEQ_BT) {
                    sy = (dy & 1) ? (dy >> 1) : (half_h + (dy >> 1));
                }
                if (sy >= src_h) {
                    sy = src_h - 1;
                }
                /* Single burst read from uncached CMA DMA into L1-cached line_buf */
                memcpy(line_buf, src + (size_t)sy * (size_t)bpl, row_bytes);
                /* Native-width YUV422 -> RGB565 into L1-cached line_rgb565 (zero scaling!) */
                cam_convert_yuv422_row_to_rgb565(&g_yuv_lut, line_buf, line_rgb565, src_w, is_yuyv);
                /* Burst 1440 B row write into the inactive ping-pong SHM slot */
                memcpy(slot_px + (size_t)dy * (size_t)src_w, line_rgb565, rgb565_row_bytes);
            }

            uint32_t sig_state;
            if (i2c_fd < 0) {
                sig_state = CAM_SIGNAL_LEGACY;
            } else if (demand && hw_locked == 1) {
                sig_state = CAM_SIGNAL_LOCKED;
                if (!logged_locked) {
                    logged_locked = 1;
                    cam_log("V4L2_CAM_LOCKED: seq=%u s1=0x%02x s3=0x%02x\n",
                            seq + 1u, s1, s3);
                }
            } else {
                sig_state = CAM_SIGNAL_WARMING;
            }

            cam_shm_publish_slot(shm, next_slot, (uint32_t)src_w, (uint32_t)src_h, sig_state, &seq);
            current_slot = next_slot;

            if (seq == 1u || (seq % 150u) == 0u) {
                uint64_t now_ms = mono_ms();
                uint32_t fps_x10 = (seq == 1u)
                    ? 0u
                    : cam_measure_fps_x10((uint32_t)(dma_frames - rate_window_dma),
                                          (now_ms > rate_window_ms) ? (now_ms - rate_window_ms) : 0u);
                rate_window_ms = now_ms;
                rate_window_dma = dma_frames;
                cam_log("V4L2_CAM_FRAME: seq=%u dma=%llu bytes=%u sig=%u slot=%u fps_x10=%u\n",
                        seq, (unsigned long long)dma_frames, b.bytesused, sig_state, next_slot, fps_x10);
            }
        } else if ((dma_frames % 300u) == 0u) {
            uint64_t now_ms = mono_ms();
            uint32_t fps_x10 = cam_measure_fps_x10(
                (uint32_t)(dma_frames - rate_window_dma),
                (now_ms > rate_window_ms) ? (now_ms - rate_window_ms) : 0u);
            rate_window_ms = now_ms;
            rate_window_dma = dma_frames;
            cam_log("V4L2_CAM_WARM_DMA: dma=%llu published_seq=%u bytes=%u fps_x10=%u\n",
                    (unsigned long long)dma_frames, seq, b.bytesused, fps_x10);
        }

        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) {
            cam_log("V4L2_CAM_ERR: VIDIOC_QBUF[%u] failed: %s\n", b.index, strerror(errno));
            break;
        }
    }

    hdr->active = 0u;
    hdr->reserved[2] = (i2c_fd >= 0) ? CAM_SIGNAL_WARMING : CAM_SIGNAL_LEGACY;
    __sync_synchronize();
    xioctl(fd, VIDIOC_STREAMOFF, &type);
    cam_log("V4L2_CAM_STOP: published_seq=%u dma=%llu\n", seq, (unsigned long long)dma_frames);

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
    munmap(shm, CAM_SHM_TOTAL_BYTES);
    return g_stop ? 0 : 1;
}
