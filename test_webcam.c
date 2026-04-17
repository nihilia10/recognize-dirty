/**
 * test_webcam.c
 *
 * PC proof-of-concept: captures frames from /dev/video0 via V4L2 (YUYV) and
 * runs cleanliness_detector on each one. No extra libraries required —
 * just the Linux kernel headers.
 *
 * Build:
 *   gcc -O2 -Wall -Wextra -o test_webcam test_webcam.c cleanliness_detector.c && ./test_webcam
 *
 * Optional: change the device with  ./test_webcam /dev/video1
 *
 * Press Ctrl-C to quit.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>

#include "cleanliness_detector.h"

/* ── Config ──────────────────────────────────────────────────────────────── */
#define DEFAULT_DEVICE  "/dev/video0"
#define CAP_WIDTH       320
#define CAP_HEIGHT      240
#define N_BUFFERS       2       /* mmap'd ring buffers */

/* ── Signal handling ─────────────────────────────────────────────────────── */
static volatile int g_running = 1;
static void on_sigint(int s) { (void)s; g_running = 0; }

/* ── V4L2 helpers ────────────────────────────────────────────────────────── */
static int xioctl(int fd, unsigned long req, void *arg)
{
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

/* ── Buffer ──────────────────────────────────────────────────────────────── */
typedef struct { void *start; size_t length; } buf_t;

/* ── Pretty terminal output ──────────────────────────────────────────────── */
static void print_bar(const char *label, uint8_t val, int width)
{
    int filled = (int)val * width / 100;
    printf("  %-12s [", label);
    for (int i = 0; i < width; i++)
        putchar(i < filled ? '#' : '-');
    printf("] %3u/100\n", val);
}

static void print_result(const cd_result_t *r, int frame)
{
    /* Move cursor up to overwrite previous block after first frame */
    if (frame > 0) printf("\033[13A");

    const char *label = cd_label(r->score);
    printf("\033[2K=== Cleanliness detector — frame %-5d ===\n", frame);
    printf("\033[2K\n");
    printf("\033[2K  Score : %3u / 100   (%s)\n", r->score, label);
    printf("\033[2K  Light : %s\n",
           r->low_light ? "TOO DARK — result unreliable" : "OK");
    printf("\033[2K\n");
    printf("\033[2K  Sub-scores (100 = worst):\n");
    print_bar("Edge density",  r->edge_density, 40);
    print_bar("Dark stain",    r->dark_stain,   40);
    print_bar("Variance",      r->variance,     40);
    print_bar("Color cast",    r->color_cast,   40);
    printf("\033[2K\n");
    printf("\033[2K  Raw: brightness=%u  R=%u G=%u B=%u\n",
           r->mean_brightness, r->mean_r, r->mean_g, r->mean_b);
    printf("\033[2K\n");
    fflush(stdout);
}

/* ── Main ────────────────────────────────────────────────────────────────── */
int main(int argc, char *argv[])
{
    const char *dev = (argc > 1) ? argv[1] : DEFAULT_DEVICE;

    signal(SIGINT, on_sigint);

    /* Open device */
    int fd = open(dev, O_RDWR | O_NONBLOCK);
    if (fd < 0) { perror("open"); return 1; }

    /* Check it is a capture device */
    struct v4l2_capability cap;
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) { perror("VIDIOC_QUERYCAP"); return 1; }
    if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE)) {
        fprintf(stderr, "%s is not a capture device\n", dev); return 1;
    }

    /* Request YUYV at desired resolution */
    struct v4l2_format fmt = {0};
    fmt.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width       = CAP_WIDTH;
    fmt.fmt.pix.height      = CAP_HEIGHT;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field       = V4L2_FIELD_INTERLACED;
    if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) { perror("VIDIOC_S_FMT"); return 1; }

    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_YUYV) {
        fprintf(stderr, "Camera does not support YUYV format\n"); return 1;
    }

    int actual_w = (int)fmt.fmt.pix.width;
    int actual_h = (int)fmt.fmt.pix.height;
    printf("Camera opened: %s  %dx%d YUYV\n", dev, actual_w, actual_h);
    printf("Processing at: %dx%d\n\n", CD_PROC_W, CD_PROC_H);

    /* Request mmap'd buffers */
    struct v4l2_requestbuffers req = {0};
    req.count  = N_BUFFERS;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0) { perror("VIDIOC_REQBUFS"); return 1; }

    buf_t buffers[N_BUFFERS];
    for (unsigned i = 0; i < req.count; i++) {
        struct v4l2_buffer buf = {0};
        buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index  = i;
        if (xioctl(fd, VIDIOC_QUERYBUF, &buf) < 0) { perror("VIDIOC_QUERYBUF"); return 1; }

        buffers[i].length = buf.length;
        buffers[i].start  = mmap(NULL, buf.length,
                                 PROT_READ | PROT_WRITE, MAP_SHARED,
                                 fd, buf.m.offset);
        if (buffers[i].start == MAP_FAILED) { perror("mmap"); return 1; }

        if (xioctl(fd, VIDIOC_QBUF, &buf) < 0) { perror("VIDIOC_QBUF"); return 1; }
    }

    /* Start streaming */
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) { perror("VIDIOC_STREAMON"); return 1; }

    printf("Streaming started. Press Ctrl-C to stop.\n\n");

    cd_config_t cfg;
    cd_default_config(&cfg);
    cd_result_t result;
    int frame = 0;

    while (g_running) {
        /* Wait for a frame (timeout 2 s) */
        fd_set fds;
        FD_ZERO(&fds); FD_SET(fd, &fds);
        struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
        int ret = select(fd + 1, &fds, NULL, NULL, &tv);
        if (ret < 0) { if (errno == EINTR) continue; perror("select"); break; }
        if (ret == 0) { fprintf(stderr, "Timeout waiting for frame\n"); continue; }

        struct v4l2_buffer buf = {0};
        buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_DQBUF, &buf) < 0) { perror("VIDIOC_DQBUF"); break; }

        cd_analyze((const uint8_t *)buffers[buf.index].start,
                   (uint16_t)actual_w,
                   (uint16_t)actual_h,
                   CD_FMT_YUV422,
                   &cfg,
                   &result);

        print_result(&result, frame++);

        if (xioctl(fd, VIDIOC_QBUF, &buf) < 0) { perror("VIDIOC_QBUF"); break; }
    }

    /* Stop streaming */
    xioctl(fd, VIDIOC_STREAMOFF, &type);
    for (unsigned i = 0; i < req.count; i++)
        munmap(buffers[i].start, buffers[i].length);
    close(fd);

    printf("\nStopped after %d frames.\n", frame);
    return 0;
}
