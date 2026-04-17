/**
 * test_webcam_sdl.c
 *
 * Live webcam viewer + cleanliness_detector overlay.
 * Captures YUYV from V4L2, converts to RGB for SDL2, runs cd_analyze,
 * and draws a score HUD on top.
 *
 * Build:
 *   gcc -O2 -Wall -Wextra -o test_webcam_sdl \
 *       test_webcam_sdl.c cleanliness_detector.c \
 *       $(pkg-config --cflags --libs sdl2)
 *
 * Run:
 *   ./test_webcam_sdl [/dev/videoN]
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>

#include <SDL2/SDL.h>
#include "cleanliness_detector.h"

/* ── Config ──────────────────────────────────────────────────────────────── */
#define DEFAULT_DEVICE  "/dev/video0"
#define CAP_WIDTH       320
#define CAP_HEIGHT      240
#define N_BUFFERS       2
#define WIN_SCALE       2   /* display at 2× — 640×480 window */

/* ── V4L2 helpers ────────────────────────────────────────────────────────── */
static int xioctl(int fd, unsigned long req, void *arg)
{
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

typedef struct { void *start; size_t length; } buf_t;

/* ── YUYV → RGB24 conversion ─────────────────────────────────────────────── */
static inline int clamp_u8(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }

static void yuyv_to_rgb(const uint8_t *yuyv, uint8_t *rgb,
                        int width, int height)
{
    /* Each pair of pixels shares one U and one V */
    for (int i = 0; i < width * height / 2; i++) {
        int y0 = yuyv[i*4 + 0];
        int u  = yuyv[i*4 + 1] - 128;
        int y1 = yuyv[i*4 + 2];
        int v  = yuyv[i*4 + 3] - 128;

        int c0 = y0 - 16, c1 = y1 - 16;
        int d  = u, e = v;

        rgb[i*6 + 0] = (uint8_t)clamp_u8((298*c0 + 409*e + 128) >> 8);
        rgb[i*6 + 1] = (uint8_t)clamp_u8((298*c0 - 100*d - 208*e + 128) >> 8);
        rgb[i*6 + 2] = (uint8_t)clamp_u8((298*c0 + 516*d + 128) >> 8);

        rgb[i*6 + 3] = (uint8_t)clamp_u8((298*c1 + 409*e + 128) >> 8);
        rgb[i*6 + 4] = (uint8_t)clamp_u8((298*c1 - 100*d - 208*e + 128) >> 8);
        rgb[i*6 + 5] = (uint8_t)clamp_u8((298*c1 + 516*d + 128) >> 8);
    }
}

/* ── SDL draw helpers ────────────────────────────────────────────────────── */

/* Draw a filled rectangle */
static void fill_rect(SDL_Renderer *r, int x, int y, int w, int h,
                      uint8_t R, uint8_t G, uint8_t B, uint8_t A)
{
    SDL_SetRenderDrawBlendMode(r, A < 255 ? SDL_BLENDMODE_BLEND : SDL_BLENDMODE_NONE);
    SDL_SetRenderDrawColor(r, R, G, B, A);
    SDL_Rect rect = {x, y, w, h};
    SDL_RenderFillRect(r, &rect);
}

/* Draw a horizontal progress bar */
static void draw_bar(SDL_Renderer *ren, int x, int y, int w, int h,
                     uint8_t value,            /* 0-100 */
                     uint8_t R, uint8_t G, uint8_t B)
{
    /* Background */
    fill_rect(ren, x, y, w, h, 40, 40, 40, 200);
    /* Fill */
    int filled = value * w / 100;
    if (filled > 0)
        fill_rect(ren, x, y, filled, h, R, G, B, 220);
}

/* Minimal bitmap font: 5×7 glyphs for 0-9, A-Z, space, /, % and a few symbols.
 * Each glyph is 5 columns × 7 rows, packed MSB-first per row into 5 bytes. */
static const uint8_t FONT5X7[][7] = {
    /* 0 */ {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E},
    /* 1 */ {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
    /* 2 */ {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F},
    /* 3 */ {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E},
    /* 4 */ {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02},
    /* 5 */ {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},
    /* 6 */ {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E},
    /* 7 */ {0x1F,0x01,0x02,0x04,0x08,0x08,0x08},
    /* 8 */ {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E},
    /* 9 */ {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C},
    /* A */ {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11},
    /* B */ {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E},
    /* C */ {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E},
    /* D */ {0x1E,0x09,0x11,0x11,0x11,0x09,0x1E},
    /* E */ {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F},
    /* F */ {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10},
    /* G */ {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F},
    /* H */ {0x11,0x11,0x11,0x1F,0x11,0x11,0x11},
    /* I */ {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E},
    /* J */ {0x07,0x02,0x02,0x02,0x02,0x12,0x0C},
    /* K */ {0x11,0x12,0x14,0x18,0x14,0x12,0x11},
    /* L */ {0x10,0x10,0x10,0x10,0x10,0x10,0x1F},
    /* M */ {0x11,0x1B,0x15,0x15,0x11,0x11,0x11},
    /* N */ {0x11,0x11,0x19,0x15,0x13,0x11,0x11},
    /* O */ {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},
    /* P */ {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10},
    /* Q */ {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D},
    /* R */ {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11},
    /* S */ {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E},
    /* T */ {0x1F,0x04,0x04,0x04,0x04,0x04,0x04},
    /* U */ {0x11,0x11,0x11,0x11,0x11,0x11,0x0E},
    /* V */ {0x11,0x11,0x11,0x11,0x11,0x0A,0x04},
    /* W */ {0x11,0x11,0x11,0x15,0x15,0x1B,0x11},
    /* X */ {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11},
    /* Y */ {0x11,0x11,0x11,0x0A,0x04,0x04,0x04},
    /* Z */ {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F},
    /* sp*/ {0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    /* / */ {0x01,0x01,0x02,0x04,0x08,0x10,0x10},
    /* : */ {0x00,0x04,0x00,0x00,0x04,0x00,0x00},
    /* - */ {0x00,0x00,0x00,0x1F,0x00,0x00,0x00},
};

static int char_index(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'Z') return 10 + (c - 'A');
    if (c >= 'a' && c <= 'z') return 10 + (c - 'a');
    if (c == ' ') return 36;
    if (c == '/') return 37;
    if (c == ':') return 38;
    if (c == '-') return 39;
    return 36; /* unknown → space */
}

static void draw_char(SDL_Renderer *ren, int x, int y, char c, int scale,
                      uint8_t R, uint8_t G, uint8_t B)
{
    int idx = char_index(c);
    SDL_SetRenderDrawColor(ren, R, G, B, 255);
    for (int row = 0; row < 7; row++) {
        uint8_t bits = FONT5X7[idx][row];
        for (int col = 0; col < 5; col++) {
            if (bits & (0x10 >> col)) {
                SDL_Rect px = {x + col*scale, y + row*scale, scale, scale};
                SDL_RenderFillRect(ren, &px);
            }
        }
    }
}

static void draw_text(SDL_Renderer *ren, int x, int y, const char *s, int scale,
                      uint8_t R, uint8_t G, uint8_t B)
{
    for (; *s; s++, x += (5 + 1) * scale)
        draw_char(ren, x, y, *s, scale, R, G, B);
}

/* ── HUD ─────────────────────────────────────────────────────────────────── */
static void draw_hud(SDL_Renderer *ren, const cd_result_t *r,
                     int win_w, int win_h)
{
    /* Semi-transparent panel on the left */
    int pw = 200, ph = win_h;
    fill_rect(ren, 0, 0, pw, ph, 0, 0, 0, 160);

    int tx = 8, ty = 8, sc = 2;

    /* Score — big */
    char buf[32];
    snprintf(buf, sizeof(buf), "SCORE");
    draw_text(ren, tx, ty, buf, sc, 200, 200, 200);
    ty += 7*sc + 4;

    snprintf(buf, sizeof(buf), "%d/100", r->score);
    /* Colour: green ≥ 70, yellow ≥ 40, red < 40 */
    uint8_t sr = 80, sg = 200, sb = 80;
    if (r->score < 70) { sr = 230; sg = 180; sb = 30; }
    if (r->score < 40) { sr = 230; sg =  60; sb = 60; }
    draw_text(ren, tx, ty, buf, sc+1, sr, sg, sb);
    ty += 7*(sc+1) + 4;

    /* Label */
    const char *lbl = cd_label(r->score);
    if (r->low_light) lbl = "LOW LIGHT";
    draw_text(ren, tx, ty, lbl, sc, 200, 200, 100);
    ty += 7*sc + 12;

    /* Sub-score bars */
    struct { const char *name; uint8_t val; uint8_t r,g,b; } bars[] = {
        { "EDGES",    r->edge_density, 200, 100,  50 },
        { "STAIN",    r->dark_stain,   100, 100, 220 },
        { "VARIANCE", r->variance,     220, 180,  50 },
        { "COLOR",    r->color_cast,   200,  80, 200 },
    };
    int bw = pw - 2*tx, bh = 10;
    for (int i = 0; i < 4; i++) {
        draw_text(ren, tx, ty, bars[i].name, 1, 180, 180, 180);
        ty += 8;
        draw_bar(ren, tx, ty, bw, bh, bars[i].val,
                 bars[i].r, bars[i].g, bars[i].b);
        ty += bh + 6;
    }

    ty += 4;
    snprintf(buf, sizeof(buf), "BRIGHT:%d", r->mean_brightness);
    draw_text(ren, tx, ty, buf, 1, 160, 160, 160);

    /* Small "DIRTY" / "CLEAN" banner at bottom of window */
    (void)win_w;
    int banny = win_h - 7*sc - 8;
    if (r->low_light) {
        fill_rect(ren, 0, banny-4, pw, 7*sc+12, 80, 60, 0, 200);
        draw_text(ren, tx, banny, "LOW LIGHT", sc, 255, 200, 0);
    } else if (r->score < 40) {
        fill_rect(ren, 0, banny-4, pw, 7*sc+12, 120, 0, 0, 200);
        draw_text(ren, tx, banny, "DIRTY", sc, 255, 80, 80);
    } else if (r->score >= 70) {
        fill_rect(ren, 0, banny-4, pw, 7*sc+12, 0, 80, 0, 200);
        draw_text(ren, tx, banny, "CLEAN", sc, 80, 255, 80);
    }
}

/* ── Main ────────────────────────────────────────────────────────────────── */
int main(int argc, char *argv[])
{
    const char *dev = (argc > 1) ? argv[1] : DEFAULT_DEVICE;

    /* ── Open V4L2 device ── */
    int fd = open(dev, O_RDWR | O_NONBLOCK);
    if (fd < 0) { perror("open"); return 1; }

    struct v4l2_capability cap;
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) { perror("QUERYCAP"); return 1; }

    struct v4l2_format fmt = {0};
    fmt.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width       = CAP_WIDTH;
    fmt.fmt.pix.height      = CAP_HEIGHT;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field       = V4L2_FIELD_INTERLACED;
    if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0) { perror("S_FMT"); return 1; }
    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_YUYV) {
        fprintf(stderr, "YUYV not supported\n"); return 1;
    }
    int W = (int)fmt.fmt.pix.width;
    int H = (int)fmt.fmt.pix.height;

    struct v4l2_requestbuffers req = {0};
    req.count = N_BUFFERS; req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0) { perror("REQBUFS"); return 1; }

    buf_t bufs[N_BUFFERS];
    for (unsigned i = 0; i < req.count; i++) {
        struct v4l2_buffer b = {0};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP; b.index = i;
        xioctl(fd, VIDIOC_QUERYBUF, &b);
        bufs[i].length = b.length;
        bufs[i].start  = mmap(NULL, b.length, PROT_READ|PROT_WRITE,
                               MAP_SHARED, fd, b.m.offset);
        if (bufs[i].start == MAP_FAILED) { perror("mmap"); return 1; }
        xioctl(fd, VIDIOC_QBUF, &b);
    }
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    xioctl(fd, VIDIOC_STREAMON, &type);

    /* ── SDL init ── */
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        fprintf(stderr, "SDL_Init: %s\n", SDL_GetError()); return 1;
    }
    int win_w = W * WIN_SCALE, win_h = H * WIN_SCALE;
    SDL_Window *win = SDL_CreateWindow(
        "Cleanliness Detector",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        win_w, win_h, 0);
    SDL_Renderer *ren = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED);
    SDL_Texture  *tex = SDL_CreateTexture(ren, SDL_PIXELFORMAT_RGB24,
                                          SDL_TEXTUREACCESS_STREAMING, W, H);

    uint8_t *rgb_buf = (uint8_t *)malloc((size_t)W * H * 3);
    if (!rgb_buf) { perror("malloc"); return 1; }

    cd_config_t cfg;
    cd_default_config(&cfg);
    cd_result_t result = {0};

    printf("Camera: %s  %dx%d  |  Window: %dx%d\n", dev, W, H, win_w, win_h);
    printf("Press Q or close the window to quit.\n");

    int running = 1;
    while (running) {
        /* ── SDL events ── */
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) running = 0;
            if (ev.type == SDL_KEYDOWN &&
                (ev.key.keysym.sym == SDLK_q ||
                 ev.key.keysym.sym == SDLK_ESCAPE)) running = 0;
        }

        /* ── Grab frame ── */
        fd_set fds; FD_ZERO(&fds); FD_SET(fd, &fds);
        struct timeval tv = {0, 33333}; /* ~30 fps poll */
        if (select(fd + 1, &fds, NULL, NULL, &tv) <= 0) continue;

        struct v4l2_buffer b = {0};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) { perror("DQBUF"); break; }

        /* ── Analyze ── */
        cd_analyze((const uint8_t *)bufs[b.index].start,
                   (uint16_t)W, (uint16_t)H,
                   CD_FMT_YUV422, &cfg, &result);

        /* ── Convert YUYV → RGB for display ── */
        yuyv_to_rgb((const uint8_t *)bufs[b.index].start, rgb_buf, W, H);

        xioctl(fd, VIDIOC_QBUF, &b);

        /* ── Render ── */
        SDL_UpdateTexture(tex, NULL, rgb_buf, W * 3);
        SDL_RenderClear(ren);
        SDL_RenderCopy(ren, tex, NULL, NULL);  /* stretch to window */
        draw_hud(ren, &result, win_w, win_h);
        SDL_RenderPresent(ren);
    }

    /* ── Cleanup ── */
    free(rgb_buf);
    SDL_DestroyTexture(tex);
    SDL_DestroyRenderer(ren);
    SDL_DestroyWindow(win);
    SDL_Quit();

    xioctl(fd, VIDIOC_STREAMOFF, &type);
    for (unsigned i = 0; i < req.count; i++)
        munmap(bufs[i].start, bufs[i].length);
    close(fd);
    return 0;
}
