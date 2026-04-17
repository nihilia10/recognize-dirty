/**
 * test_host.c
 *
 * Host-side unit tests for cleanliness_detector.
 * No ESP-IDF required — compiles with plain gcc/clang.
 *
 * Build:
 *   gcc -O2 -Wall -Wextra -o test_host test_host.c cleanliness_detector.c && ./test_host
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>
#include "cleanliness_detector.h"

/* ── Helper: fill a synthetic RGB565 frame ───────────────────────────────── */
static uint8_t *make_rgb565(int w, int h, uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t *buf = (uint8_t *)malloc((size_t)w * h * 2);
    if (!buf) { perror("malloc"); exit(1); }
    /* Encode RGB888 → RGB565 little-endian */
    uint8_t lo = ((g & 0x1C) << 3) | (b >> 3);
    uint8_t hi = (r & 0xF8) | (g >> 5);
    for (int i = 0; i < w * h; i++) {
        buf[i * 2    ] = lo;
        buf[i * 2 + 1] = hi;
    }
    return buf;
}

/* ── Helper: fill a synthetic GRAY8 frame ────────────────────────────────── */
static uint8_t *make_gray8(int w, int h, uint8_t brightness)
{
    uint8_t *buf = (uint8_t *)malloc((size_t)w * h);
    if (!buf) { perror("malloc"); exit(1); }
    memset(buf, brightness, (size_t)w * h);
    return buf;
}

/* Add random noise to a grayscale buffer in-place */
static void add_noise(uint8_t *buf, int n, uint8_t amplitude)
{
    srand(42);
    for (int i = 0; i < n; i++) {
        int v = buf[i] + (rand() % (amplitude * 2 + 1)) - amplitude;
        buf[i] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
    }
}

/* Add random dark blobs to a grayscale buffer */
static void add_dark_blobs(uint8_t *buf, int w, int h, int count)
{
    srand(7);
    for (int k = 0; k < count; k++) {
        int cx = rand() % w;
        int cy = rand() % h;
        int r  = 5 + rand() % 15;
        for (int y = cy - r; y <= cy + r; y++) {
            for (int x = cx - r; x <= cx + r; x++) {
                if (x < 0 || x >= w || y < 0 || y >= h) continue;
                if ((x-cx)*(x-cx) + (y-cy)*(y-cy) <= r*r)
                    buf[y * w + x] = 20 + rand() % 20;
            }
        }
    }
}

/* ── Test cases ──────────────────────────────────────────────────────────── */

static int test_clean_white_surface(void)
{
    printf("[TEST] clean white surface (RGB565) … ");
    int w = 320, h = 240;
    uint8_t *frame = make_rgb565(w, h, 220, 215, 210);  /* off-white */
    cd_result_t r;
    cd_analyze(frame, w, h, CD_FMT_RGB565, NULL, &r);
    free(frame);

    printf("score=%u label='%s'\n", r.score, cd_label(r.score));
    assert(r.score >= 70 && "Expected high score for clean white surface");
    return 1;
}

static int test_dirty_spotted_surface(void)
{
    printf("[TEST] dirty surface with blobs (GRAY8) … ");
    int w = 320, h = 240;
    uint8_t *frame = make_gray8(w, h, 180);
    add_dark_blobs(frame, w, h, 15);  /* 15 dark stains */
    add_noise(frame, w * h, 20);

    cd_result_t r;
    cd_analyze(frame, w, h, CD_FMT_GRAY8, NULL, &r);
    free(frame);

    printf("score=%u stain=%u var=%u label='%s'\n",
           r.score, r.dark_stain, r.variance, cd_label(r.score));
    assert(r.score < 70 && "Expected low score for dirty surface");
    return 1;
}

static int test_low_light(void)
{
    printf("[TEST] low-light scene (GRAY8) … ");
    int w = 160, h = 120;
    uint8_t *frame = make_gray8(w, h, 20);   /* very dark */
    cd_result_t r;
    cd_analyze(frame, w, h, CD_FMT_GRAY8, NULL, &r);
    free(frame);

    printf("low_light=%u score=%u\n", r.low_light, r.score);
    assert(r.low_light == 1 && "Expected low_light flag");
    return 1;
}

static int test_yellow_cast_detected(void)
{
    printf("[TEST] yellow-cast surface (RGB565) … ");
    int w = 320, h = 240;
    /* Strong yellow: R=220, G=200, B=50 */
    uint8_t *frame = make_rgb565(w, h, 220, 200, 50);
    cd_result_t r;
    cd_analyze(frame, w, h, CD_FMT_RGB565, NULL, &r);
    free(frame);

    printf("score=%u color_cast=%u label='%s'\n",
           r.score, r.color_cast, cd_label(r.score));
    assert(r.color_cast > 20 && "Expected colour cast penalty for yellow frame");
    return 1;
}

static int test_custom_thresholds(void)
{
    printf("[TEST] custom thresholds (strict edge sensitivity) … ");
    int w = 320, h = 240;
    uint8_t *frame = make_gray8(w, h, 150);
    add_noise(frame, w * h, 15);  /* moderate texture */

    cd_config_t cfg;
    cd_default_config(&cfg);
    cfg.edge    = 10;    /* very sensitive */
    cfg.w_edge  = 60;    /* heavy penalty for edges */
    cfg.w_stain = 20;
    cfg.w_variance = 10;
    cfg.w_color = 10;

    cd_result_t r_strict, r_default;
    cd_analyze(frame, w, h, CD_FMT_GRAY8, &cfg,  &r_strict);
    cd_analyze(frame, w, h, CD_FMT_GRAY8, NULL,  &r_default);
    free(frame);

    printf("strict_score=%u  default_score=%u\n",
           r_strict.score, r_default.score);
    assert(r_strict.score <= r_default.score
           && "Strict thresholds should produce equal or lower score");
    return 1;
}

static int test_default_config_roundtrip(void)
{
    printf("[TEST] cd_default_config values … ");
    cd_config_t cfg;
    cd_default_config(&cfg);
    assert(cfg.dark_pixel     == CD_THR_DARK_PIXEL);
    assert(cfg.edge           == CD_THR_EDGE);
    assert(cfg.min_brightness == CD_THR_MIN_BRIGHTNESS);
    assert(cfg.w_edge + cfg.w_stain + cfg.w_variance + cfg.w_color == 100);
    printf("OK (weights sum to 100)\n");
    return 1;
}

/* ── Entry point ─────────────────────────────────────────────────────────── */
int main(void)
{
    printf("=== cleanliness_detector host tests ===\n");
    printf("Processing resolution: %d×%d\n\n", CD_PROC_W, CD_PROC_H);

    int passed = 0;
    passed += test_default_config_roundtrip();
    passed += test_clean_white_surface();
    passed += test_dirty_spotted_surface();
    passed += test_low_light();
    passed += test_yellow_cast_detected();
    passed += test_custom_thresholds();

    printf("\n%d / 6 tests passed.\n", passed);
    return (passed == 6) ? 0 : 1;
}
