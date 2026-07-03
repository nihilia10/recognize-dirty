/**
 * test_border.c
 *
 * Host-side tests for border_detector.
 * No ESP-IDF required — compiles with plain gcc/clang.
 *
 * Build:
 *   gcc -O2 -Wall -Wextra -o test_border test_border.c border_detector.c && ./test_border
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>
#include "border_detector.h"

/* ── Helpers ─────────────────────────────────────────────────────────────── */

/* Uniform GRAY8 frame (no grout) */
static uint8_t *make_blank_gray(int w, int h, uint8_t brightness)
{
    uint8_t *buf = (uint8_t *)malloc((size_t)w * h);
    if (!buf) { perror("malloc"); exit(1); }
    memset(buf, brightness, (size_t)w * h);
    return buf;
}

/*
 * Synthetic tiled-wall frame in GRAY8. Grout lines are `grout_px` wide.
 * Works for BOTH polarities: pass grout darker OR lighter than the tile.
 */
static uint8_t *make_tiled_gray(int w, int h,
                                 int tile_w, int tile_h, int grout_px,
                                 uint8_t tile_brightness,
                                 uint8_t grout_brightness)
{
    uint8_t *buf = (uint8_t *)malloc((size_t)w * h);
    if (!buf) { perror("malloc"); exit(1); }

    for (int y = 0; y < h; y++) {
        int is_h_grout = (y % tile_h) < grout_px;
        for (int x = 0; x < w; x++) {
            int is_v_grout = (x % tile_w) < grout_px;
            buf[y * w + x] = (is_h_grout || is_v_grout)
                             ? grout_brightness : tile_brightness;
        }
    }
    return buf;
}

/* ── Tests ───────────────────────────────────────────────────────────────── */

static int test_default_config_values(void)
{
    printf("[TEST] bd_default_config values … ");
    bd_config_t cfg;
    bd_default_config(&cfg);
    assert(cfg.line_d   == BD_LINE_D);
    assert(cfg.smooth_r == BD_SMOOTH_R);
    assert(cfg.bg_div   == BD_BG_DIV);
    assert(cfg.min_abs  == BD_MIN_ABS);
    assert(cfg.rel_pct  == BD_REL_PCT);
    assert(cfg.gap_div  == BD_GAP_DIV);
    printf("OK\n");
    return 1;
}

static int test_null_config_uses_defaults(void)
{
    printf("[TEST] NULL config → same as default … ");
    int w = 320, h = 240;
    uint8_t *frame = make_tiled_gray(w, h, 40, 40, 6, 200, 30);

    bd_result_t r_null, r_default;
    bd_config_t cfg;
    bd_default_config(&cfg);

    bd_analyze(frame, w, h, BD_FMT_GRAY8, NULL,  &r_null);
    bd_analyze(frame, w, h, BD_FMT_GRAY8, &cfg,  &r_default);
    free(frame);

    printf("null_pts=%u  default_pts=%u\n", r_null.n_points, r_default.n_points);
    assert(r_null.n_points  == r_default.n_points);
    assert(r_null.n_h_lines == r_default.n_h_lines);
    assert(r_null.n_v_lines == r_default.n_v_lines);
    return 1;
}

static int test_blank_has_no_intersections(void)
{
    printf("[TEST] blank uniform frame → no intersections … ");
    int w = 320, h = 240;
    uint8_t *frame = make_blank_gray(w, h, 220);

    bd_result_t r;
    bd_analyze(frame, w, h, BD_FMT_GRAY8, NULL, &r);
    free(frame);

    printf("n_points=%u  h_lines=%u  v_lines=%u\n",
           r.n_points, r.n_h_lines, r.n_v_lines);
    assert(r.n_points == 0 && "Blank frame should yield no intersections");
    return 1;
}

static int test_dark_grout_detected(void)
{
    printf("[TEST] tiled wall, DARK grout → intersections … ");
    int w = 320, h = 240;
    uint8_t *frame = make_tiled_gray(w, h, 40, 40, 6, 200, 30);

    bd_result_t r;
    bd_analyze(frame, w, h, BD_FMT_GRAY8, NULL, &r);
    free(frame);

    printf("h_lines=%u  v_lines=%u  n_points=%u\n",
           r.n_h_lines, r.n_v_lines, r.n_points);
    assert(r.n_h_lines > 0 && "Should detect horizontal grout lines");
    assert(r.n_v_lines > 0 && "Should detect vertical grout lines");
    assert(r.n_points > 0  && "Should report intersection points");
    return 1;
}

static int test_light_grout_detected(void)
{
    /* The key win over the old dark-threshold pipeline: LIGHT grout on a
     * darker tile (e.g. white lechada on grey marble) must still be found. */
    printf("[TEST] tiled wall, LIGHT grout (polarity invariance) → intersections … ");
    int w = 320, h = 240;
    uint8_t *frame = make_tiled_gray(w, h, 40, 40, 6, 60, 230);

    bd_result_t r;
    bd_analyze(frame, w, h, BD_FMT_GRAY8, NULL, &r);
    free(frame);

    printf("h_lines=%u  v_lines=%u  n_points=%u\n",
           r.n_h_lines, r.n_v_lines, r.n_points);
    assert(r.n_h_lines > 0 && "Light grout: should detect horizontal lines");
    assert(r.n_v_lines > 0 && "Light grout: should detect vertical lines");
    assert(r.n_points > 0  && "Light grout: should report intersections");
    return 1;
}

static int test_no_horizontal_lines_when_absent(void)
{
    /* A single tall tile with only vertical grout: must not invent H lines. */
    printf("[TEST] vertical grout only → zero horizontal lines … ");
    int w = 320, h = 240;
    /* Vertical stripes only: every row is identical, so the row profile is
     * flat and no horizontal line may be invented. */
    uint8_t *frame = make_blank_gray(w, h, 200);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            if ((x % 40) < 6) frame[y * w + x] = 30;

    bd_result_t r;
    bd_analyze(frame, w, h, BD_FMT_GRAY8, NULL, &r);
    free(frame);

    printf("h_lines=%u  v_lines=%u\n", r.n_h_lines, r.n_v_lines);
    assert(r.n_v_lines > 0  && "Should detect the vertical grout lines");
    assert(r.n_h_lines == 0 && "Must not hallucinate horizontal lines");
    assert(r.n_points  == 0 && "No H lines → no intersections");
    return 1;
}

static int test_output_limits_respected(void)
{
    printf("[TEST] dense grid → outputs stay within limits … ");
    int w = 320, h = 240;
    uint8_t *frame = make_tiled_gray(w, h, 12, 12, 2, 200, 30);

    bd_result_t r;
    bd_analyze(frame, w, h, BD_FMT_GRAY8, NULL, &r);
    free(frame);

    printf("h_lines=%u  v_lines=%u  n_points=%u\n",
           r.n_h_lines, r.n_v_lines, r.n_points);
    assert(r.n_h_lines <= BD_MAX_LINES);
    assert(r.n_v_lines <= BD_MAX_LINES);
    assert(r.n_points  <= BD_MAX_POINTS);
    return 1;
}

static int test_calibrate_reasonable(void)
{
    printf("[TEST] bd_calibrate() returns a sane floor … ");
    int w = 320, h = 240;
    uint8_t *frame = make_tiled_gray(w, h, 40, 40, 6, 200, 30);

    uint8_t floor = bd_calibrate(frame, w, h, BD_FMT_GRAY8);
    free(frame);

    printf("min_abs=%u\n", floor);
    assert(floor >= BD_MIN_ABS && "Floor must be at least the compile-time min");
    assert(floor < 255         && "Floor must not saturate");
    return 1;
}

/* ── Entry point ──────────────────────────────────────────────────────────── */
int main(void)
{
    printf("=== border_detector host tests ===\n");
    printf("Processing resolution: %d x %d\n\n", BD_PROC_W, BD_PROC_H);

    int passed = 0, total = 9;
    passed += test_default_config_values();
    passed += test_null_config_uses_defaults();
    passed += test_blank_has_no_intersections();
    passed += test_dark_grout_detected();
    passed += test_light_grout_detected();
    passed += test_no_horizontal_lines_when_absent();
    passed += test_output_limits_respected();
    passed += test_calibrate_reasonable();
    passed += test_default_config_values();  /* stable across calls */

    printf("\n%d / %d tests passed.\n", passed, total);
    return (passed == total) ? 0 : 1;
}
