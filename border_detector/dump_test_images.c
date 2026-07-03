/**
 * dump_test_images.c
 *
 * Generates the synthetic frames used in the test suite and saves them
 * as PGM files so you can inspect them visually.
 *
 * Build:
 *   gcc -O2 -o dump_test_images dump_test_images.c && ./dump_test_images
 *
 * Output files (open with any image viewer — feh, eog, GIMP, etc.):
 *   out_blank.pgm        — uniform white, no grout
 *   out_tiled.pgm        — synthetic tiled wall (grout every 40 px)
 *   out_tiled_grid.pgm   — detected grout grid (rows/cols the detector found)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "border_detector.h"

/* ── PGM writer ─────────────────────────────────────────────────────────── */
static void save_pgm(const char *path, const uint8_t *buf, int w, int h)
{
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); return; }
    fprintf(f, "P5\n%d %d\n255\n", w, h);
    fwrite(buf, 1, (size_t)(w * h), f);
    fclose(f);
    printf("  saved %s\n", path);
}

/* ── Same helpers as in test_border.c ───────────────────────────────────── */
static uint8_t *make_blank_gray(int w, int h, uint8_t brightness)
{
    uint8_t *buf = (uint8_t *)malloc((size_t)w * h);
    if (!buf) { perror("malloc"); exit(1); }
    memset(buf, brightness, (size_t)w * h);
    return buf;
}

static uint8_t *make_tiled_gray(int w, int h,
                                 int tile_w, int tile_h,
                                 uint8_t tile_bright,
                                 uint8_t grout_bright)
{
    uint8_t *buf = (uint8_t *)malloc((size_t)w * h);
    if (!buf) { perror("malloc"); exit(1); }
    for (int y = 0; y < h; y++) {
        int is_h = (y % tile_h < 2);
        for (int x = 0; x < w; x++) {
            int is_v = (x % tile_w < 2);
            buf[y * w + x] = (is_h || is_v) ? grout_bright : tile_bright;
        }
    }
    return buf;
}

/* ── Expose internal mask for dumping ───────────────────────────────────── */
/* We reach into border_detector.c's static buffer via a thin accessor.
 * Only used here for visual debugging — not part of the public API.       */
extern uint8_t s_mask[];   /* defined in border_detector.c                */

/* ── Main ────────────────────────────────────────────────────────────────── */
int main(void)
{
    const int W = 320, H = 240;

    printf("Generating test images (%dx%d) …\n", W, H);

    /* 1. Blank frame */
    {
        uint8_t *f = make_blank_gray(W, H, 220);
        save_pgm("out_blank.pgm", f, W, H);
        free(f);
    }

    /* 2. Tiled wall → detected grid */
    {
        uint8_t *f = make_tiled_gray(W, H, 40, 40, 200, 30);
        save_pgm("out_tiled.pgm", f, W, H);

        bd_result_t r;
        bd_analyze(f, W, H, BD_FMT_GRAY8, NULL, &r);
        /* s_mask holds the detected grid (rows/cols painted 255) */
        save_pgm("out_tiled_grid.pgm", s_mask, BD_PROC_W, BD_PROC_H);

        printf("  intersections found: %u  (h_lines=%u  v_lines=%u)\n",
               r.n_points, r.n_h_lines, r.n_v_lines);
        free(f);
    }

    printf("Done. Open with: feh out_*.pgm\n");
    return 0;
}
