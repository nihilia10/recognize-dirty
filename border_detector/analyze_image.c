/**
 * analyze_image.c
 *
 * CLI wrapper around bd_analyze() for testing the C detector with real images.
 *
 * Usage (called by verify_c.py — feeds raw GRAY8 on stdin):
 *   ./analyze_image <width> <height> [min_abs]
 *     min_abs = 0  → auto-calibrate (bd_calibrate)
 *     min_abs > 0  → use that absolute peak floor
 *
 * stdin:  raw GRAY8 bytes, width×height pixels
 * stdout: BD_PROC_W×BD_PROC_H bytes (grid visualization mask, 0/255 per pixel)
 *         then "H <n> y0 y1 ...\n", "V <n> x0 x1 ...\n", one "x y\n" per point,
 *         terminated by "END\n".
 *
 * Build:
 *   gcc -O2 -o analyze_image analyze_image.c border_detector.c
 */

#include <stdio.h>
#include <stdlib.h>
#include "border_detector.h"

extern uint8_t s_mask[];   /* grid visualization exposed by border_detector.c */

int main(int argc, char *argv[])
{
    if (argc < 3) {
        fprintf(stderr, "usage: analyze_image <w> <h> [min_abs]\n");
        return 1;
    }

    int src_w = atoi(argv[1]);
    int src_h = atoi(argv[2]);
    int min_abs = (argc > 3) ? atoi(argv[3]) : -1;

    size_t n = (size_t)src_w * src_h;
    uint8_t *buf = (uint8_t *)malloc(n);
    if (!buf) { perror("malloc"); return 1; }

    if (fread(buf, 1, n, stdin) != n) {
        fprintf(stderr, "error: expected %zu bytes on stdin\n", n);
        free(buf); return 1;
    }

    bd_config_t cfg;
    bd_default_config(&cfg);
    if (min_abs == 0) {
        cfg.min_abs = bd_calibrate(buf, (uint16_t)src_w, (uint16_t)src_h, BD_FMT_GRAY8);
        fprintf(stderr, "auto min_abs=%u\n", cfg.min_abs);
    } else if (min_abs > 0) {
        cfg.min_abs = (uint8_t)min_abs;
    }

    bd_result_t r;
    bd_analyze(buf, (uint16_t)src_w, (uint16_t)src_h, BD_FMT_GRAY8, &cfg, &r);
    free(buf);

    /* grid visualization */
    fwrite(s_mask, 1, (size_t)BD_PROC_W * BD_PROC_H, stdout);

    /* lines + points as text */
    printf("H %u", r.n_h_lines);
    for (uint8_t i = 0; i < r.n_h_lines; i++) printf(" %u", r.h_lines[i]);
    printf("\nV %u", r.n_v_lines);
    for (uint8_t i = 0; i < r.n_v_lines; i++) printf(" %u", r.v_lines[i]);
    printf("\n");
    for (uint8_t i = 0; i < r.n_points; i++)
        printf("%u %u\n", r.points[i].x, r.points[i].y);
    printf("END\n");
    fflush(stdout);

    fprintf(stderr, "h_lines=%u  v_lines=%u  points=%u\n",
            r.n_h_lines, r.n_v_lines, r.n_points);
    return 0;
}
