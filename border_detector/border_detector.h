/**
 * border_detector.h
 *
 * Detects grout lines (juntas/comisuras) in tiled-wall images and returns
 * their intersection points — the locations a cleaning robot should target.
 *
 * Algorithm — 1-D line detector + projection  (integer-only, no FPU, no heap)
 * ───────────────────────────────────────────────────────────────────────────
 *  A grout line is a straight, continuous, axis-aligned RIDGE or VALLEY that
 *  crosses the whole frame: it is darker OR lighter than the tile on BOTH
 *  sides. Tile texture (diamonds, marble veins) and specular reflections are
 *  NOT coherent lines, so projecting a line-detector response separates them.
 *
 *   1. Down-sample the source frame to BD_PROC_W × BD_PROC_H (nearest-neighbour),
 *      keeping only luminance.
 *   2. 1-D LINE detector (2nd derivative)  L = |2*I - I[-d] - I[+d]|, taken in
 *      the vertical direction for horizontal lines and vice-versa. |.| makes it
 *      polarity-invariant (finds dark grout AND white grout). A step edge
 *      (reflection/shadow boundary) gives L≈0, so reflections are rejected.
 *   3. Project: mean of L over each row → row profile (horizontal grout lines);
 *      mean over each column → column profile (vertical grout lines).
 *   4. Smooth each profile, then subtract a WIDE moving average (top-hat) to
 *      remove soft shading/reflection ramps, keeping only narrow grout peaks.
 *   5. Peak detection: an ABSOLUTE floor (featureless axes yield nothing) plus a
 *      RELATIVE floor (fraction of the strongest peak), then non-max suppression
 *      enforcing a minimum gap.
 *   6. Every (h_peak, v_peak) crossing is an intersection ("comisura").
 *
 * Why this replaced the old dark-threshold + Sobel pipeline
 * ─────────────────────────────────────────────────────────
 *  - Dark threshold failed on tiles whose grout is LIGHTER than the tile.
 *  - Sobel fired on interior tile texture. The line detector + projection is
 *    polarity-invariant and rejects both texture and reflections.
 *
 * Memory budget
 * ─────────────
 *  s_gray (BD_PROC_W × BD_PROC_H) + s_mask (same, visualization only) +
 *  two 1-D scratch profiles. At 80×60 that is ~9.9 KB — well inside SRAM.
 *
 * Coordinate system
 * ─────────────────
 *  All coordinates in bd_result_t are in processing-space (0..BD_PROC_W-1,
 *  0..BD_PROC_H-1).  To convert back to source-image pixels:
 *    src_x = point.x * src_w / BD_PROC_W
 *    src_y = point.y * src_h / BD_PROC_H
 */

#ifndef BORDER_DETECTOR_H
#define BORDER_DETECTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Processing resolution ─────────────────────────────────────────────────────
 * 160×120 (half QVGA). Buffers total ~40 KB — trivial against the ESP32's
 * 520 KB SRAM. Validated to resolve thin grout lines the old 80×60 blurred out.
 * Override with -DBD_PROC_W / -DBD_PROC_H if you need a smaller footprint. */
#ifndef BD_PROC_W
#define BD_PROC_W  160
#endif
#ifndef BD_PROC_H
#define BD_PROC_H  120
#endif

/* ── Output limits ─────────────────────────────────────────────────────────── */
#define BD_MAX_LINES   16   /* max grout lines detected per axis (H or V)      */
#define BD_MAX_POINTS  64   /* max intersection points in the result            */

/* ── Default tuning constants ──────────────────────────────────────────────── */
#define BD_LINE_D         2   /* line-detector half-spacing, px @ proc res      */
#define BD_SMOOTH_R       1   /* profile smoothing radius (box)                 */
#define BD_BG_DIV         6   /* background window = axis_len / BD_BG_DIV        */
#define BD_MIN_ABS        3   /* absolute floor on line response (0..510)       */
#define BD_REL_PCT       30   /* relative floor: % of the strongest peak         */
#define BD_GAP_DIV       12   /* min gap between peaks = axis_len / BD_GAP_DIV    */

/* ── Input pixel formats ───────────────────────────────────────────────────── */
typedef enum {
    BD_FMT_GRAY8   = 0,  /* 1 byte  per pixel, grayscale                       */
    BD_FMT_RGB565  = 1,  /* 2 bytes per pixel, little-endian (OV2640 default)   */
    BD_FMT_YUV422  = 2,  /* 2 bytes per pixel, YUYV — only Y channel used       */
    BD_FMT_RGB888  = 3,  /* 3 bytes per pixel                                   */
} bd_fmt_t;

/* ── Configuration ─────────────────────────────────────────────────────────── */
typedef struct {
    uint8_t line_d;       /* line-detector half-spacing (px)   default BD_LINE_D  */
    uint8_t smooth_r;     /* profile smoothing radius          default BD_SMOOTH_R*/
    uint8_t bg_div;       /* background window = axis/bg_div    default BD_BG_DIV  */
    uint8_t min_abs;      /* absolute peak floor (line resp.)  default BD_MIN_ABS */
    uint8_t rel_pct;      /* relative peak floor, % of max      default BD_REL_PCT */
    uint8_t gap_div;      /* min peak gap = axis/gap_div        default BD_GAP_DIV  */
} bd_config_t;

/* ── A 2-D point in processing-space coordinates ───────────────────────────── */
typedef struct {
    uint8_t x;   /* column [0, BD_PROC_W) */
    uint8_t y;   /* row    [0, BD_PROC_H) */
} bd_point_t;

/* ── Analysis result ───────────────────────────────────────────────────────── */
typedef struct {
    /* Intersection points ("comisuras") — primary robot target list */
    uint8_t    n_points;
    bd_point_t points[BD_MAX_POINTS];

    /* Individual grout lines (useful for navigation / debugging), sorted asc. */
    uint8_t  n_h_lines;
    uint8_t  h_lines[BD_MAX_LINES];   /* row indices of horizontal grout lines  */
    uint8_t  n_v_lines;
    uint8_t  v_lines[BD_MAX_LINES];   /* col indices of vertical grout lines    */
} bd_result_t;

/* ── Public API ────────────────────────────────────────────────────────────── */

/**
 * bd_default_config() — populate *cfg with compile-time defaults.
 * Call this first, then override individual fields as needed.
 */
void bd_default_config(bd_config_t *cfg);

/**
 * bd_calibrate() — suggest an absolute peak floor (min_abs) for a surface.
 *
 * Runs the line-detector projection on one frame and returns a noise-aware
 * floor: high enough to reject the background line-response noise of a
 * featureless/reflective tile, low enough to keep real grout peaks. Call once
 * when the robot faces a new wall; store the result in cfg.min_abs.
 *
 * @param pixels  Raw frame buffer (same format as bd_analyze).
 * @param src_w   Frame width  in pixels.
 * @param src_h   Frame height in pixels.
 * @param fmt     Pixel format.
 * @return        Suggested min_abs value.
 */
uint8_t bd_calibrate(const uint8_t *pixels,
                     uint16_t       src_w,
                     uint16_t       src_h,
                     bd_fmt_t       fmt);

/**
 * bd_analyze() — run the border-detection pipeline on one frame.
 *
 * @param pixels  Raw frame buffer (must remain valid for the duration of the call).
 * @param src_w   Frame width  in pixels.
 * @param src_h   Frame height in pixels.
 * @param fmt     Pixel format of the buffer.
 * @param cfg     Pipeline config — pass NULL to use compile-time defaults.
 * @param result  Output struct to fill.
 */
void bd_analyze(const uint8_t     *pixels,
                uint16_t           src_w,
                uint16_t           src_h,
                bd_fmt_t           fmt,
                const bd_config_t *cfg,
                bd_result_t       *result);

#ifdef __cplusplus
}
#endif
#endif /* BORDER_DETECTOR_H */
