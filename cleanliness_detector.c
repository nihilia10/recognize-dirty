/**
 * cleanliness_detector.c
 *
 * Integer-only cleanliness detection — no libm, no FPU, no heap allocation.
 *
 * Algorithm overview
 * ──────────────────
 *  Step 1  Down-sample the source frame to CD_PROC_W × CD_PROC_H using
 *          nearest-neighbour (a single multiply+shift per pixel).
 *
 *  Step 2  Extract a grayscale (Y) plane and, when the format carries colour,
 *          accumulate mean R, G, B values.
 *
 *  Step 3  Compute four independent metrics on the Y plane:
 *
 *    a) Edge density   — 3×3 Sobel, count pixels where |G| > threshold.
 *                        High count → debris / clutter present.
 *
 *    b) Dark-stain ratio — count pixels below a brightness threshold.
 *                        High count → spills, stains, grime.
 *
 *    c) Brightness variance — E[Y²] − (E[Y])² via two running sums.
 *                        High variance → patchy, non-uniform surface.
 *
 *    d) Colour cast    — max channel deviation from neutral grey.
 *                        High value → surface is yellowed / stained.
 *                        (Returns 0 for greyscale input.)
 *
 *  Step 4  Each metric is normalised to 0-100 and weighted into a penalty.
 *          score = 100 − Σ(weight_i × normalised_metric_i / 100).
 */

#include "cleanliness_detector.h"
#include <string.h>   /* memset */

/* ── Internal scratch buffer (static — no heap) ──────────────────────────── */
static uint8_t s_gray[CD_PROC_W * CD_PROC_H];

/* ── Small utilities ─────────────────────────────────────────────────────── */

/* Fast integer square root (Newton, 32-bit input → 16-bit output). */
static uint16_t isqrt32(uint32_t n)
{
    if (n == 0) return 0;
    uint32_t x = n;
    uint32_t y = (x + 1) >> 1;
    while (y < x) { x = y; y = (x + n / x) >> 1; }
    return (uint16_t)(x > 65535u ? 65535u : x);
}

static inline uint8_t clamp100(int32_t v)
{
    if (v <   0) return   0;
    if (v > 100) return 100;
    return (uint8_t)v;
}

/* ── Step 1+2 : down-sample + extract Y (and optional colour sums) ─────────
 *
 * Always fills s_gray[].
 * For colour formats (RGB565, RGB888) also accumulates *sum_r/g/b.
 * For grey-only formats (GRAY8, YUV422) *sum_r/g/b are left untouched.
 */
static void downsample_and_extract(
        const uint8_t *src,
        uint16_t       src_w,
        uint16_t       src_h,
        cd_fmt_t       fmt,
        uint32_t      *sum_r,
        uint32_t      *sum_g,
        uint32_t      *sum_b)
{
    uint32_t step_x = ((uint32_t)src_w << 16) / CD_PROC_W;
    uint32_t step_y = ((uint32_t)src_h << 16) / CD_PROC_H;

    uint8_t *dst = s_gray;
    uint32_t fy  = 0;

    for (int py = 0; py < CD_PROC_H; py++, fy += step_y) {
        uint16_t sy = (uint16_t)(fy >> 16);
        if (sy >= src_h) sy = src_h - 1;

        uint32_t fx = 0;
        for (int px = 0; px < CD_PROC_W; px++, fx += step_x) {
            uint16_t sx = (uint16_t)(fx >> 16);
            if (sx >= src_w) sx = src_w - 1;

            switch (fmt) {

            case CD_FMT_GRAY8: {
                *dst++ = src[(uint32_t)sy * src_w + sx];
                break;
            }
            case CD_FMT_YUV422: {
                /* YUYV layout: Y0 U0 Y1 V0 — Y at every even byte offset */
                uint32_t off = (uint32_t)sy * src_w * 2 + (uint32_t)sx * 2;
                *dst++ = src[off];
                break;
            }
            case CD_FMT_RGB565: {
                /* Little-endian: byte[0] = GGGBBBBB, byte[1] = RRRRRGGG */
                uint32_t off = ((uint32_t)sy * src_w + sx) * 2;
                uint8_t  lo  = src[off];
                uint8_t  hi  = src[off + 1];
                uint8_t  r   =  hi & 0xF8;
                uint8_t  g   = ((hi & 0x07) << 5) | ((lo & 0xE0) >> 3);
                uint8_t  b   = (lo & 0x1F) << 3;
                /* ITU-R BT.601 luma: Y = (77R + 150G + 29B) >> 8 */
                *dst++ = (uint8_t)(((uint16_t)r * 77u
                                  + (uint16_t)g * 150u
                                  + (uint16_t)b * 29u) >> 8);
                *sum_r += r;  *sum_g += g;  *sum_b += b;
                break;
            }
            case CD_FMT_RGB888:
            default: {
                uint32_t off = ((uint32_t)sy * src_w + sx) * 3;
                uint8_t  r   = src[off];
                uint8_t  g   = src[off + 1];
                uint8_t  b   = src[off + 2];
                *dst++ = (uint8_t)(((uint16_t)r * 77u
                                  + (uint16_t)g * 150u
                                  + (uint16_t)b * 29u) >> 8);
                *sum_r += r;  *sum_g += g;  *sum_b += b;
                break;
            }
            } /* switch */
        }
    }
}

/* ── Step 3a : Sobel edge density ────────────────────────────────────────── */
/*
 * 3×3 Sobel:
 *   Gx = [-1  0 +1]   Gy = [-1 -2 -1]
 *        [-2  0 +2]        [ 0  0  0]
 *        [-1  0 +1]        [+1 +2 +1]
 *
 * |G| ≈ |Gx| + |Gy|  (L1 norm — no multiply, no sqrt)
 * Returns the fraction of interior pixels above edge_thr, as 0-100.
 */
static uint8_t edge_density_pct(uint8_t edge_thr)
{
    const int     W     = CD_PROC_W;
    const int     H     = CD_PROC_H;
    uint32_t      count = 0;
    const uint32_t total = (uint32_t)(W - 2) * (H - 2);

    for (int y = 1; y < H - 1; y++) {
        const uint8_t *r0 = s_gray + (y - 1) * W;
        const uint8_t *r1 = s_gray +  y      * W;
        const uint8_t *r2 = s_gray + (y + 1) * W;

        for (int x = 1; x < W - 1; x++) {
            int gx = (int)r0[x+1] - (int)r0[x-1]
                   + ((int)r1[x+1] - (int)r1[x-1]) * 2
                   + (int)r2[x+1] - (int)r2[x-1];
            int gy = - (int)r0[x-1] - (int)r0[x]*2 - (int)r0[x+1]
                     + (int)r2[x-1] + (int)r2[x]*2 + (int)r2[x+1];

            int mag = (gx < 0 ? -gx : gx) + (gy < 0 ? -gy : gy);
            if (mag > 255) mag = 255;

            if ((uint8_t)mag >= edge_thr) count++;
        }
    }

    return (uint8_t)((count * 100u) / total);
}

/* ── Step 3b : dark-stain ratio ──────────────────────────────────────────── */
static uint8_t dark_stain_pct(uint8_t dark_thr)
{
    const uint32_t N = (uint32_t)CD_PROC_W * CD_PROC_H;
    uint32_t count = 0;
    for (uint32_t i = 0; i < N; i++) {
        if (s_gray[i] < dark_thr) count++;
    }
    return (uint8_t)((count * 100u) / N);
}

/* ── Step 3c : brightness stats ──────────────────────────────────────────── */
/*
 * Var(Y) = E[Y²] − (E[Y])²
 * For N=4800, max sum = 4800*255 = 1 224 000 < 2^21. Safe in uint32.
 * Max sum2 = 4800*255^2 = 312 120 000 < 2^29. Safe in uint32.
 */
static void brightness_stats(uint8_t *out_mean, uint8_t *out_stddev)
{
    const uint32_t N    = (uint32_t)CD_PROC_W * CD_PROC_H;
    uint32_t       sum  = 0;
    uint32_t       sum2 = 0;

    for (uint32_t i = 0; i < N; i++) {
        uint32_t v = s_gray[i];
        sum  += v;
        sum2 += v * v;
    }

    uint32_t mean = sum / N;
    uint32_t var  = (sum2 / N) - (mean * mean);

    *out_mean   = (uint8_t)(mean > 255u ? 255u : mean);
    *out_stddev = (uint8_t)(isqrt32(var) > 255u ? 255u : isqrt32(var));
}

/* ── Step 3d : colour cast ───────────────────────────────────────────────── */
static uint8_t color_cast_score(uint8_t mr, uint8_t mg, uint8_t mb)
{
    int dr = (int)mr - (int)mg; if (dr < 0) dr = -dr;
    int dg = (int)mg - (int)mb; if (dg < 0) dg = -dg;
    int db = (int)mb - (int)mr; if (db < 0) db = -db;
    int mx = dr > dg ? dr : dg;
       mx = mx > db ? mx : db;
    /* 0 cast = 0, 128-unit deviation (e.g. very yellow) = 100 */
    return clamp100((mx * 100) / 128);
}

/* ── Public API ───────────────────────────────────────────────────────────── */

void cd_default_config(cd_config_t *cfg)
{
    cfg->dark_pixel     = CD_THR_DARK_PIXEL;
    cfg->bright_pixel   = CD_THR_BRIGHT_PIXEL;
    cfg->edge           = CD_THR_EDGE;
    cfg->min_brightness = CD_THR_MIN_BRIGHTNESS;
    cfg->w_edge         = CD_W_EDGE_DENSITY;
    cfg->w_stain        = CD_W_DARK_STAIN;
    cfg->w_variance     = CD_W_VARIANCE;
    cfg->w_color        = CD_W_COLOR_CAST;
}

void cd_analyze(const uint8_t     *pixels,
                uint16_t           src_w,
                uint16_t           src_h,
                cd_fmt_t           fmt,
                const cd_config_t *cfg,
                cd_result_t       *result)
{
    cd_config_t def;
    if (!cfg) { cd_default_config(&def); cfg = &def; }

    memset(result, 0, sizeof(*result));

    /* ── Steps 1+2 ──────────────────────────────────────────────────────── */
    uint32_t sum_r = 0, sum_g = 0, sum_b = 0;
    downsample_and_extract(pixels, src_w, src_h, fmt,
                           &sum_r, &sum_g, &sum_b);

    const uint32_t N  = (uint32_t)CD_PROC_W * CD_PROC_H;
    int has_color = (fmt == CD_FMT_RGB565 || fmt == CD_FMT_RGB888);

    result->mean_r = has_color ? (uint8_t)(sum_r / N) : 0;
    result->mean_g = has_color ? (uint8_t)(sum_g / N) : 0;
    result->mean_b = has_color ? (uint8_t)(sum_b / N) : 0;

    /* ── Step 3 : metrics ───────────────────────────────────────────────── */
    uint8_t mean_y, stddev_y;
    brightness_stats(&mean_y, &stddev_y);
    result->mean_brightness = mean_y;

    if (mean_y < cfg->min_brightness) {
        result->low_light = 1;
        result->score     = 50;   /* indeterminate */
        return;
    }

    uint8_t m_edge  = edge_density_pct(cfg->edge);
    uint8_t m_stain = dark_stain_pct(cfg->dark_pixel);

    /* Normalise stddev → 0-100: stddev of ~50 (very patchy) maps to 100 */
    uint8_t m_var   = clamp100(((uint16_t)stddev_y * 100u) / 50u);

    uint8_t m_color = has_color
                      ? color_cast_score(result->mean_r,
                                         result->mean_g,
                                         result->mean_b)
                      : 0;

    result->edge_density = m_edge;
    result->dark_stain   = m_stain;
    result->variance     = m_var;
    result->color_cast   = m_color;

    /* ── Step 4 : penalty → score ───────────────────────────────────────── */
    int32_t penalty =
        ((int32_t)cfg->w_edge     * m_edge  +
         (int32_t)cfg->w_stain    * m_stain +
         (int32_t)cfg->w_variance * m_var   +
         (int32_t)cfg->w_color    * m_color ) / 100;

    result->score = (uint8_t)(penalty >= 100 ? 0u : (uint8_t)(100 - penalty));
}

const char *cd_label(uint8_t score)
{
    if (score >= 85) return "Clean";
    if (score >= 60) return "Slightly dirty";
    if (score >= 35) return "Dirty";
    return "Very dirty";
}
