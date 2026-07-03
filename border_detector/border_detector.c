/**
 * border_detector.c
 *
 * Integer-only grout-line detection — no libm, no FPU, no heap allocation.
 * See border_detector.h for the algorithm overview.
 *
 * Internal pipeline
 * ─────────────────
 *  Step 1  Down-sample the source frame to BD_PROC_W × BD_PROC_H (nearest-
 *          neighbour), extracting only the Y (luminance) channel.
 *  Step 2  Build the row profile (for horizontal grout lines) and the column
 *          profile (for vertical grout lines) from a 1-D LINE detector
 *          L = |2*I - I[-d] - I[+d]|, averaged along the projection axis.
 *  Step 3  Smooth each profile, then subtract a wide moving average (top-hat)
 *          to remove reflection/shading ramps.
 *  Step 4  Detect peaks (absolute floor + relative floor + non-max suppression)
 *          → grout-line indices per axis.
 *  Step 5  Every (h_line, v_line) crossing is an intersection ("comisura").
 */

#include "border_detector.h"
#include <string.h>

#define BD_PROC_MAX  ((BD_PROC_W) > (BD_PROC_H) ? (BD_PROC_W) : (BD_PROC_H))

/* ── Internal scratch buffers (zero heap, zero stack pressure) ──────────────── */
static uint8_t s_gray[BD_PROC_W * BD_PROC_H];
/* s_mask is non-static so debug tools can read it: a visualization of the
 * detected grid (detected rows/cols painted white). Not used by the algorithm. */
uint8_t s_mask[BD_PROC_W * BD_PROC_H];

/* 1-D working profiles, reused for both axes */
static int32_t s_prof[BD_PROC_MAX];
static int32_t s_tmp[BD_PROC_MAX];

/* ────────────────────────────────────────────────────────────────────────────
 * Step 1 — Down-sample to grayscale (nearest-neighbour)
 * ──────────────────────────────────────────────────────────────────────────── */
static void downsample_gray(const uint8_t *src,
                             uint16_t       src_w,
                             uint16_t       src_h,
                             bd_fmt_t       fmt)
{
    uint32_t step_x = ((uint32_t)src_w << 16) / BD_PROC_W;
    uint32_t step_y = ((uint32_t)src_h << 16) / BD_PROC_H;
    uint8_t *dst = s_gray;
    uint32_t fy  = 0;

    for (int py = 0; py < BD_PROC_H; py++, fy += step_y) {
        uint16_t sy = (uint16_t)(fy >> 16);
        if (sy >= src_h) sy = src_h - 1;

        uint32_t fx = 0;
        for (int px = 0; px < BD_PROC_W; px++, fx += step_x) {
            uint16_t sx = (uint16_t)(fx >> 16);
            if (sx >= src_w) sx = src_w - 1;

            switch (fmt) {
            case BD_FMT_GRAY8:
                *dst++ = src[(uint32_t)sy * src_w + sx];
                break;

            case BD_FMT_YUV422:
                /* YUYV: Y at every even byte */
                *dst++ = src[(uint32_t)sy * src_w * 2 + (uint32_t)sx * 2];
                break;

            case BD_FMT_RGB565: {
                uint32_t off = ((uint32_t)sy * src_w + sx) * 2;
                uint8_t  lo  = src[off], hi = src[off + 1];
                uint8_t  r   =  hi & 0xF8;
                uint8_t  g   = ((hi & 0x07) << 5) | ((lo & 0xE0) >> 3);
                uint8_t  b   =  (lo & 0x1F) << 3;
                /* ITU-R BT.601 luma */
                *dst++ = (uint8_t)(((uint16_t)r * 77u
                                  + (uint16_t)g * 150u
                                  + (uint16_t)b * 29u) >> 8);
                break;
            }
            case BD_FMT_RGB888:
            default: {
                uint32_t off = ((uint32_t)sy * src_w + sx) * 3;
                uint8_t  r   = src[off];
                uint8_t  g   = src[off + 1];
                uint8_t  b   = src[off + 2];
                *dst++ = (uint8_t)(((uint16_t)r * 77u
                                  + (uint16_t)g * 150u
                                  + (uint16_t)b * 29u) >> 8);
                break;
            }
            }
        }
    }
}

/* ────────────────────────────────────────────────────────────────────────────
 * Step 2 — Line-detector projection profiles
 *
 * row profile: for each row y, average over x of |2*I[y,x]-I[y-d,x]-I[y+d,x]|
 *              → responds to horizontal grout lines (ridges/valleys in y).
 * col profile: transposed → responds to vertical grout lines.
 * Rows/cols within d of the border stay 0 (detector undefined there).
 * ──────────────────────────────────────────────────────────────────────────── */
static void row_profile(int d, int32_t *out)
{
    const int W = BD_PROC_W, H = BD_PROC_H;
    for (int y = 0; y < H; y++) out[y] = 0;

    for (int y = d; y < H - d; y++) {
        const uint8_t *rm = s_gray + (y - d) * W;
        const uint8_t *r0 = s_gray +  y      * W;
        const uint8_t *rp = s_gray + (y + d) * W;
        uint32_t acc = 0;
        for (int x = 0; x < W; x++) {
            int v = 2 * (int)r0[x] - (int)rm[x] - (int)rp[x];
            acc += (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
        }
        out[y] = (int32_t)(acc / (uint32_t)W);
    }
}

static void col_profile(int d, int32_t *out)
{
    const int W = BD_PROC_W, H = BD_PROC_H;
    for (int x = 0; x < W; x++) out[x] = 0;

    for (int x = d; x < W - d; x++) {
        uint32_t acc = 0;
        for (int y = 0; y < H; y++) {
            const uint8_t *r = s_gray + y * W;
            int v = 2 * (int)r[x] - (int)r[x - d] - (int)r[x + d];
            acc += (v < 0) ? (uint32_t)(-v) : (uint32_t)v;
        }
        out[x] = (int32_t)(acc / (uint32_t)H);
    }
}

/* ────────────────────────────────────────────────────────────────────────────
 * Step 3 — Box smoothing and top-hat background subtraction (both in-place)
 * ──────────────────────────────────────────────────────────────────────────── */
static void box_smooth(const int32_t *src, int32_t *dst, int n, int r)
{
    if (r <= 0) { memcpy(dst, src, (size_t)n * sizeof(int32_t)); return; }
    for (int i = 0; i < n; i++) {
        int a = i - r; if (a < 0) a = 0;
        int b = i + r; if (b > n - 1) b = n - 1;
        int32_t sum = 0;
        for (int j = a; j <= b; j++) sum += src[j];
        dst[i] = sum / (b - a + 1);
    }
}

/* prof := max(0, smooth(prof, smooth_r) - smooth(smooth(prof,smooth_r), wide_r)) */
static void tophat(int32_t *prof, int n, int smooth_r, int wide_r)
{
    box_smooth(prof, s_tmp, n, smooth_r);      /* s_tmp = smoothed signal      */
    memcpy(prof, s_tmp, (size_t)n * sizeof(int32_t));
    box_smooth(prof, s_tmp, n, wide_r);        /* s_tmp = wide background       */
    for (int i = 0; i < n; i++) {
        int32_t d = prof[i] - s_tmp[i];
        prof[i] = (d > 0) ? d : 0;
    }
}

/* ────────────────────────────────────────────────────────────────────────────
 * Step 4 — Peak detection with non-max suppression
 *
 * A peak is a local maximum above thr = max(min_abs, rel_pct% of the strongest
 * peak). Candidates are kept strongest-first, each suppressing neighbours
 * within min_gap. Output indices are sorted ascending.
 * ──────────────────────────────────────────────────────────────────────────── */
static uint8_t find_peaks(const int32_t *p, int n,
                          int min_gap, int min_abs, int rel_pct,
                          uint8_t *out, uint8_t max_out)
{
    /* strongest peak */
    int32_t pmax = 0;
    for (int i = 0; i < n; i++) if (p[i] > pmax) pmax = p[i];
    if (pmax < min_abs) return 0;               /* featureless axis */

    int32_t rel = (rel_pct * pmax) / 100;
    int32_t thr = (rel > min_abs) ? rel : min_abs;

    /* collect local-maximum candidates */
    uint8_t cand[BD_PROC_MAX];
    int nc = 0;
    for (int i = 1; i < n - 1; i++) {
        if (p[i] >= thr && p[i] >= p[i - 1] && p[i] >= p[i + 1])
            cand[nc++] = (uint8_t)i;
    }

    /* selection sort candidates by response, descending */
    for (int a = 0; a < nc; a++) {
        int best = a;
        for (int b = a + 1; b < nc; b++)
            if (p[cand[b]] > p[cand[best]]) best = b;
        uint8_t t = cand[a]; cand[a] = cand[best]; cand[best] = t;
    }

    /* greedy non-max suppression by min_gap */
    uint8_t kept[BD_MAX_LINES];
    uint8_t nk = 0;
    for (int a = 0; a < nc && nk < max_out; a++) {
        int ci = cand[a], ok = 1;
        for (int b = 0; b < nk; b++) {
            int diff = ci - kept[b]; if (diff < 0) diff = -diff;
            if (diff < min_gap) { ok = 0; break; }
        }
        if (ok) kept[nk++] = (uint8_t)ci;
    }

    /* sort kept ascending (insertion sort — tiny array) */
    for (int a = 1; a < nk; a++) {
        uint8_t v = kept[a]; int b = a - 1;
        while (b >= 0 && kept[b] > v) { kept[b + 1] = kept[b]; b--; }
        kept[b + 1] = v;
    }
    memcpy(out, kept, nk);
    return nk;
}

/* Paint detected lines into s_mask for visual debugging */
static void paint_mask(const bd_result_t *r)
{
    const int W = BD_PROC_W, H = BD_PROC_H;
    memset(s_mask, 0, (size_t)W * H);
    for (uint8_t i = 0; i < r->n_h_lines; i++) {
        int y = r->h_lines[i];
        for (int x = 0; x < W; x++) s_mask[y * W + x] = 255;
    }
    for (uint8_t i = 0; i < r->n_v_lines; i++) {
        int x = r->v_lines[i];
        for (int y = 0; y < H; y++) s_mask[y * W + x] = 255;
    }
}

/* ────────────────────────────────────────────────────────────────────────────
 * Auto-calibration — suggest an absolute peak floor (min_abs)
 *
 * Runs the line-detector top-hat on one frame and returns a noise-aware floor:
 * roughly twice the mean detail level of both axes, clamped to at least
 * BD_MIN_ABS. On a clean tile the mean detail is tiny (floor≈BD_MIN_ABS); on a
 * noisy/reflective tile it rises, pushing the floor up to reject false peaks.
 * ──────────────────────────────────────────────────────────────────────────── */
uint8_t bd_calibrate(const uint8_t *pixels,
                     uint16_t       src_w,
                     uint16_t       src_h,
                     bd_fmt_t       fmt)
{
    bd_config_t cfg;
    bd_default_config(&cfg);
    downsample_gray(pixels, src_w, src_h, fmt);

    int wide_h = BD_PROC_H / cfg.bg_div; if (wide_h < 1) wide_h = 1;
    int wide_w = BD_PROC_W / cfg.bg_div; if (wide_w < 1) wide_w = 1;

    uint32_t sum = 0;
    int      cnt = 0;

    row_profile(cfg.line_d, s_prof);
    tophat(s_prof, BD_PROC_H, cfg.smooth_r, wide_h);
    for (int i = 0; i < BD_PROC_H; i++) { sum += (uint32_t)s_prof[i]; cnt++; }

    col_profile(cfg.line_d, s_prof);
    tophat(s_prof, BD_PROC_W, cfg.smooth_r, wide_w);
    for (int i = 0; i < BD_PROC_W; i++) { sum += (uint32_t)s_prof[i]; cnt++; }

    uint32_t mean = cnt ? (sum / (uint32_t)cnt) : 0;
    uint32_t floor = mean * 2;
    if (floor < BD_MIN_ABS) floor = BD_MIN_ABS;
    if (floor > 255)        floor = 255;
    return (uint8_t)floor;
}

/* ────────────────────────────────────────────────────────────────────────────
 * Public API
 * ──────────────────────────────────────────────────────────────────────────── */

void bd_default_config(bd_config_t *cfg)
{
    cfg->line_d   = BD_LINE_D;
    cfg->smooth_r = BD_SMOOTH_R;
    cfg->bg_div   = BD_BG_DIV;
    cfg->min_abs  = BD_MIN_ABS;
    cfg->rel_pct  = BD_REL_PCT;
    cfg->gap_div  = BD_GAP_DIV;
}

void bd_analyze(const uint8_t     *pixels,
                uint16_t           src_w,
                uint16_t           src_h,
                bd_fmt_t           fmt,
                const bd_config_t *cfg,
                bd_result_t       *result)
{
    bd_config_t def;
    if (!cfg) { bd_default_config(&def); cfg = &def; }

    memset(result, 0, sizeof(*result));

    int d = cfg->line_d ? cfg->line_d : 1;
    int wide_h = BD_PROC_H / (cfg->bg_div ? cfg->bg_div : 1); if (wide_h < 1) wide_h = 1;
    int wide_w = BD_PROC_W / (cfg->bg_div ? cfg->bg_div : 1); if (wide_w < 1) wide_w = 1;
    int gap_h  = BD_PROC_H / (cfg->gap_div ? cfg->gap_div : 1); if (gap_h < 1) gap_h = 1;
    int gap_w  = BD_PROC_W / (cfg->gap_div ? cfg->gap_div : 1); if (gap_w < 1) gap_w = 1;

    /* Step 1 */
    downsample_gray(pixels, src_w, src_h, fmt);

    /* Steps 2-4 — horizontal grout lines (row profile) */
    row_profile(d, s_prof);
    tophat(s_prof, BD_PROC_H, cfg->smooth_r, wide_h);
    result->n_h_lines = find_peaks(s_prof, BD_PROC_H, gap_h,
                                   cfg->min_abs, cfg->rel_pct,
                                   result->h_lines, BD_MAX_LINES);

    /* Steps 2-4 — vertical grout lines (column profile) */
    col_profile(d, s_prof);
    tophat(s_prof, BD_PROC_W, cfg->smooth_r, wide_w);
    result->n_v_lines = find_peaks(s_prof, BD_PROC_W, gap_w,
                                   cfg->min_abs, cfg->rel_pct,
                                   result->v_lines, BD_MAX_LINES);

    /* Step 5 — build intersection list */
    for (uint8_t hy = 0; hy < result->n_h_lines; hy++) {
        for (uint8_t vx = 0; vx < result->n_v_lines; vx++) {
            if (result->n_points >= BD_MAX_POINTS) goto done;
            result->points[result->n_points].x = result->v_lines[vx];
            result->points[result->n_points].y = result->h_lines[hy];
            result->n_points++;
        }
    }
done:
    paint_mask(result);
}
