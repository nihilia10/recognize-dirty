/**
 * cleanliness_detector.h
 *
 * Lightweight cleanliness detection for embedded systems (ESP32 / bare-metal C).
 * All arithmetic is integer-only — no FPU required.
 *
 * Typical pipeline
 * ────────────────
 *  1. Grab a frame from the camera (RGB565 or Y-only).
 *  2. Call cd_analyze().
 *  3. Read cd_result_t::score (0 = filthy, 100 = spotless).
 *
 * Memory budget
 * ─────────────
 *  One internal grayscale scratch buffer: CD_PROC_W * CD_PROC_H bytes.
 *  At 80×60 that is 4 800 B — well inside the ESP32's 520 KB SRAM.
 *
 * Tuning
 * ──────
 *  Adjust the CD_THR_* constants below, or call cd_set_thresholds() at
 *  runtime after calibrating on representative clean/dirty frames.
 */

#ifndef CLEANLINESS_DETECTOR_H
#define CLEANLINESS_DETECTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Processing resolution ────────────────────────────────────────────────── */
/* Downscale the incoming frame to this size before analysis.
 * Lower  → faster, less RAM, less accurate.
 * Higher → slower, more RAM, more accurate.
 * 80×60 is a good default for ESP32.                                         */
#ifndef CD_PROC_W
#define CD_PROC_W  80
#endif
#ifndef CD_PROC_H
#define CD_PROC_H  60
#endif

/* ── Default thresholds (tune per environment) ────────────────────────────── */
#define CD_THR_DARK_PIXEL     60   /* 0-255: pixels below this are "dark stains"  */
#define CD_THR_BRIGHT_PIXEL  200   /* 0-255: pixels above this are "saturated"    */
#define CD_THR_EDGE           30   /* 0-255: gradient magnitude → edge            */
#define CD_THR_MIN_BRIGHTNESS 40   /* scene too dark → unreliable, flag it        */

/* ── Penalty weights (must sum ≤ 100) ────────────────────────────────────── */
#define CD_W_EDGE_DENSITY    30   /* clutter / debris                            */
#define CD_W_DARK_STAIN      30   /* dark spots / spills                         */
#define CD_W_VARIANCE        20   /* non-uniform brightness (mixed dirt)         */
#define CD_W_COLOR_CAST      20   /* colour shift from reference neutral         */

/* ── Input pixel formats ─────────────────────────────────────────────────── */
typedef enum {
    CD_FMT_GRAY8   = 0,  /* 1 byte  per pixel, grayscale / Y-channel           */
    CD_FMT_RGB565  = 1,  /* 2 bytes per pixel, little-endian RGB565 (OV2640)   */
    CD_FMT_YUV422  = 2,  /* 2 bytes per pixel, YUYV order — only Y is used     */
    CD_FMT_RGB888  = 3,  /* 3 bytes per pixel, RGB888                          */
} cd_fmt_t;

/* ── Result structure ─────────────────────────────────────────────────────── */
typedef struct {
    uint8_t  score;          /* 0 (very dirty) … 100 (very clean)              */

    /* Sub-scores (0-100 each, 100 = worst for that metric) */
    uint8_t  edge_density;   /* high → clutter / debris present                */
    uint8_t  dark_stain;     /* high → dark blobs / spills                     */
    uint8_t  variance;       /* high → uneven brightness                       */
    uint8_t  color_cast;     /* high → colour shifted from neutral             */

    /* Raw stats (useful for calibration / debugging) */
    uint8_t  mean_brightness;
    uint8_t  mean_r;         /* only valid for RGB565 / RGB888 input            */
    uint8_t  mean_g;
    uint8_t  mean_b;

    uint8_t  low_light;      /* 1 if scene is too dark to be reliable          */
} cd_result_t;

/* ── Optional runtime threshold override ─────────────────────────────────── */
typedef struct {
    uint8_t  dark_pixel;     /* see CD_THR_DARK_PIXEL                          */
    uint8_t  bright_pixel;   /* see CD_THR_BRIGHT_PIXEL                        */
    uint8_t  edge;           /* see CD_THR_EDGE                                */
    uint8_t  min_brightness; /* see CD_THR_MIN_BRIGHTNESS                      */
    uint8_t  w_edge;         /* penalty weight, see CD_W_EDGE_DENSITY          */
    uint8_t  w_stain;        /* penalty weight, see CD_W_DARK_STAIN            */
    uint8_t  w_variance;     /* penalty weight, see CD_W_VARIANCE              */
    uint8_t  w_color;        /* penalty weight, see CD_W_COLOR_CAST            */
} cd_config_t;

/* ── Public API ───────────────────────────────────────────────────────────── */

/**
 * cd_default_config()
 *   Fill *cfg with the compile-time defaults. Call this before overriding
 *   individual fields.
 */
void cd_default_config(cd_config_t *cfg);

/**
 * cd_analyze()
 *   Analyse one frame and fill *result.
 *
 *   @param pixels  Pointer to raw frame buffer (must remain valid during call).
 *   @param src_w   Width  of the frame in pixels.
 *   @param src_h   Height of the frame in pixels.
 *   @param fmt     Pixel format of the buffer.
 *   @param cfg     Thresholds/weights — pass NULL to use compile-time defaults.
 *   @param result  Output struct to fill.
 *
 *   The function down-samples internally to CD_PROC_W × CD_PROC_H using
 *   nearest-neighbour (fast, zero extra heap).
 */
void cd_analyze(const uint8_t *pixels,
                uint16_t       src_w,
                uint16_t       src_h,
                cd_fmt_t       fmt,
                const cd_config_t *cfg,   /* nullable */
                cd_result_t   *result);

/**
 * cd_label()
 *   Human-readable label for a score.
 *   Returns a string literal — do not free.
 */
const char *cd_label(uint8_t score);

#ifdef __cplusplus
}
#endif
#endif /* CLEANLINESS_DETECTOR_H */
