/**
 * esp32_border_main.c
 *
 * ESP32-CAM example: detect grout-line intersections in a tiled wall
 * and output the list of target coordinates for the cleaning robot.
 *
 * Board:  AI-Thinker ESP32-CAM  (OV2640, RGB565 output, QVGA 320×240)
 * Build:  idf.py build flash monitor
 *
 * CMakeLists.txt (ESP-IDF):
 *   idf_component_register(
 *     SRCS "esp32_border_main.c" "border_detector.c"
 *     INCLUDE_DIRS "."
 *     REQUIRES esp32-camera driver)
 */

#include <stdio.h>
#include <string.h>

#ifdef ESP_PLATFORM
#  include "freertos/FreeRTOS.h"
#  include "freertos/task.h"
#  include "esp_log.h"
#  include "esp_camera.h"
#else
/* Host-side stubs for compilation/testing on a PC */
#  include <stdint.h>
#  include <stdlib.h>
#  define ESP_LOGI(tag, fmt, ...) printf("[%s] " fmt "\n", tag, ##__VA_ARGS__)
#  define ESP_LOGE(tag, fmt, ...) fprintf(stderr, "[%s] ERROR " fmt "\n", tag, ##__VA_ARGS__)
#  define vTaskDelay(x)           (void)(x)
#  define pdMS_TO_TICKS(x)        (x)
typedef struct { uint8_t *buf; size_t len; int width; int height; } camera_fb_t;
static inline camera_fb_t *esp_camera_fb_get(void)  { return NULL; }
static inline void esp_camera_fb_return(camera_fb_t *fb) { (void)fb; }
#endif

#include "border_detector.h"

static const char *TAG = "BORDER";

/* ── AI-Thinker ESP32-CAM pin map ────────────────────────────────────────── */
#define CAM_PIN_PWDN    32
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK     0
#define CAM_PIN_SIOD    26
#define CAM_PIN_SIOC    27
#define CAM_PIN_D7      35
#define CAM_PIN_D6      34
#define CAM_PIN_D5      39
#define CAM_PIN_D4      38
#define CAM_PIN_D3      37
#define CAM_PIN_D2      36
#define CAM_PIN_D1      21
#define CAM_PIN_D0      19
#define CAM_PIN_VSYNC   25
#define CAM_PIN_HREF    23
#define CAM_PIN_PCLK    22

#ifdef ESP_PLATFORM
static esp_err_t camera_init(void)
{
    camera_config_t config = {
        .pin_pwdn      = CAM_PIN_PWDN,
        .pin_reset     = CAM_PIN_RESET,
        .pin_xclk      = CAM_PIN_XCLK,
        .pin_sccb_sda  = CAM_PIN_SIOD,
        .pin_sccb_scl  = CAM_PIN_SIOC,
        .pin_d7        = CAM_PIN_D7,
        .pin_d6        = CAM_PIN_D6,
        .pin_d5        = CAM_PIN_D5,
        .pin_d4        = CAM_PIN_D4,
        .pin_d3        = CAM_PIN_D3,
        .pin_d2        = CAM_PIN_D2,
        .pin_d1        = CAM_PIN_D1,
        .pin_d0        = CAM_PIN_D0,
        .pin_vsync     = CAM_PIN_VSYNC,
        .pin_href      = CAM_PIN_HREF,
        .pin_pclk      = CAM_PIN_PCLK,

        .xclk_freq_hz  = 20000000,
        .ledc_timer    = LEDC_TIMER_0,
        .ledc_channel  = LEDC_CHANNEL_0,

        .pixel_format  = PIXFORMAT_RGB565,
        .frame_size    = FRAMESIZE_QVGA,  /* 320×240 */

        .jpeg_quality  = 12,
        .fb_count      = 1,
        .grab_mode     = CAMERA_GRAB_LATEST,
    };
    return esp_camera_init(&config);
}
#endif

void app_main(void)
{
#ifdef ESP_PLATFORM
    ESP_LOGI(TAG, "Initialising camera …");
    if (camera_init() != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed");
        return;
    }
    ESP_LOGI(TAG, "Camera ready. Processing at %d x %d", BD_PROC_W, BD_PROC_H);
#endif

    /* ── Pipeline configuration ──────────────────────────────────────────── */
    bd_config_t cfg;
    bd_default_config(&cfg);

    /* The line-detector pipeline is polarity-invariant (works for dark grout
     * AND light/white grout) and rejects tile texture and reflections, so no
     * per-surface threshold is needed. Defaults work across the test set.
     *
     * Optional: auto-tune the peak floor once when facing a new wall —
     *   camera_fb_t *fb = esp_camera_fb_get();
     *   cfg.min_abs = bd_calibrate(fb->buf, fb->width, fb->height, BD_FMT_RGB565);
     *   esp_camera_fb_return(fb);
     *
     * Manual tuning knobs (see border_detector.h):
     *   cfg.min_abs += 2;   // raise → fewer/weaker lines (more selective)
     *   cfg.rel_pct  = 40;  // raise → suppress minor peaks near strong ones */

    bd_result_t result;

    for (;;) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "Frame capture failed");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        bd_analyze(fb->buf,
                   (uint16_t)fb->width,
                   (uint16_t)fb->height,
                   BD_FMT_RGB565,
                   &cfg,
                   &result);

        esp_camera_fb_return(fb);

        ESP_LOGI(TAG,
                 "h_lines=%u  v_lines=%u  intersections=%u",
                 result.n_h_lines,
                 result.n_v_lines,
                 result.n_points);

        for (uint8_t i = 0; i < result.n_points; i++) {
            /* Convert from processing-space to source-image coordinates */
            uint16_t src_x = (uint16_t)result.points[i].x * fb->width  / BD_PROC_W;
            uint16_t src_y = (uint16_t)result.points[i].y * fb->height / BD_PROC_H;
            ESP_LOGI(TAG, "  target[%u] proc=(%u,%u)  src=(%u,%u)",
                     i,
                     result.points[i].x, result.points[i].y,
                     src_x, src_y);
            /* TODO: send (src_x, src_y) to the robot motion controller */
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
