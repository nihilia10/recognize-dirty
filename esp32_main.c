/**
 * esp32_main.c
 *
 * Example ESP32-CAM (OV2640) application using cleanliness_detector.
 *
 * Board:   AI-Thinker ESP32-CAM  (or any ESP32 + OV2640 module)
 * Camera:  OV2640 set to RGB565 output, QVGA (320×240) or lower
 * Flash:   LED on GPIO 4 (active HIGH on AI-Thinker)
 *
 * Build with ESP-IDF (≥ v5.0) or Arduino ESP32 core:
 *   idf.py build flash monitor
 *
 * Include in your CMakeLists.txt (ESP-IDF):
 *   idf_component_register(SRCS "esp32_main.c" "cleanliness_detector.c"
 *                          INCLUDE_DIRS "."
 *                          REQUIRES esp32-camera driver)
 */

#include <stdio.h>
#include <string.h>

/* ── ESP-IDF / ESP32-CAM headers ─────────────────────────────────────────── */
#ifdef ESP_PLATFORM
#  include "freertos/FreeRTOS.h"
#  include "freertos/task.h"
#  include "esp_log.h"
#  include "esp_camera.h"
#  include "driver/gpio.h"
#else
/* Host-side stub so the file compiles on a PC for unit tests */
#  include <stdint.h>
#  include <stdlib.h>
#  define ESP_LOGI(tag, fmt, ...) printf("[%s] " fmt "\n", tag, ##__VA_ARGS__)
#  define ESP_LOGE(tag, fmt, ...) fprintf(stderr, "[%s] ERROR " fmt "\n", tag, ##__VA_ARGS__)
#  define vTaskDelay(x)           (void)(x)
#  define pdMS_TO_TICKS(x)        (x)
#  define portTASK_FUNCTION(f,n,s,p) void f(void *pvParam)
typedef struct { uint8_t *buf; size_t len; int width; int height; } camera_fb_t;
static inline camera_fb_t *esp_camera_fb_get(void) { return NULL; }
static inline void esp_camera_fb_return(camera_fb_t *fb) { (void)fb; }
#endif

#include "cleanliness_detector.h"

static const char *TAG = "CLEAN";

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
#define FLASH_GPIO       4

/* ── Camera initialisation ───────────────────────────────────────────────── */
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

        .xclk_freq_hz  = 20000000,        /* 20 MHz XCLK */
        .ledc_timer    = LEDC_TIMER_0,
        .ledc_channel  = LEDC_CHANNEL_0,

        /* RGB565 avoids JPEG decode overhead and gives us colour info */
        .pixel_format  = PIXFORMAT_RGB565,
        .frame_size    = FRAMESIZE_QVGA,  /* 320×240 — ~150 KB, fits in PSRAM */

        .jpeg_quality  = 12,              /* unused for RGB565 */
        .fb_count      = 1,               /* 1 frame buffer */
        .grab_mode     = CAMERA_GRAB_LATEST,
    };

    return esp_camera_init(&config);
}
#endif /* ESP_PLATFORM */

/* ── Main task ───────────────────────────────────────────────────────────── */
void app_main(void)
{
#ifdef ESP_PLATFORM
    /* Flash LED: turn off initially */
    gpio_set_direction(FLASH_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(FLASH_GPIO, 0);

    ESP_LOGI(TAG, "Initialising camera …");
    if (camera_init() != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed");
        return;
    }
    ESP_LOGI(TAG, "Camera ready.  Processing at %d×%d", CD_PROC_W, CD_PROC_H);
#endif

    /* Optional: customise thresholds for your environment */
    cd_config_t cfg;
    cd_default_config(&cfg);
    /* Example: penalise edges more (dusty warehouse floor) */
    /* cfg.w_edge  = 40;
       cfg.w_stain = 20;
       cfg.w_variance = 20;
       cfg.w_color    = 20; */

    cd_result_t result;

    for (;;) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "Frame capture failed");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        cd_analyze(fb->buf,
                   (uint16_t)fb->width,
                   (uint16_t)fb->height,
                   CD_FMT_RGB565,
                   &cfg,
                   &result);

        esp_camera_fb_return(fb);

        ESP_LOGI(TAG,
                 "Score: %3u/100  [%s]  "
                 "edges=%u stain=%u var=%u color=%u  "
                 "brightness=%u  low_light=%u",
                 result.score, cd_label(result.score),
                 result.edge_density, result.dark_stain,
                 result.variance,     result.color_cast,
                 result.mean_brightness, result.low_light);

        /* Example: trigger an alarm if surface is dirty */
        if (result.score < 35 && !result.low_light) {
            ESP_LOGI(TAG, "*** ALERT: surface is DIRTY (score=%u) ***",
                     result.score);
            /* TODO: set GPIO, send MQTT message, blink LED, etc. */
        }

        /* Analyse ~1 frame per second (adjust to your needs) */
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
