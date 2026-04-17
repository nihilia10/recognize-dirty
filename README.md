# Cleanliness Detector

Lightweight cleanliness detection for embedded systems.  
Integer-only arithmetic — no FPU, no heap allocation, no external libraries.

---

## Files

| File | Purpose |
|---|---|
| `cleanliness_detector.h` | Public API and tunable constants |
| `cleanliness_detector.c` | Algorithm implementation |
| `esp32_main.c` | **ESP32-CAM integration** — start here |
| `test_host.c` | Unit tests (PC only, no hardware needed) |
| `test_webcam.c` | PC live demo via V4L2 terminal output |
| `test_webcam_sdl.c` | PC live demo with SDL2 visual window |

---

## ESP32 integration

### Hardware

- **Board:** AI-Thinker ESP32-CAM (or any ESP32 + OV2640 module)
- **Camera:** OV2640, configured for RGB565 output at QVGA (320×240)
- The pin map at the top of `esp32_main.c` matches the AI-Thinker board.
  If you use a different board, update the `CAM_PIN_*` defines.

### Requirements

- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/get-started/) v5.0 or later
- `esp32-camera` component (already bundled with ESP-IDF v5+)

### Build and flash

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### CMakeLists.txt

Add both source files and declare the camera dependency:

```cmake
idf_component_register(
    SRCS "esp32_main.c" "cleanliness_detector.c"
    INCLUDE_DIRS "."
    REQUIRES esp32-camera driver
)
```

---

## How it works

Each captured frame goes through four metrics, each scored 0–100:

| Metric | What it detects |
|---|---|
| **Edge density** | Clutter, debris (Sobel 3×3) |
| **Dark stain ratio** | Spills, grime, dark blobs |
| **Brightness variance** | Uneven / patchy surface |
| **Color cast** | Yellowing or staining (RGB only) |

The final **score** is `100 − weighted_penalty`.  
`100` = spotless, `0` = very dirty.

| Score | Label |
|---|---|
| 85–100 | Clean |
| 60–84 | Slightly dirty |
| 35–59 | Dirty |
| 0–34 | Very dirty |

The frame is internally downscaled to 80×60 before analysis — fast enough to
run well under the 1 fps loop in `esp32_main.c`.

---

## Tuning thresholds

Default weights and thresholds are in `cleanliness_detector.h`:

```c
#define CD_THR_DARK_PIXEL     60   // pixels below this count as stains
#define CD_THR_EDGE           30   // Sobel gradient → edge
#define CD_W_EDGE_DENSITY     30   // penalty weight (must all sum to 100)
#define CD_W_DARK_STAIN       30
#define CD_W_VARIANCE         20
#define CD_W_COLOR_CAST       20
```

To override at runtime without recompiling, use `cd_config_t`:

```c
cd_config_t cfg;
cd_default_config(&cfg);   // start from defaults

cfg.w_edge    = 40;        // heavier edge penalty (e.g. dusty floor)
cfg.w_stain   = 20;
cfg.w_variance = 20;
cfg.w_color   = 20;

cd_analyze(frame_buf, width, height, CD_FMT_RGB565, &cfg, &result);
```

Pass `NULL` instead of `&cfg` to use the compile-time defaults.

---

## Serial output (example)

```
I (1234) CLEAN: Score:  87/100  [Clean]  edges=5 stain=2 var=18 color=8  brightness=210  low_light=0
I (2234) CLEAN: Score:  23/100  [Very dirty]  edges=74 stain=41 var=88 color=12  brightness=140  low_light=0
```

A `low_light=1` flag means the scene was too dark to produce a reliable score.
The score is set to 50 (indeterminate) in that case — do not trigger alerts on it.

---

## Running the PC tests (no hardware needed)

```bash
gcc -O2 -Wall -Wextra -o test_host test_host.c cleanliness_detector.c && ./test_host
```

Expected output: `6 / 6 tests passed.`
