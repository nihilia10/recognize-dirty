# Streaming Roadmap — grout detector on ESP32-CAM

Plan to evolve the grout-line detector from single-frame analysis to real-time
streaming. Written 2026-07-02 to be picked up in a later session.

## Where we are now (baseline — DONE)

- `border_detector.c/.h`: integer-only line-detector + projection algorithm.
  Polarity-invariant, rejects texture and reflections. Processing at 160×120.
- Already loops per-frame in `esp32_border_main.c` (`for(;;)`: capture → analyze
  → report). The per-frame compute is **sub-millisecond** on the ESP32; the real
  cap is the camera (~15–25 FPS at QVGA), not our code.
- So "streaming" is NOT an algorithm rewrite — it's adding the pieces below.

## Two design tensions to keep in mind

1. **"Stable video" (EMA) vs "detect while moving"** pull opposite ways:
   averaging across frames stabilizes a still scene but smears if the robot
   moves. Solve them TOGETHER with an *adaptive* temporal filter (smooth hard
   when still, react fast when motion is detected) + line tracking.
2. **"Minimum RAM" vs the hardware**: AI-Thinker ESP32-CAM has **4 MB PSRAM**;
   the full frame (~150 KB) fits easily. The row-incremental refactor is real
   work and only pays off if genuinely RAM-constrained → lowest value, do last.

## Roadmap

### Phase 1 — Temporal filtering + line tracking  (covers "stable" + "moving")
The foundation. Goes in the core, is portable, and is **testable on the PC**.
- **Adaptive EMA of the 1-D profiles** before peak detection:
  `prof_smooth[i] = α·prof_now[i] + (1-α)·prof_smooth[i]`, with α small (~0.2)
  when the scene is stable and α large (~0.7) when the profile changes a lot
  (motion). Cost: two extra 1-D arrays (H and W), a few multiplies.
- **Line tracking**: match detected peaks to the previous frame's lines by
  proximity, give each a stable ID, smooth its position over time. Cost: a small
  list of "tracks".
- Output: grout lines with stable identity across frames (no flicker).

### Phase 2 — Annotated MJPEG server  (covers "view remotely")
Separate networking module — does NOT touch the algorithm. HTTP server on the
ESP32 that draws the detected lines over the frame and streams video over WiFi.
Also the best tool to **debug Phase 1 tracking** visually. Requires WiFi.

### Phase 3 — Row-incremental projection  (covers "minimum RAM")  *(optional)*
Only if measurement shows RAM pressure. Accumulate the column/row profiles as
camera rows arrive (line/DMA callbacks), keeping only a sliding buffer of
`2·d+1` rows instead of the whole frame. Lower RAM and latency. Skip if PSRAM.

**Recommended order: 1 → 2 → (3 only if needed).**

## Open questions to answer before starting Phase 1

1. **Hardware**: confirm ESP32-CAM AI-Thinker with **PSRAM + WiFi**? (Decides
   whether Phase 3 is moot and Phase 2 is viable.)
2. **Validation data**: Phase 1 needs a *frame sequence*, not single photos.
   Either (a) record a short 5–10 s video panning slowly over a tiled wall, or
   (b) fall back to synthetic motion by shifting/rotating one existing photo to
   generate frames (less realistic, still validates the logic).

## How to test the current C detector (context for next session)

```bash
cd border_detector
gcc -O2 -Wall -Wextra -o test_border test_border.c border_detector.c && ./test_border
gcc -O2 -o analyze_image analyze_image.c border_detector.c
cd prototype && PROC_W=160 PROC_H=120 ../../env/bin/python verify_c.py   # -> c_out_*.png
```
- Python venv at `env/` (has numpy + pillow-heif); it's only an I/O bridge —
  all detection is in the C binary. See `analyze_image.c` vs `border_detector.c`:
  the former is a PC test harness with `main()`, the latter is the algorithm lib
  that ships to the ESP32 (mirrored by `esp32_border_main.c`).
