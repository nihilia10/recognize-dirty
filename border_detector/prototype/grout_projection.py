#!/usr/bin/env python3
"""
grout_projection.py — Prototype of a lightweight grout-line (junta) detector.

Core idea
---------
A grout line is a straight, continuous, axis-aligned line crossing the whole
image. Tile *texture* (diamonds, marble veins) is NOT coherent along a full
row/column. So:

  1. Downsample to a small grayscale image (like the ESP32 would).
  2. Compute the ABSOLUTE gradient. Absolute -> polarity invariant, so it
     detects grout whether it is darker (wall 1) OR lighter (wall 2) than tile.
  3. Project vertical gradient onto rows   -> peaks = horizontal grout lines.
     Project horizontal gradient onto cols -> peaks = vertical  grout lines.
  4. Find peaks (smoothing + non-max suppression + relative threshold).
  5. Intersections of H and V lines = target points ("comisuras").

Everything here maps to integer, single-pass C. No heavy models.
"""

import sys
import numpy as np
from PIL import Image, ImageDraw

try:
    import pillow_heif
    pillow_heif.register_heif_opener()   # lets PIL open .heic/.HEIC
except ImportError:
    pass

PROC_W, PROC_H = 160, 120   # processing resolution (prototype; ESP32 uses 80x60)


def load_gray(path, w, h):
    img = Image.open(path).convert("L").resize((w, h), Image.BILINEAR)
    return np.asarray(img, dtype=np.float32)


LINE_D = 3   # half-spacing of the line detector (px at PROC resolution)


def line_response_profiles(gray, d=LINE_D):
    """Return (row_profile, col_profile) using a 1-D LINE detector instead of
    an edge/gradient detector.

    Line response at a pixel (vertical direction):
        Lh = 2*I[y,x] - I[y-d,x] - I[y+d,x]
    This is a 2nd-derivative / difference-of-boxes filter. It fires strongly on
    a ridge/valley (a grout line, darker OR lighter than BOTH sides) and is
    ~0 on a step edge (a reflection/shadow boundary). |Lh| -> polarity free.

    row_profile[y] = mean_x |Lh|   -> horizontal grout lines
    col_profile[x] = mean_y |Lv|   -> vertical   grout lines
    """
    H, W = gray.shape
    row_profile = np.zeros(H, np.float32)
    col_profile = np.zeros(W, np.float32)

    Lh = np.abs(2 * gray[d:-d, :] - gray[:-2 * d, :] - gray[2 * d:, :])
    row_profile[d:-d] = Lh.mean(axis=1)

    Lv = np.abs(2 * gray[:, d:-d] - gray[:, :-2 * d] - gray[:, 2 * d:])
    col_profile[d:-d] = Lv.mean(axis=0)
    return row_profile, col_profile


def smooth(profile, k=2):
    """Simple box smoothing (radius k) — cheap moving average."""
    n = len(profile)
    out = np.zeros_like(profile)
    for i in range(n):
        a, b = max(0, i - k), min(n, i + k + 1)
        out[i] = profile[a:b].mean()
    return out


def background_subtract(profile, wide_r):
    """Top-hat: remove the wide/low-frequency component (reflections, soft
    shading gradients) and keep the narrow peaks (grout lines).

    detail[i] = max(0, profile[i] - moving_average(profile, wide_r)[i])
    """
    bg = smooth(profile, wide_r)
    detail = profile - bg
    detail[detail < 0] = 0
    return detail


def find_peaks(detail, min_gap, min_abs):
    """Detect grout-line peaks on a background-subtracted profile.

    A peak must be:
      - a local maximum,
      - above an ABSOLUTE floor min_abs (so featureless axes yield nothing),
      - above a RELATIVE floor (fraction of the strongest peak),
    then non-max suppressed by min_gap (strongest first).
    """
    p = detail
    pmax = p.max()
    if pmax < min_abs:            # axis has no real lines at all
        return []
    thr = max(min_abs, 0.30 * pmax)
    cands = [i for i in range(1, len(p) - 1)
             if p[i] >= thr and p[i] >= p[i - 1] and p[i] >= p[i + 1]]
    cands.sort(key=lambda i: -p[i])
    kept = []
    for i in cands:
        if all(abs(i - j) >= min_gap for j in kept):
            kept.append(i)
    kept.sort()
    return kept


# Absolute floor for a peak in the background-subtracted gradient profile.
# Units: mean |grad| per pixel (0-255 scale). ~3 is a faint but real grout edge.
MIN_ABS_GRAD = 3.0


def detect(path):
    gray = load_gray(path, PROC_W, PROC_H)
    rp, cp = line_response_profiles(gray)
    rp, cp = smooth(rp), smooth(cp)
    # Wide window ~ 1/6 of the axis: much wider than a grout line, so it models
    # the reflection/shading background without eating the thin grout peaks.
    rp_d = background_subtract(rp, PROC_H // 6)
    cp_d = background_subtract(cp, PROC_W // 6)
    h_lines = find_peaks(rp_d, min_gap=PROC_H // 12, min_abs=MIN_ABS_GRAD)
    v_lines = find_peaks(cp_d, min_gap=PROC_W // 12, min_abs=MIN_ABS_GRAD)
    return gray, rp_d, cp_d, h_lines, v_lines


def visualize(path, out_path):
    gray, rp, cp, h_lines, v_lines = detect(path)
    # upscale visualization
    VW, VH = 640, 480
    base = Image.open(path).convert("RGB").resize((VW, VH), Image.BILINEAR)
    d = ImageDraw.Draw(base)
    for y in h_lines:
        yy = int(y * VH / PROC_H)
        d.line([(0, yy), (VW, yy)], fill=(255, 0, 0), width=2)
    for x in v_lines:
        xx = int(x * VW / PROC_W)
        d.line([(xx, 0), (xx, VH)], fill=(0, 200, 255), width=2)
    for y in h_lines:
        for x in v_lines:
            xx, yy = int(x * VW / PROC_W), int(y * VH / PROC_H)
            d.ellipse([xx - 5, yy - 5, xx + 5, yy + 5],
                      fill=(255, 255, 0), outline=(0, 0, 0))
    base.save(out_path)
    print(f"{path}")
    print(f"  H grout lines (rows): {h_lines}")
    print(f"  V grout lines (cols): {v_lines}")
    print(f"  intersections: {len(h_lines) * len(v_lines)}")
    print(f"  -> {out_path}\n")


def gather_images(args):
    """If args given, use them. Otherwise process every image in ../../images."""
    import glob, os
    if args:
        return args
    exts = ("*.jpg", "*.jpeg", "*.png", "*.heic",
            "*.JPG", "*.JPEG", "*.PNG", "*.HEIC")
    base = os.path.join(os.path.dirname(__file__), "..", "..", "images")
    files = []
    for e in exts:
        files += glob.glob(os.path.join(base, e))
    # skip ChatGPT's reference segmentation overlay
    files = [f for f in sorted(files) if "ChatGPT" not in os.path.basename(f) and "bath" not in os.path.basename(f)]
    return files


if __name__ == "__main__":
    imgs = gather_images(sys.argv[1:])
    if not imgs:
        print("No images found. Drop photos into images/ or pass paths as args.")
        sys.exit(1)
    import os
    for p in imgs:
        stem = os.path.splitext(os.path.basename(p))[0]
        visualize(p, f"proto_out_{stem}.png")
