#!/usr/bin/env python3
"""
verify_c.py — validate the actual C detector (border_detector.c) on real photos.

Pipeline mirrors the ESP32: feed a 320x240 GRAY8 frame to ./analyze_image, which
internally down-samples to BD_PROC_W×BD_PROC_H (80x60) and runs bd_analyze().
We then draw the H/V lines the C code returned over the original photo.

Run from border_detector/prototype/ after building analyze_image:
    gcc -O2 -o ../analyze_image ../analyze_image.c ../border_detector.c
    ../../env/bin/python verify_c.py
"""
import os, glob, subprocess, sys
import numpy as np
from PIL import Image, ImageDraw

try:
    import pillow_heif
    pillow_heif.register_heif_opener()
except ImportError:
    pass

HERE = os.path.dirname(__file__)
BIN = os.environ.get("BIN", os.path.join(HERE, "..", "analyze_image"))
IMAGES = os.path.join(HERE, "..", "..", "images")
SRC_W, SRC_H = 320, 240          # what the camera would deliver
PROC_W = int(os.environ.get("PROC_W", "80"))   # must match BD_PROC_W
PROC_H = int(os.environ.get("PROC_H", "60"))   # must match BD_PROC_H
TAG = os.environ.get("TAG", "c")               # output filename prefix


def gather():
    exts = ("*.jpg", "*.jpeg", "*.png", "*.heic",
            "*.JPG", "*.JPEG", "*.PNG", "*.HEIC")
    files = []
    for e in exts:
        files += glob.glob(os.path.join(IMAGES, e))
    return [f for f in sorted(files)
            if all(s not in os.path.basename(f) for s in ("ChatGPT", "bath"))]


def run_c(gray320):
    raw = gray320.astype(np.uint8).tobytes()
    p = subprocess.run([BIN, str(SRC_W), str(SRC_H)],
                       input=raw, capture_output=True)
    if p.returncode != 0:
        print(p.stderr.decode()); sys.exit(1)
    out = p.stdout
    mask_len = PROC_W * PROC_H
    text = out[mask_len:].decode()
    h_lines, v_lines = [], []
    for line in text.splitlines():
        if line.startswith("H "):
            h_lines = [int(t) for t in line.split()[2:]]
        elif line.startswith("V "):
            v_lines = [int(t) for t in line.split()[2:]]
    return h_lines, v_lines


def main():
    if not os.path.exists(BIN):
        print(f"Build first: gcc -O2 -o {BIN} ../analyze_image.c ../border_detector.c")
        sys.exit(1)
    for path in gather():
        gray = np.asarray(
            Image.open(path).convert("L").resize((SRC_W, SRC_H), Image.BILINEAR))
        h_lines, v_lines = run_c(gray)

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
                d.ellipse([xx-5, yy-5, xx+5, yy+5],
                          fill=(255, 255, 0), outline=(0, 0, 0))
        stem = os.path.splitext(os.path.basename(path))[0]
        outp = f"{TAG}_out_{stem}.png"
        base.save(outp)
        print(f"{os.path.basename(path):22s}  H={h_lines}  V={v_lines}  -> {outp}")


if __name__ == "__main__":
    main()
