"""
visualize.py

Runs the real border_detector C pipeline on an input image and produces
PNG overlays so you can inspect what each step detects.

Usage:
    python3 visualize.py <image_path>

Example:
    python3 visualize.py ../images/dirty_wall.jpg

Output files (written next to this script):
    vis_original.png          — grayscale version of the input
    vis_mask_thr.png          — threshold mask overlaid on original (cyan)
    vis_mask_edge.png         — Sobel mask overlaid on original (yellow)
    vis_mask_both.png         — combined mask overlaid (green) + red dots at intersections
"""

import subprocess
import sys
import os
import struct
from PIL import Image, ImageDraw

# ── Config ────────────────────────────────────────────────────────────────── #
BD_PROC_W = 80
BD_PROC_H = 60
BINARY    = os.path.join(os.path.dirname(__file__), "analyze_image")

# Overlay colours (RGBA)
COL_THR   = (0,   210, 255, 160)   # cyan
COL_EDGE  = (255, 220,   0, 160)   # yellow
COL_BOTH  = (0,   255,  80, 160)   # green
COL_DOT   = (255,  30,  30, 220)   # red dots for intersections
DOT_R     = 6                       # dot radius in source-image pixels

# ── Helpers ───────────────────────────────────────────────────────────────── #

def build_binary():
    src_dir = os.path.dirname(__file__)
    ret = subprocess.run(
        ["gcc", "-O2", "-Wall",
         "-o", BINARY,
         os.path.join(src_dir, "analyze_image.c"),
         os.path.join(src_dir, "border_detector.c")],
        capture_output=True, text=True
    )
    if ret.returncode != 0:
        print("Build error:\n", ret.stderr)
        sys.exit(1)


def run_pipeline(gray_bytes: bytes, src_w: int, src_h: int,
                 enable_thr: int, enable_edges: int):
    """
    Returns (mask_2d, points)
      mask_2d : list of BD_PROC_H lists, each BD_PROC_W ints (0 or 1)
      points  : list of (x, y) tuples in processing-space
    """
    result = subprocess.run(
        [BINARY, str(src_w), str(src_h), str(enable_thr), str(enable_edges)],
        input=gray_bytes, capture_output=True
    )
    print(" ", result.stderr.decode().strip())

    raw = result.stdout
    mask_bytes = raw[:BD_PROC_W * BD_PROC_H]
    text_part  = raw[BD_PROC_W * BD_PROC_H:].decode()

    mask_2d = [
        list(mask_bytes[y * BD_PROC_W:(y + 1) * BD_PROC_W])
        for y in range(BD_PROC_H)
    ]

    points = []
    for line in text_part.splitlines():
        if line == "END":
            break
        x, y = map(int, line.split())
        points.append((x, y))

    return mask_2d, points


def mask_to_overlay(mask_2d, src_w, src_h, colour):
    """
    Upscale the BD_PROC_W×BD_PROC_H binary mask to src_w×src_h
    and return an RGBA Image with the given colour where mask=1.
    """
    overlay = Image.new("RGBA", (src_w, src_h), (0, 0, 0, 0))
    px = overlay.load()
    scale_x = src_w / BD_PROC_W
    scale_y = src_h / BD_PROC_H
    for my in range(BD_PROC_H):
        for mx in range(BD_PROC_W):
            if mask_2d[my][mx]:
                x0 = int(mx * scale_x)
                y0 = int(my * scale_y)
                x1 = int((mx + 1) * scale_x)
                y1 = int((my + 1) * scale_y)
                for iy in range(y0, min(y1, src_h)):
                    for ix in range(x0, min(x1, src_w)):
                        px[ix, iy] = colour
    return overlay


def composite(base_rgb, overlay_rgba):
    return Image.alpha_composite(base_rgb.convert("RGBA"), overlay_rgba).convert("RGB")


def draw_dots(img_rgb, points, src_w, src_h):
    out = img_rgb.copy()
    draw = ImageDraw.Draw(out)
    scale_x = src_w / BD_PROC_W
    scale_y = src_h / BD_PROC_H
    for (px, py) in points:
        cx = int(px * scale_x + scale_x / 2)
        cy = int(py * scale_y + scale_y / 2)
        draw.ellipse([cx - DOT_R, cy - DOT_R, cx + DOT_R, cy + DOT_R],
                     fill=COL_DOT[:3], outline=(255, 255, 255))
    return out


# ── Main ──────────────────────────────────────────────────────────────────── #

def main():
    if len(sys.argv) < 2:
        print("usage: python3 visualize.py <image_path>")
        sys.exit(1)

    img_path = sys.argv[1]
    out_dir  = os.path.dirname(__file__)

    print(f"Loading {img_path} …")
    img_orig = Image.open(img_path).convert("RGB")
    src_w, src_h = img_orig.size
    print(f"  size: {src_w}×{src_h}")

    img_gray = img_orig.convert("L")
    gray_bytes = img_gray.tobytes()

    print("\nBuilding analyze_image …")
    build_binary()

    print("\nRunning pipeline …")

    print("  [threshold only]")
    mask_thr,  _      = run_pipeline(gray_bytes, src_w, src_h, 1, 0)

    print("  [edges only]")
    mask_edge, _      = run_pipeline(gray_bytes, src_w, src_h, 0, 1)

    print("  [both steps]")
    mask_both, points = run_pipeline(gray_bytes, src_w, src_h, 1, 1)

    print(f"\n  intersections detected: {len(points)}")

    print("\nGenerating PNGs …")

    img_gray.convert("RGB").save(os.path.join(out_dir, "vis_original.png"))
    print("  vis_original.png")

    composite(img_orig, mask_to_overlay(mask_thr,  src_w, src_h, COL_THR)) \
        .save(os.path.join(out_dir, "vis_mask_thr.png"))
    print("  vis_mask_thr.png  (cyan  = threshold hits)")

    composite(img_orig, mask_to_overlay(mask_edge, src_w, src_h, COL_EDGE)) \
        .save(os.path.join(out_dir, "vis_mask_edge.png"))
    print("  vis_mask_edge.png (yellow = Sobel edges)")

    result_img = composite(img_orig, mask_to_overlay(mask_both, src_w, src_h, COL_BOTH))
    result_img = draw_dots(result_img, points, src_w, src_h)
    result_img.save(os.path.join(out_dir, "vis_mask_both.png"))
    print("  vis_mask_both.png (green = combined mask, red dots = intersections)")

    print("\nDone.")


if __name__ == "__main__":
    main()
