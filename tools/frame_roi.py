"""Drag one box around the whole colored-pad region; this computes the N
evenly-spaced ROI knobs and patches roi_config.h in place. Verify
roi_framed_overlay.jpg afterwards.

Usage:
    python frame_roi.py                 # uses roi_shot.jpg, N=10, horizontal
    python frame_roi.py --img foo.jpg --n 10 --orient 0
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
HEADER = HERE.parent / "roi_config.h"


def compute(box: tuple[int, int, int, int], n: int, orient: int,
            axis_fill: float = 0.7, thick_fill: float = 0.8
            ) -> tuple[int, int, int, int, int]:
    x, y, w, h = box
    if orient == 0:
        pitch = w / n
        start = x + pitch / 2
        cross = y + h / 2
        half_w = max(2, int(pitch * 0.5 * axis_fill))
        half_h = max(2, int(h * 0.5 * thick_fill))
    else:
        pitch = h / n
        start = y + pitch / 2
        cross = x + w / 2
        half_w = max(2, int(w * 0.5 * thick_fill))
        half_h = max(2, int(pitch * 0.5 * axis_fill))
    return int(round(start)), int(round(pitch)), int(round(cross)), half_w, half_h


def draw_overlay(img: np.ndarray, start: int, pitch: int, cross: int,
                 half_w: int, half_h: int, n: int, orient: int) -> np.ndarray:
    vis = img.copy()
    for i in range(n):
        c = start + i * pitch
        if orient == 0:
            x0, y0, x1, y1 = c - half_w, cross - half_h, c + half_w, cross + half_h
        else:
            x0, y0, x1, y1 = cross - half_w, c - half_h, cross + half_w, c + half_h
        cv2.rectangle(vis, (x0, y0), (x1, y1), (0, 0, 255), 1)
        cv2.putText(vis, str(i), (x0, y0 - 3), cv2.FONT_HERSHEY_SIMPLEX,
                    0.35, (0, 0, 255), 1, cv2.LINE_AA)
    return vis


def patch_header(vals: dict[str, int]) -> None:
    text = HEADER.read_text(encoding="utf-8")
    for name, val in vals.items():
        text, n_sub = re.subn(rf"(#define\s+{name}\s+)(-?\d+)",
                              rf"\g<1>{val}", text, count=1)
        if n_sub == 0:
            print(f"warn: #define {name} not found, skipped")
    HEADER.write_text(text, encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--img", type=Path, default=HERE / "roi_shot.jpg")
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--orient", type=int, default=0, choices=(0, 1))
    args = ap.parse_args()

    img = cv2.imread(str(args.img))
    if img is None:
        sys.exit(f"cannot read {args.img}")

    win = "Drag box over the 10 colored pads, then ENTER (c=cancel)"
    box = cv2.selectROI(win, img, showCrosshair=True, fromCenter=False)
    cv2.destroyWindow(win)
    if box[2] == 0 or box[3] == 0:
        sys.exit("no box drawn, aborted")

    start, pitch, cross, half_w, half_h = compute(box, args.n, args.orient)
    print(f"box (x,y,w,h) = {box}")
    print(f"STRIP_ORIENTATION {args.orient}")
    print(f"STRIP_AXIS_START  {start}")
    print(f"PAD_PITCH         {pitch}")
    print(f"STRIP_CROSS       {cross}")
    print(f"PAD_HALF_W        {half_w}")
    print(f"PAD_HALF_H        {half_h}")

    vis = draw_overlay(img, start, pitch, cross, half_w, half_h, args.n, args.orient)
    out = HERE / "roi_framed_overlay.jpg"
    cv2.imwrite(str(out), vis)
    print(f"[overlay] {out}")

    patch_header({
        "STRIP_ORIENTATION": args.orient,
        "STRIP_AXIS_START": start,
        "PAD_PITCH": pitch,
        "STRIP_CROSS": cross,
        "PAD_HALF_W": half_w,
        "PAD_HALF_H": half_h,
    })
    print(f"[patched] {HEADER}")

    show = "ROI result (any key to close)"
    cv2.imshow(show, vis)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
