"""
Extract per-pad reference Lab colors from the ASK Uritest 10A package chart
PDF (十項試紙1150520.pdf) and emit color_ref.h.

Pipeline:
  1. Render the chart region of the PDF at high DPI.
  2. Detect colored cells as connected components of "non-white" pixels.
  3. Group cells into 10 rows by Y. Sort each row left-to-right.
  4. For each row (pad), assign cells to the labels in PAD_LEVEL_LABELS in
     order. If row has fewer detected cells than labels, the missing labels
     come from the Neg column on the far-left (which is detected separately).
  5. Sample each cell center, average a small patch, convert sRGB->Lab.
  6. Emit color_ref.h plus chart_overlay.png for visual verification.

Limitations:
  - PDF print colors != real strip colors under your camera/lighting. Treat
    this as the FIRST PASS reference. Once the dark box is built, redo with
    tools/calibrate.py on an in-situ photo for accuracy.
  - BLD has two morphologically distinct "trace" cells (non-hem speckled,
    hem solid). The speckled one's average RGB will be biased by the dots;
    that's still better than nothing.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2  # type: ignore[import-untyped]
import numpy as np

try:
    import pymupdf  # type: ignore[import-untyped]
except ImportError:
    sys.exit("pymupdf not installed. Run: pip install pymupdf")


PAD_LEVEL_LABELS: dict[str, list[str]] = {
    "LEU": ["Neg", "±", "+", "++", "+++"],
    "NIT": ["Neg", "Pos"],
    "URO": ["0.1", "1", "2", "4", "8"],
    "PRO": ["Neg", "±", "+30", "++100", "+++300", "++++1000"],
    "pH":  ["5.0", "6.0", "6.5", "7.0", "7.5", "8.0", "8.5"],
    "BLD": ["Neg", "±non-hem", "±hem", "+", "++", "+++"],
    "SG":  ["1.000", "1.005", "1.010", "1.015", "1.020", "1.025", "1.030"],
    "KET": ["Neg", "±5", "+15", "++40", "+++80", "++++160"],
    "BIL": ["Neg", "+", "++", "+++"],
    "GLU": ["Neg", "±0.1", "+0.25", "++0.5", "+++1", "++++2"],
}
PAD_ORDER: list[str] = list(PAD_LEVEL_LABELS)

# Every row in the ASK Uritest 10A chart has a narrow leftmost cell that maps
# to the FIRST label in PAD_LEVEL_LABELS — "陰性" (Neg) for most pads, or the
# first real level for pH (5.0) / SG (1.000) / URO (0.1). That narrow cell
# carries Chinese "陰性" text overlay that wrecks morphology-based contour
# detection, so we sample it from a fixed X column instead of trying to
# detect its outline. NARROW_COL_X is the cell center in render-pixel coords
# (render is ~1830px wide at scale 6.0). Wide cells start around x≈240.
NARROW_COL_X = 50


def _ascii_label(s: str) -> str:
    """Map non-ASCII glyphs to ASCII so cv2.putText's Hershey font can render
    them on the overlay. Stored color_ref.h labels are unaffected."""
    return (s.replace("±", "+/-")
             .replace("≥", ">=")
             .replace("≤", "<=")
             .encode("ascii", "replace")
             .decode("ascii"))


def render_chart(pdf_path: Path, out_path: Path, scale: float = 6.0) -> np.ndarray:
    """Render the right-side chart region of page 1 to BGR ndarray."""
    doc = pymupdf.open(pdf_path)
    page = doc[0]
    # Empirical bounds for this label layout (PDF points). Tightened to chart
    # only (drops the empty band below the table that confused row banding).
    clip = pymupdf.Rect(390, 195, 695, 415)
    pix = page.get_pixmap(matrix=pymupdf.Matrix(scale, scale), clip=clip)
    pix.save(out_path)
    arr = np.frombuffer(pix.samples, dtype=np.uint8).reshape(pix.height, pix.width, pix.n)
    if pix.n == 4:
        arr = cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
    else:
        arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    return arr


def detect_cells(img: np.ndarray) -> list[tuple[int, int, int, int]]:
    """Return list of cell bounding boxes (x, y, w, h).

    Threshold is loose enough to catch the cream/pale "Neg" cells. To stop
    that loose threshold from also grabbing the text labels, we drop tiny
    components in the contour filter rather than via aggressive morphology
    (which would merge adjacent cells)."""
    # Pixels far from white. Use max-channel distance instead of L2: that
    # treats a faintly cream pixel (242,238,210) the same as a clearly
    # colored pixel, so Neg cells survive while pure white background is
    # still rejected.
    chan_min = img.min(axis=2)
    mask = (chan_min < 235).astype(np.uint8) * 255

    # Tiny close to bridge in-cell text "+/-" gaps, then small open to
    # knock out lonely text strokes outside cells.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  np.ones((5, 5), np.uint8))

    # RETR_LIST instead of RETR_EXTERNAL: the chart's outer black border
    # wraps everything into one giant external contour when the clip rect
    # includes the bottom edge, hiding the cells as children. RETR_LIST
    # flattens everything so cell contours show up regardless.
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)

    boxes: list[tuple[int, int, int, int]] = []
    H, W = img.shape[:2]
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        # Cell-shaped: at least ~60px on each side (wide cells are ~140px,
        # narrow Neg col ~80px at scale 6). Reject super tall/wide bands
        # (chart border lines).
        if w < 55 or h < 55:
            continue
        if w > 0.4 * W or h > 0.2 * H:
            continue
        ar = w / max(h, 1)
        if ar < 0.5 or ar > 3.0:
            continue
        # Reject mostly-white regions (text-only boxes whose contour got
        # closed by the morph close).
        roi = img[y:y + h, x:x + w]
        if roi.min(axis=2).mean() > 225:
            continue
        boxes.append((x, y, w, h))
    return boxes


def group_rows(boxes: list[tuple[int, int, int, int]],
               n_rows: int = 10) -> list[list[tuple[int, int, int, int]]]:
    """Cluster boxes into n_rows by Y center using 1-D k-means.

    Even-band assignment fails on this chart because some rows have extra
    header text ('mg/dl', '正常') that shifts cell Y. k-means latches onto
    the actual cell clusters even when they're irregularly spaced."""
    if not boxes:
        return [[] for _ in range(n_rows)]

    ys = np.array([y + h / 2 for (_, y, _, h) in boxes], dtype=np.float32)

    # 1-D k-means via cv2.kmeans, multiple random inits + best-of-N.
    samples = ys.reshape(-1, 1)
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.5)
    _, labels, centers = cv2.kmeans(samples, n_rows, None, criteria, 10,
                                    cv2.KMEANS_PP_CENTERS)

    # Re-order clusters by Y center so cluster 0 = topmost row.
    order = np.argsort(centers.flatten())
    remap = {old: new for new, old in enumerate(order)}

    rows: list[list[tuple[int, int, int, int]]] = [[] for _ in range(n_rows)]
    for box, lab in zip(boxes, labels.flatten()):
        rows[remap[int(lab)]].append(box)
    for r in rows:
        r.sort(key=lambda b: b[0])  # left to right
    return rows


def sample_patch(img: np.ndarray, box: tuple[int, int, int, int],
                 frac: float = 0.5) -> tuple[int, int, int]:
    """Average BGR over the central patch of the box, return as (R, G, B)."""
    x, y, w, h = box
    cx, cy = x + w // 2, y + h // 2
    px = max(4, int(w * frac / 2))
    py = max(4, int(h * frac / 2))
    patch = img[cy - py:cy + py, cx - px:cx + px]
    mean_bgr = patch.reshape(-1, 3).mean(axis=0)
    return (int(round(mean_bgr[2])), int(round(mean_bgr[1])), int(round(mean_bgr[0])))


def rgb_to_lab(r: int, g: int, b: int) -> tuple[float, float, float]:
    arr = np.array([[[b, g, r]]], dtype=np.uint8)  # cv expects BGR
    lab = cv2.cvtColor(arr, cv2.COLOR_BGR2LAB)[0, 0]
    L = float(lab[0]) * (100.0 / 255.0)
    a = float(lab[1]) - 128.0
    b_ = float(lab[2]) - 128.0
    return (L, a, b_)


def emit_header(out_path: Path,
                levels_by_pad: dict[str, list[tuple[str, float, float, float]]]) -> None:
    lines: list[str] = []
    lines.append("#pragma once")
    lines.append("#include <stdint.h>")
    lines.append("")
    lines.append("// Auto-generated by tools/extract_chart_colors.py from the ASK")
    lines.append("// Uritest 10A package PDF. First-pass reference colors; redo")
    lines.append("// with tools/calibrate.py on an in-situ photo once the dark")
    lines.append("// box is built for in-the-field accuracy.")
    lines.append("")
    lines.append("struct LevelRef { const char *label; float L; float a; float b; };")
    lines.append("struct PadRef   { const char *name;  int n_levels; const LevelRef *levels; };")
    lines.append("")
    lines.append(f"#define N_PADS_REF {len(levels_by_pad)}")
    lines.append("")
    for pad, levels in levels_by_pad.items():
        var = f"{pad.upper().replace('PH','PH')}_LV".replace(" ", "_")
        lines.append(f"static const LevelRef {var}[] = {{")
        for label, L, a, b in levels:
            safe = label.replace('"', '\\"')
            lines.append(f'    {{ "{safe}", {L:.1f}f, {a:.1f}f, {b:.1f}f }},')
        lines.append("};")
    lines.append("")
    lines.append("#define _N(arr) (int)(sizeof(arr) / sizeof((arr)[0]))")
    lines.append("static const PadRef PAD_REFS[N_PADS_REF] = {")
    for pad in levels_by_pad:
        var = f"{pad.upper().replace('PH','PH')}_LV".replace(" ", "_")
        lines.append(f'    {{ "{pad}", _N({var}), {var} }},')
    lines.append("};")
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"wrote {out_path}")


def main() -> None:
    here = Path(__file__).resolve().parent
    repo = here.parent

    ap = argparse.ArgumentParser()
    ap.add_argument("--pdf", type=Path, default=repo / "十項試紙1150520.pdf")
    ap.add_argument("--render", type=Path, default=here / "chart_render.png")
    ap.add_argument("--overlay", type=Path, default=here / "chart_overlay.png")
    ap.add_argument("--out", type=Path, default=repo / "color_ref.h")
    ap.add_argument("--scale", type=float, default=6.0)
    args = ap.parse_args()

    if not args.pdf.exists():
        sys.exit(f"PDF not found: {args.pdf}")

    print(f"[render] {args.pdf} -> {args.render}")
    img = render_chart(args.pdf, args.render, scale=args.scale)
    H, W = img.shape[:2]
    print(f"[render] {W}x{H}")

    boxes = detect_cells(img)
    print(f"[detect] {len(boxes)} cells")
    rows = group_rows(boxes, n_rows=10)
    for i, r in enumerate(rows):
        print(f"  row {i} ({PAD_ORDER[i]:3s}): {len(r)} cells")

    # Robust row Y centers: median of detected cells' Y per row. Falls back
    # to linear interpolation from neighbors if a row is empty.
    row_ys: list[float | None] = []
    for r in rows:
        if r:
            row_ys.append(float(np.median([y + h / 2 for (_, y, _, h) in r])))
        else:
            row_ys.append(None)
    for i in range(10):
        if row_ys[i] is None:
            prev_i = next((j for j in range(i - 1, -1, -1) if row_ys[j] is not None), None)
            next_i = next((j for j in range(i + 1, 10) if row_ys[j] is not None), None)
            if prev_i is not None and next_i is not None:
                row_ys[i] = row_ys[prev_i] + (row_ys[next_i] - row_ys[prev_i]) * (i - prev_i) / (next_i - prev_i)
            elif prev_i is not None:
                row_ys[i] = row_ys[prev_i] + 123 * (i - prev_i)
            elif next_i is not None:
                row_ys[i] = row_ys[next_i] - 123 * (next_i - i)
            else:
                row_ys[i] = 60 + i * 123
            print(f"  row {i} ({PAD_ORDER[i]:3s}): no cells, interpolated Y={row_ys[i]:.0f}")

    levels_by_pad: dict[str, list[tuple[str, float, float, float]]] = {}
    overlay = img.copy()
    # Synthesized narrow-Neg sample box geometry. Matches the narrow column
    # cell shape (~80 wide x ~120 tall) so the overlay rectangle lands inside
    # the cell instead of over the chart border.
    narrow_half = 30

    for row_idx, pad in enumerate(PAD_ORDER):
        labels = PAD_LEVEL_LABELS[pad]
        wide_cells = rows[row_idx]
        row_y = int(row_ys[row_idx])
        rows_out: list[tuple[str, float, float, float]] = []

        # Cell 0: synthesized narrow-column sample at fixed X, detected Y.
        synth_box = (NARROW_COL_X - narrow_half, row_y - narrow_half,
                     2 * narrow_half, 2 * narrow_half)
        sx, sy, sw, sh = synth_box
        r0, g0, b0 = sample_patch(img, synth_box, frac=0.8)
        L0, a0, b0_ = rgb_to_lab(r0, g0, b0)
        rows_out.append((labels[0], L0, a0, b0_))
        print(f"  {pad:4s} {labels[0]:14s} RGB=({r0:3d},{g0:3d},{b0:3d}) Lab=({L0:.1f},{a0:.1f},{b0_:.1f}) [narrow]")
        cv2.rectangle(overlay, (sx, sy), (sx + sw, sy + sh), (255, 0, 0), 3)
        cv2.putText(overlay, _ascii_label(f"{pad}:{labels[0]}"), (sx, sy - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1, cv2.LINE_AA)

        # Cells 1..end: detected wide cells, left to right.
        wide_labels = labels[1:]
        wide_needed = len(wide_labels)
        # NIT chart has 2 wide cells (trace + strong pink) for the single
        # "Pos" label — pick the more saturated (last) one as the Pos ref.
        if pad == "NIT" and len(wide_cells) > wide_needed:
            chosen = wide_cells[-wide_needed:]
        else:
            chosen = wide_cells[:wide_needed]

        if len(chosen) != wide_needed:
            print(f"warn: {pad} row found {len(wide_cells)} wide cells, "
                  f"expected {wide_needed}; emitting {len(chosen)}")

        for label, cell in zip(wide_labels, chosen):
            r, g, b = sample_patch(img, cell)
            L, a, b_ = rgb_to_lab(r, g, b)
            rows_out.append((label, L, a, b_))
            print(f"  {pad:4s} {label:14s} RGB=({r:3d},{g:3d},{b:3d}) Lab=({L:.1f},{a:.1f},{b_:.1f})")
            x, y, w, h = cell
            cv2.rectangle(overlay, (x, y), (x + w, y + h), (0, 0, 255), 3)
            cv2.putText(overlay, _ascii_label(f"{pad}:{label}"), (x, y - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
        levels_by_pad[pad] = rows_out

    cv2.imwrite(str(args.overlay), overlay)
    print(f"[overlay] {args.overlay}")
    emit_header(args.out, levels_by_pad)


if __name__ == "__main__":
    main()
