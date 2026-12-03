"""
Build color_ref.h from photo(s) of the manufacturer's colour chart, using the
SAME rgb_to_lab + WHITE_TARGET as strip_read.py and the firmware (single source
of truth), so the reference table lives in the exact space the reader measures in.

White balance is ON by default: every shot needs a white card in frame, which
normalises that shot to (T,T,T). This removes colour cast AND fixes exposure, so
swatch L is comparable across shots and matches the strip_read.py reader. Pass
--no-white only if you really want raw, uncorrected sampling.

Multi-shot: a chart too big for one frame can be split across photos; each photo
declares which pads it covers, and they're merged into one color_ref.h.

Chart geometry (ASK Uritest 10A): each row is a narrow first cell (Neg / 5.0 /
1.000 / 0.1) at --neg-x, then a left-aligned block of wide cells from --wide-x0
at pitch --wide-pitch. ALWAYS open the written overlay and check the boxes sit on
the swatches; if they're off, re-run with adjusted --neg-x / --wide-x0 /
--wide-pitch (all fractions of the warped width).

Usage:
    # one photo, all pads
    python calibrate.py chart.jpg

    # two photos split 5+5 (dark box, white card in each frame)
    python calibrate.py \
        --shot top.jpg    --pads LEU,NIT,URO,PRO,pH \
        --shot bottom.jpg --pads BLD,SG,KET,BIL,GLU

    python calibrate.py --selftest          # non-interactive numeric check

Per shot you are asked to:
    1. (unless --no-white) box the WHITE CARD, then ENTER
    2. click the 4 corners of THIS shot's swatch grid: TL, TR, BR, BL
       (tight: TL = top-left of the narrow first column, BR = bottom-right of
       the last wide swatch), then press any key.

Requires: pip install opencv-python numpy
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

from strip_read import rgb_to_lab, WHITE_TARGET  # single source of truth

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
CANONICAL_OUT = REPO / "color_ref.h"

# Labels match ASK Uritest 10A (東耀十項尿液試紙). Re-edit if you switch brands.
PAD_LEVEL_LABELS: dict[str, list[str]] = {
    "LEU": ["Neg", "±", "+", "++", "+++"],
    "NIT": ["Neg", "Pos1", "Pos2"],  # chart: 2 positive swatches under "-陽性-"; both = positive
    "URO": ["0.1", "1", "2", "4", "8"],
    "PRO": ["Neg", "±", "+30", "++100", "+++300", "++++1000"],
    "pH":  ["5.0", "6.0", "6.5", "7.0", "7.5", "8.0", "8.5"],
    "BLD": ["Neg", "±non-hem", "±hem", "+", "++", "+++"],
    "SG":  ["1.000", "1.005", "1.010", "1.015", "1.020", "1.025", "1.030"],
    "KET": ["Neg", "±5", "+15", "++40", "+++80", "++++160"],
    "BIL": ["Neg", "+", "++", "+++"],
    "GLU": ["Neg", "±0.1", "+0.25", "++0.5", "+++1", "++++2"],
}
PAD_ORDER: list[str] = list(PAD_LEVEL_LABELS.keys())
MAX_COLS = max(len(v) for v in PAD_LEVEL_LABELS.values())

# Default two-pitch layout, as fractions of the warped chart width. Derived from
# the printed ASK 10A swatch block (narrow Neg col + wide block); verify per shot
# via the overlay and override with --neg-x / --wide-x0 / --wide-pitch.
DEF_NEG_X = 0.04
DEF_WIDE_X0 = 0.23
DEF_WIDE_PITCH = 0.14


def _ascii(s: str) -> str:
    return "".join(c if 32 <= ord(c) < 127 else "?" for c in s)


def cell_center_x(col: int, w: int, neg_x: float, wide_x0: float,
                  wide_pitch: float) -> float:
    """col 0 is the narrow first cell; cols 1.. are the left-aligned wide block."""
    if col == 0:
        return neg_x * w
    return (wide_x0 + (col - 1) * wide_pitch) * w


def pick_corners(img: np.ndarray, title: str) -> np.ndarray:
    import cv2
    pts: list[tuple[int, int]] = []

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((x, y))

    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(title, on_click)
    while True:
        vis = img.copy()
        for i, (x, y) in enumerate(pts):
            cv2.circle(vis, (x, y), 6, (0, 255, 0), 2)
            cv2.putText(vis, str(i + 1), (x + 8, y - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow(title, vis)
        k = cv2.waitKey(20) & 0xFF
        if len(pts) == 4 and k != 255:
            break
        if k == 27:
            sys.exit("aborted")
    cv2.destroyWindow(title)
    return np.array(pts, dtype=np.float32)


def warp_chart(img: np.ndarray, corners: np.ndarray, w: int, h: int) -> np.ndarray:
    import cv2
    dst = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float32)
    M = cv2.getPerspectiveTransform(corners, dst)
    return cv2.warpPerspective(img, M, (w, h))


def white_norm(img: np.ndarray) -> tuple[float, float, float]:
    """Per-channel gains that map the boxed white card to (T,T,T)."""
    import cv2
    b = cv2.selectROI("Box the WHITE CARD, then ENTER", img,
                      showCrosshair=True, fromCenter=False)
    cv2.destroyWindow("Box the WHITE CARD, then ENTER")
    if b[2] == 0 or b[3] == 0:
        sys.exit("no white box drawn")
    patch = img[int(b[1]):int(b[1] + b[3]), int(b[0]):int(b[0] + b[2])]
    mb = patch.reshape(-1, 3).mean(axis=0)  # B,G,R
    r, g, bl = float(mb[2]), float(mb[1]), float(mb[0])
    if min(r, g, bl) < 1.0:
        sys.exit("white card too dark to balance")
    return WHITE_TARGET / r, WHITE_TARGET / g, WHITE_TARGET / bl


def sample_at(chart: np.ndarray, cx: float, cy: float, hx: int, hy: int,
              gR: float, gG: float, gB: float):
    """Masked median of a box -> white-balanced (r,g,b) + clip flag."""
    x0, y0 = max(0, int(cx - hx)), max(0, int(cy - hy))
    x1, y1 = int(cx + hx), int(cy + hy)
    patch = chart[y0:y1, x0:x1].reshape(-1, 3)
    if patch.size == 0:
        return 0.0, 0.0, 0.0, False
    med = np.median(patch, axis=0)  # B,G,R, robust to gloss
    rr, gg, bb = float(med[2]) * gR, float(med[1]) * gG, float(med[0]) * gB
    clip = rr > 255.5 or gg > 255.5 or bb > 255.5
    return min(255.0, rr), min(255.0, gg), min(255.0, bb), clip


def emit_header(out_path: Path, levels_by_pad, provenance: str) -> None:
    lines = [
        "#pragma once",
        "#include <stdint.h>",
        "",
        "// Auto-generated by tools/calibrate.py. Do not edit by hand.",
        "// Lab via the same rgb_to_lab as strip_read.py / color_match.cpp.",
        f"// {provenance}",
        "",
        "struct LevelRef { const char *label; float L; float a; float b; };",
        "struct PadRef   { const char *name;  int n_levels; const LevelRef *levels; };",
        "",
        f"#define N_PADS_REF {len(levels_by_pad)}",
        "",
    ]
    for pad in PAD_ORDER:
        if pad not in levels_by_pad:
            continue
        var = f"{pad.upper()}_LV"
        lines.append(f"static const LevelRef {var}[] = {{")
        for label, r, g, b in levels_by_pad[pad]:
            L, a, bb = rgb_to_lab(r, g, b)
            safe = label.replace('"', '\\"')
            lines.append(f'    {{ "{safe}", {L:.1f}f, {a:.1f}f, {bb:.1f}f }},'
                         f'  // rgb({int(round(r))},{int(round(g))},{int(round(b))})')
        lines.append("};")
    lines += ["", "#define _N(arr) (int)(sizeof(arr) / sizeof((arr)[0]))",
              "static const PadRef PAD_REFS[N_PADS_REF] = {"]
    for pad in PAD_ORDER:
        if pad not in levels_by_pad:
            continue
        var = f"{pad.upper()}_LV"
        lines.append(f'    {{ "{pad}", _N({var}), {var} }},')
    lines += ["};", ""]
    out_path.write_text("\n".join(lines), encoding="utf-8")
    print(f"wrote {out_path}")


def resolve_shots(args) -> list[tuple[Path, list[str]]]:
    allow_partial = getattr(args, "allow_partial", False)
    if args.shot:
        if len(args.shot) != len(args.pads):
            sys.exit("each --shot needs a matching --pads")
        shots = []
        for img_path, pad_csv in zip(args.shot, args.pads):
            pads = [p.strip() for p in pad_csv.split(",") if p.strip()]
            for p in pads:
                if p not in PAD_LEVEL_LABELS:
                    sys.exit(f"unknown pad '{p}' (known: {', '.join(PAD_ORDER)})")
            shots.append((img_path, pads))
    elif args.image:
        shots = [(args.image, list(PAD_ORDER))]
    else:
        sys.exit("give a positional image, or --shot/--pads pairs")
    seen: list[str] = [p for _, pads in shots for p in pads]
    dup = {p for p in seen if seen.count(p) > 1}
    if dup:
        sys.exit(f"pad(s) covered by more than one shot: {', '.join(sorted(dup))}")
    missing = [p for p in PAD_ORDER if p not in seen]
    if missing:
        msg = f"pads not covered: {', '.join(missing)}"
        if not allow_partial:
            sys.exit(f"{msg}\nRefusing to emit a partial color_ref.h: the firmware "
                     "indexes PAD_REFS positionally against the ROIs, so a gap silently "
                     "misaligns pads. Cover all 10 pads, or pass --allow-partial with an "
                     "explicit --out (not the canonical color_ref.h).")
        print(f"warning (--allow-partial): {msg}; N_PADS_REF will be < 10")
    return shots


def run(args) -> None:
    import cv2
    shots = resolve_shots(args)
    levels_by_pad: dict[str, list[tuple[str, float, float, float]]] = {}
    prov_bits = []
    for si, (img_path, pads) in enumerate(shots):
        img = cv2.imread(str(img_path))
        if img is None:
            sys.exit(f"cannot read {img_path}")
        gR, gG, gB = (1.0, 1.0, 1.0)
        if not args.no_white:
            gR, gG, gB = white_norm(img)
            print(f"{img_path.name}: white->{WHITE_TARGET:.0f} "
                  f"gR={gR:.4f} gG={gG:.4f} gB={gB:.4f}")
        corners = pick_corners(
            img, f"{img_path.name}: click swatch-grid corners TL,TR,BR,BL")
        chart = warp_chart(img, corners, args.warp_w, args.warp_h)
        h, w = chart.shape[:2]
        rows = len(pads)
        row_pitch = h / rows
        hy = max(2, int(0.30 * row_pitch))
        hx_wide = max(2, int(0.5 * args.wide_pitch * w * 0.55))
        hx_neg = max(2, int(0.025 * w))
        overlay = chart.copy()
        clip_pads = []
        for row, pad in enumerate(pads):
            cy = (row + 0.5) * row_pitch
            out_rows = []
            pad_clip = False
            for col, label in enumerate(PAD_LEVEL_LABELS[pad]):
                cx = cell_center_x(col, w, args.neg_x, args.wide_x0, args.wide_pitch)
                hx = hx_neg if col == 0 else hx_wide
                r, g, b, clip = sample_at(chart, cx, cy, hx, hy, gR, gG, gB)
                pad_clip = pad_clip or clip
                out_rows.append((label, r, g, b))
                x0, y0, x1, y1 = int(cx - hx), int(cy - hy), int(cx + hx), int(cy + hy)
                box_c = (0, 165, 255) if clip else (0, 0, 255)
                cv2.rectangle(overlay, (x0, y0), (x1, y1), box_c, 2)
                cv2.putText(overlay, _ascii(f"{pad}:{label}"), (x0, max(11, y0 - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, box_c, 1, cv2.LINE_AA)
                print(f"  {pad:5s} {label:14s} "
                      f"RGB=({r:5.1f},{g:5.1f},{b:5.1f}){'  CLIP' if clip else ''}")
            if pad_clip:
                clip_pads.append(pad)
            levels_by_pad[pad] = out_rows
        ov_path = HERE / f"calibrate_overlay_{si}_{img_path.stem}.png"
        cv2.imwrite(str(ov_path), overlay)
        print(f"[overlay] {ov_path}  <-- INSPECT: red boxes must sit on the swatches")
        if clip_pads:
            print(f"warn: channel clipped on {', '.join(clip_pads)} (orange boxes); make "
                  "the white card the brightest surface and re-shoot, else near-white "
                  "swatches collapse together.")
        prov_bits.append(f"{img_path.name}[{','.join(pads)}]")
    wb = "no-wb" if args.no_white else "white-balanced"
    emit_header(args.out, levels_by_pad, f"shots ({wb}): {' '.join(prov_bits)}")


# ---- selftest (no GUI) ---------------------------------------------------

def _synthetic_chart(pads, neg_x, wide_x0, wide_pitch, w=1400, h=900):
    """Paint a swatch block matching the two-pitch sampling model; returns the
    BGR image and the planted RGB by (row,col)."""
    img = np.zeros((h, w, 3), dtype=np.uint8)
    planted = {}
    rows = len(pads)
    row_pitch = h / rows
    for row, pad in enumerate(pads):
        cy = (row + 0.5) * row_pitch
        for col, _label in enumerate(PAD_LEVEL_LABELS[pad]):
            cx = cell_center_x(col, w, neg_x, wide_x0, wide_pitch)
            rr = (40 + 23 * row) % 200 + 20
            gg = (60 + 31 * col) % 200 + 20
            bb = (90 + 17 * (row + col)) % 200 + 20
            planted[(row, col)] = (rr, gg, bb)
            x0, y0 = int(cx - 40), int(cy - 40)
            x1, y1 = int(cx + 40), int(cy + 40)
            img[max(0, y0):y1, max(0, x0):x1] = (bb, gg, rr)
    return img, planted


def selftest() -> int:
    import tempfile
    import strip_read
    fails = 0

    # 1. rgb_to_lab agrees with pdf_ref.py's transform (independent copy).
    try:
        import pdf_ref
        for rgb in [(255, 255, 255), (0, 0, 0), (128, 64, 200), (10, 240, 33)]:
            a = rgb_to_lab(*rgb)
            b = pdf_ref.rgb_to_lab(*rgb)
            if max(abs(x - y) for x, y in zip(a, b)) > 1e-6:
                fails += 1
                print(f"FAIL rgb_to_lab vs pdf_ref {rgb}: {a} != {b}")
    except Exception as e:  # noqa: BLE001
        print(f"skip pdf_ref cross-check: {e}")

    # 2. white_norm math: any white maps to (T,T,T) on all three channels.
    r, g, b = 210.0, 200.0, 190.0
    gR, gG, gB = WHITE_TARGET / r, WHITE_TARGET / g, WHITE_TARGET / b
    if (abs(r * gR - WHITE_TARGET) > 1e-6 or abs(g * gG - WHITE_TARGET) > 1e-6
            or abs(b * gB - WHITE_TARGET) > 1e-6):
        fails += 1
        print("FAIL white normalisation")

    # 3. two-pitch sampling recovers planted colours; full round-trip parses back.
    neg_x, wide_x0, wide_pitch = DEF_NEG_X, DEF_WIDE_X0, DEF_WIDE_PITCH
    chart, planted = _synthetic_chart(PAD_ORDER, neg_x, wide_x0, wide_pitch)
    h, w = chart.shape[:2]
    levels_by_pad = {}
    for row, pad in enumerate(PAD_ORDER):
        cy = (row + 0.5) * h / len(PAD_ORDER)
        out_rows = []
        for col, label in enumerate(PAD_LEVEL_LABELS[pad]):
            cx = cell_center_x(col, w, neg_x, wide_x0, wide_pitch)
            rr, gg, bb, _ = sample_at(chart, cx, cy, 20, 20, 1.0, 1.0, 1.0)
            pr, pg, pb = planted[(row, col)]
            if abs(rr - pr) > 1.5 or abs(gg - pg) > 1.5 or abs(bb - pb) > 1.5:
                fails += 1
                print(f"FAIL sample {pad}/{label}: got ({rr},{gg},{bb}) "
                      f"want ({pr},{pg},{pb})")
            out_rows.append((label, rr, gg, bb))
        levels_by_pad[pad] = out_rows

    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "color_ref.h"
        emit_header(out, levels_by_pad, "selftest")
        pads = strip_read.parse_color_ref(out)
        if len(pads) != len(PAD_ORDER):
            fails += 1
            print(f"FAIL round-trip pad count {len(pads)}")
        for (pname, levels), order_pad in zip(pads, PAD_ORDER):
            if pname != order_pad:
                fails += 1
                print(f"FAIL pad order {pname} != {order_pad}")
            want = PAD_LEVEL_LABELS[order_pad]
            if [lbl for lbl, *_ in levels] != want:
                fails += 1
                print(f"FAIL labels {order_pad}: {[l for l, *_ in levels]} != {want}")
            for idx, (lbl, L, a, b) in enumerate(levels):
                mi, _, md, _ = strip_read.match_level(levels, (L, a, b))
                if mi != idx or md > 1e-3:
                    fails += 1
                    print(f"FAIL self-match {order_pad}/{lbl}: idx {mi} dE {md:.3f}")

    # 4. resolve_shots coverage logic (full + partial guard).
    class Full:
        image = None
        shot = [Path("a.jpg"), Path("b.jpg")]
        pads = ["LEU,NIT,URO,PRO,pH", "BLD,SG,KET,BIL,GLU"]
        allow_partial = False
    got = resolve_shots(Full())
    if [p for _, ps in got for p in ps] != PAD_ORDER:
        fails += 1
        print("FAIL resolve_shots split coverage")

    class Partial:
        image = None
        shot = [Path("a.jpg")]
        pads = ["LEU,NIT"]
        allow_partial = False
    try:
        resolve_shots(Partial())
        fails += 1
        print("FAIL resolve_shots should reject partial coverage without --allow-partial")
    except SystemExit:
        pass

    print(f"selftest: {'OK' if fails == 0 else str(fails) + ' FAILURES'}")
    return 1 if fails else 0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("image", nargs="?", type=Path, help="single-shot, all pads")
    ap.add_argument("--shot", action="append", default=[], type=Path,
                    help="a photo; repeat with a matching --pads")
    ap.add_argument("--pads", action="append", default=[],
                    help="comma list of pads in the matching --shot")
    ap.add_argument("--no-white", action="store_true",
                    help="skip white-card balancing (NOT recommended; breaks scale match)")
    ap.add_argument("--neg-x", type=float, default=DEF_NEG_X,
                    help="narrow first-cell centre, fraction of warped width")
    ap.add_argument("--wide-x0", type=float, default=DEF_WIDE_X0,
                    help="first wide-cell centre, fraction of warped width")
    ap.add_argument("--wide-pitch", type=float, default=DEF_WIDE_PITCH,
                    help="wide-cell pitch, fraction of warped width")
    ap.add_argument("--allow-partial", action="store_true",
                    help="permit a < 10-pad output (requires explicit non-canonical --out)")
    ap.add_argument("--out", type=Path, default=CANONICAL_OUT)
    ap.add_argument("--warp-w", type=int, default=1400)
    ap.add_argument("--warp-h", type=int, default=900)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest())
    if args.allow_partial and args.out.resolve() == CANONICAL_OUT.resolve():
        sys.exit("--allow-partial must not overwrite the canonical color_ref.h; "
                 "pass an explicit --out for a partial table.")
    if args.no_white:
        print("warning: --no-white; swatches are NOT normalised to a common white. "
              "strip_read.py always white-normalises, so the table scale won't match "
              "unless every shot used identical exposure.")
    run(args)


if __name__ == "__main__":
    main()
