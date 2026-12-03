"""
Python-only strip reader + level judgment. White-balance off a white card,
read each pad's colour, then (with --ref) match against color_ref.h using the
SAME CIEDE2000 + sRGB->Lab math as the firmware, and (with --interpret) print
the severity + 繁中 line from interpret.cpp. Fully replaces the firmware
judgment pipeline on the PC side -- the board only has to emit JPEGs.

Scene this is built for:
    [ dry strip ]   [ white card ]   [ water-dipped strip ]
The white card sets white balance; the dry strip is the blank baseline; the
dipped strip is what gets matched against the reference chart. With two strips
you also see each pad's dry->dipped change (the raw reaction signal).

Pipeline per pad (matches firmware order):
    mean camera RGB -> white-balance gains -> rgb_to_lab (CIE Lab, D65)
    -> CIEDE2000 vs each reference level -> nearest level -> interpret.

Usage:
    python strip_read.py                          # uses strip.jpg, auto-matches
    python strip_read.py --img myshot.jpg
    python strip_read.py --url http://192.168.x.x/frame.jpg   # grab over WiFi
    python strip_read.py --strips 1               # one strip only
    python strip_read.py --no-wb                  # skip the white-card step
    python strip_read.py --reverse                # strip seen LAST-pad-first
    python strip_read.py --selftest               # numeric self-check, no GUI

Fixed-rig + timed workflow (recommended for the dipped read):
    # 1) box ONCE: draw 10 boxes per strip yourself (pad order LEU->GLU), save geom
    python strip_read.py --rtsp --geom rig.json --manual
    # 2) timed run: reuse rig.json, sample each pad at its own develop time, one table
    python strip_read.py --rtsp --geom rig.json --timed
Per-pad develop times (s) live in READ_SECONDS; default:
    GLU30 BIL30 KET40 SG45 NIT60 URO60 PRO60 pH60 BLD60 LEU120  (edit to your bottle).

Box order when prompted (must match PAD_NAMES: LEU,NIT,URO,PRO,pH,BLD,SG,KET,
BIL,GLU as the camera sees them; use --reverse if your strip is flipped):
    1. WHITE CARD          (unless --no-wb)
    2. DRY strip pad row    (skipped when --strips 1)
    3. READING strip pad row (the dipped one; this is what gets judged)
Each pad-row box is split into --n evenly spaced pads along its long axis.

pip install opencv-python numpy
"""
from __future__ import annotations

import argparse
import math
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
AMBIGUOUS_DE = 3.0  # runner-up gap below this (in dE2000) flags an ambiguous match
WHITE_TARGET = 240.0  # white card is normalised to (T,T,T): removes colour cast
#                       AND fixes exposure, so L is comparable across shots and
#                       between this reader and the reference built by calibrate.py.
#                       Slight headroom below 255; channels above it are clipped
#                       and warned about (the white card must be the brightest surface).

# --timed: each pad develops at its own rate; reading everything at the end over-
# develops the fast pads (GLU/BIL/KET) -> false high. Sample each pad from the frame
# nearest its own time. Keyed by color_ref.h pad name; edit to match your bottle label.
DEFAULT_READ_S = 60
READ_SECONDS = {
    "GLU": 30, "BIL": 30, "KET": 40, "SG": 45,
    "NIT": 60, "URO": 60, "PRO": 60, "pH": 60, "BLD": 60,
    "LEU": 120,
}


# ---- colour math: faithful port of color_match.cpp -----------------------

def _srgb_to_linear(c: float) -> float:
    c = c / 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def _f_lab(t: float) -> float:
    return t ** (1.0 / 3.0) if t > 0.008856 else (7.787 * t + 16.0 / 116.0)


def rgb_to_lab(r: float, g: float, b: float) -> tuple[float, float, float]:
    """sRGB (0..255) -> CIE Lab (D65). Identical transform to color_match.cpp,
    so results live in the same space as color_ref.h."""
    rl, gl, bl = _srgb_to_linear(r), _srgb_to_linear(g), _srgb_to_linear(b)
    X = rl * 0.4124564 + gl * 0.3575761 + bl * 0.1804375
    Y = rl * 0.2126729 + gl * 0.7151522 + bl * 0.0721750
    Z = rl * 0.0193339 + gl * 0.1191920 + bl * 0.9503041
    X /= 0.95047
    Y /= 1.00000
    Z /= 1.08883
    fx, fy, fz = _f_lab(X), _f_lab(Y), _f_lab(Z)
    return 116.0 * fy - 16.0, 500.0 * (fx - fy), 200.0 * (fy - fz)


def delta_e2000(lab1: tuple[float, float, float],
                lab2: tuple[float, float, float]) -> float:
    """CIEDE2000 (kL=kC=kH=1), Sharma et al. 2005. Port of color_match.cpp."""
    L1, a1, b1 = lab1
    L2, a2, b2 = lab2
    C1 = math.hypot(a1, b1)
    C2 = math.hypot(a2, b2)
    Cbar = 0.5 * (C1 + C2)
    Cbar7 = Cbar ** 7
    G = 0.5 * (1.0 - math.sqrt(Cbar7 / (Cbar7 + 25.0 ** 7)))
    a1p = (1.0 + G) * a1
    a2p = (1.0 + G) * a2
    C1p = math.hypot(a1p, b1)
    C2p = math.hypot(a2p, b2)

    def hue_deg(ap: float, bp: float) -> float:
        if ap == 0.0 and bp == 0.0:
            return 0.0
        h = math.degrees(math.atan2(bp, ap))
        return h + 360.0 if h < 0.0 else h

    h1p = hue_deg(a1p, b1)
    h2p = hue_deg(a2p, b2)
    dLp = L2 - L1
    dCp = C2p - C1p

    if C1p * C2p == 0.0:
        dhp = 0.0
    else:
        diff = h2p - h1p
        if diff > 180.0:
            dhp = diff - 360.0
        elif diff < -180.0:
            dhp = diff + 360.0
        else:
            dhp = diff
    dHp = 2.0 * math.sqrt(C1p * C2p) * math.sin(math.radians(dhp * 0.5))

    Lbarp = 0.5 * (L1 + L2)
    Cbarp = 0.5 * (C1p + C2p)

    if C1p * C2p == 0.0:
        Hbarp = h1p + h2p
    else:
        s = h1p + h2p
        if abs(h1p - h2p) <= 180.0:
            Hbarp = 0.5 * s
        else:
            Hbarp = 0.5 * (s + 360.0) if s < 360.0 else 0.5 * (s - 360.0)

    T = (1.0
         - 0.17 * math.cos(math.radians(Hbarp - 30.0))
         + 0.24 * math.cos(math.radians(2.0 * Hbarp))
         + 0.32 * math.cos(math.radians(3.0 * Hbarp + 6.0))
         - 0.20 * math.cos(math.radians(4.0 * Hbarp - 63.0)))

    dTheta = 30.0 * math.exp(-(((Hbarp - 275.0) / 25.0) ** 2))
    Cbarp7 = Cbarp ** 7
    Rc = 2.0 * math.sqrt(Cbarp7 / (Cbarp7 + 25.0 ** 7))
    Lm50sq = (Lbarp - 50.0) ** 2
    SL = 1.0 + (0.015 * Lm50sq) / math.sqrt(20.0 + Lm50sq)
    SC = 1.0 + 0.045 * Cbarp
    SH = 1.0 + 0.015 * Cbarp * T
    RT = -math.sin(math.radians(2.0 * dTheta)) * Rc

    termL = dLp / SL
    termC = dCp / SC
    termH = dHp / SH
    return math.sqrt(termL * termL + termC * termC + termH * termH
                     + RT * termC * termH)


# ---- reference + interpret parsing ---------------------------------------

_LEVELREF_BLOCK = re.compile(
    r"static\s+const\s+LevelRef\s+(\w+)\s*\[\]\s*=\s*\{(.*?)\};", re.DOTALL)
_LEVELREF_ROW = re.compile(
    r'\{\s*"((?:[^"\\]|\\.)*)"\s*,\s*'
    r'(-?\d+(?:\.\d+)?)f?\s*,\s*(-?\d+(?:\.\d+)?)f?\s*,\s*(-?\d+(?:\.\d+)?)f?\s*\}')
_PADREFS_BLOCK = re.compile(r"PAD_REFS\s*\[[^\]]*\]\s*=\s*\{(.*?)\};", re.DOTALL)
_PADREFS_ROW = re.compile(r'\{\s*"([^"]+)"\s*,\s*_N\(\w+\)\s*,\s*(\w+)\s*\}')


def parse_color_ref(path: Path):
    """Return ordered [(pad_name, [(label, L, a, b), ...]), ...] from color_ref.h."""
    text = path.read_text(encoding="utf-8", errors="ignore")
    arrays: dict[str, list[tuple[str, float, float, float]]] = {}
    for m in _LEVELREF_BLOCK.finditer(text):
        name, body = m.group(1), m.group(2)
        rows = [(lbl, float(L), float(a), float(b))
                for lbl, L, a, b in _LEVELREF_ROW.findall(body)]
        arrays[name] = rows
    order_block = _PADREFS_BLOCK.search(text)
    if not order_block:
        raise ValueError("PAD_REFS table not found in color_ref.h")
    out = []
    for pad_name, arr_name in _PADREFS_ROW.findall(order_block.group(1)):
        if arr_name not in arrays:
            raise ValueError(f"PAD_REFS references unknown array {arr_name}")
        out.append((pad_name, arrays[arr_name]))
    return out


_LEVELTEXT_BLOCK = re.compile(
    r"static\s+const\s+LevelText\s+(\w+)\s*\[\]\s*=\s*\{(.*?)\};", re.DOTALL)
_LEVELTEXT_ROW = re.compile(
    r'\{\s*(SEV_\w+)\s*,\s*"((?:[^"\\]|\\.)*)"\s*,\s*"((?:[^"\\]|\\.)*)"\s*\}')
_PADINT_BLOCK = re.compile(r"PAD_INTERPRET\s*\[[^\]]*\]\s*=\s*\{(.*?)\};", re.DOTALL)
_PADINT_ROW = re.compile(r"\{\s*(\w+_TXT)\s*,")


def parse_interpret(path: Path):
    """Return ordered [[(sev, zh, cause), ...], ...] from interpret.cpp, in
    PAD_INTERPRET order (same pad order as color_ref.h)."""
    text = path.read_text(encoding="utf-8", errors="ignore")
    arrays: dict[str, list[tuple[str, str, str]]] = {}
    for m in _LEVELTEXT_BLOCK.finditer(text):
        name, body = m.group(1), m.group(2)
        arrays[name] = [(sev, zh, cause)
                        for sev, zh, cause in _LEVELTEXT_ROW.findall(body)]
    order_block = _PADINT_BLOCK.search(text)
    if not order_block:
        raise ValueError("PAD_INTERPRET table not found in interpret.cpp")
    out = []
    for arr_name in _PADINT_ROW.findall(order_block.group(1)):
        if arr_name not in arrays:
            raise ValueError(f"PAD_INTERPRET references unknown array {arr_name}")
        out.append(arrays[arr_name])
    return out


def match_level(levels, measured_lab):
    """Nearest reference level by CIEDE2000. Returns (idx, label, dE, runner_up)."""
    best_i, best_lbl, best_d, second = -1, "?", 1e9, 1e9
    for i, (lbl, L, a, b) in enumerate(levels):
        d = delta_e2000(measured_lab, (L, a, b))
        if d < best_d:
            second = best_d
            best_d, best_i, best_lbl = d, i, lbl
        elif d < second:
            second = d
    return best_i, best_lbl, best_d, second


# pH / SG are absolute-scale indicators (no "negative" level): the dry pad is NOT
# a meaningful zero, so the dry->wet delta carries less meaning than the absolute
# wet colour. Relative matching still runs for them, but the result is flagged
# approximate. All other pads have a true negative/baseline level 0.
ABSOLUTE_PADS = {"pH", "SG"}


def match_level_relative(levels, dry_lab, wet_lab):
    """Relative match: translate the measured colour so the measured DRY pad lands
    on the chart's baseline (level 0), then match the dry->wet shift against the
    chart's own level progression. The dry pad self-calibrates each pad, so no
    absolute white card / dark box is needed -- a uniform colour cast or exposure
    offset on both dry and wet cancels in the delta. Returns
    (idx, label, dE, runner_up, aligned_lab, delta_lab)."""
    base = levels[0]  # (label, L, a, b); baseline = chart negative / lowest level
    dL = wet_lab[0] - dry_lab[0]
    da = wet_lab[1] - dry_lab[1]
    db = wet_lab[2] - dry_lab[2]
    aligned = (base[1] + dL, base[2] + da, base[3] + db)
    idx, lbl, d, runner = match_level(levels, aligned)
    return idx, lbl, d, runner, aligned, (dL, da, db)


SEV_ZH = {"SEV_NORMAL": "正常", "SEV_CAUTION": "注意",
          "SEV_ABNORMAL": "異常", "SEV_UNKNOWN": "未知"}


# ---- image capture + ROI sampling ----------------------------------------

def grab_url(url: str):
    import cv2
    import numpy as np
    import urllib.request
    sep = "&" if "?" in url else "?"
    req = urllib.request.Request(
        f"{url}{sep}t={int(time.time() * 1000)}",
        headers={"Connection": "close", "Cache-Control": "no-cache"},
    )
    with urllib.request.urlopen(req, timeout=5) as resp:
        data = resp.read()
    bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        sys.exit("could not decode frame from URL")
    return bgr


def grab_rtsp(url: str, warmup: int = 30):
    """One frame off the board's RTSP. Reads `warmup` frames first to clear the
    mid-stream join garbage (PPS/decode errors until the first keyframe) and let
    auto-exposure settle; keeps the last good frame."""
    import os
    import cv2
    os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp")
    os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "8")  # fatal: hide H264 startup spam
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        sys.exit(f"cannot open {url} (board RTSP up? same network? only one client at a time)")
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:  # noqa: BLE001 - not all backends honor it
        pass
    frame = None
    for _ in range(max(1, warmup)):
        ok, f = cap.read()
        if ok and f is not None:
            frame = f
    cap.release()
    if frame is None:
        sys.exit("RTSP opened but no frame decoded (retry; reboot board if a VLC session is stuck)")
    return frame


def box(win: str, img: np.ndarray) -> tuple[int, int, int, int]:
    import cv2
    b = cv2.selectROI(win, img, showCrosshair=True, fromCenter=False)
    cv2.destroyWindow(win)
    if b[2] == 0 or b[3] == 0:
        sys.exit("no box drawn, aborted")
    return int(b[0]), int(b[1]), int(b[2]), int(b[3])


def boxes_multi(zone: str, img: np.ndarray, n: int, labels=None):
    """Draw n boxes one at a time, one window per pad (reliable single-ROI flow:
    drag, then ENTER or SPACE to confirm -> next pad). Confirmed boxes stay drawn
    on the canvas as progress. Returns a list of n [x,y,w,h] in draw order."""
    import cv2
    labels = labels or [str(i + 1) for i in range(n)]
    canvas = img.copy()
    out = []
    for i in range(n):
        lbl = labels[i] if i < len(labels) else str(i + 1)
        win = f"{zone}: pad {i + 1}/{n} = {lbl}  [drag box, ENTER/SPACE=confirm]"
        b = cv2.selectROI(win, canvas, showCrosshair=True, fromCenter=False)
        cv2.destroyWindow(win)
        if b[2] == 0 or b[3] == 0:
            sys.exit(f"{zone}: no box drawn for pad {i + 1} ({lbl}); aborted "
                     "(re-run to start over)")
        x, y, w, h = int(b[0]), int(b[1]), int(b[2]), int(b[3])
        out.append((x, y, w, h))
        cv2.rectangle(canvas, (x, y), (x + w, y + h), (0, 255, 0), 1)
        cv2.putText(canvas, lbl, (x, max(10, y - 3)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
    return out


def mean_rgb(img: np.ndarray, x0: int, y0: int, x1: int, y1: int):
    patch = img[max(0, y0):y1, max(0, x0):x1].reshape(-1, 3).mean(axis=0)  # B,G,R
    return float(patch[2]), float(patch[1]), float(patch[0])


def save_geom(path, *, n, orient, reverse, strips, no_wb, manual,
              white=None, dry=None, wet=None, dry_pads=None, wet_pads=None):
    import json
    d = {"note": "strip_read fixed-rig ROI boxes; [x,y,w,h]",
         "n": n, "orient": orient, "reverse": bool(reverse),
         "strips": strips, "no_wb": bool(no_wb), "manual": bool(manual),
         "white": list(white) if white else None}
    if manual:
        d["wet_pads"] = [list(b) for b in wet_pads]
        d["dry_pads"] = [list(b) for b in dry_pads] if dry_pads else None
    else:
        d["dry"] = list(dry) if dry else None
        d["wet"] = list(wet)
    path.write_text(json.dumps(d, indent=2), encoding="utf-8")


def load_geom(path):
    import json
    d = json.loads(path.read_text(encoding="utf-8"))
    if not (d.get("wet") or d.get("wet_pads")):
        sys.exit(f"{path.name}: no wet boxes; re-box with --rebox")
    d.setdefault("manual", bool(d.get("wet_pads")))
    return d


def pad_centers(box_, n, orient):
    x, y, w, h = box_
    if orient == 0:
        pitch = w / n
        cy = y + h / 2.0
        hx = max(2, int(pitch * 0.5 * 0.7))
        hy = max(2, int(h * 0.5 * 0.8))
        return [(x + (i + 0.5) * pitch, cy, hx, hy) for i in range(n)]
    pitch = h / n
    cx = x + w / 2.0
    hx = max(2, int(w * 0.5 * 0.8))
    hy = max(2, int(pitch * 0.5 * 0.7))
    return [(cx, y + (i + 0.5) * pitch, hx, hy) for i in range(n)]


def read_strip(img, box_, n, orient, gR, gG, gB, vis, color, reverse):
    import cv2
    rows = []
    clipped = 0
    centers = pad_centers(box_, n, orient)
    if reverse:
        centers = list(reversed(centers))
    for (cx, cy, hx, hy) in centers:
        x0, y0, x1, y1 = int(cx - hx), int(cy - hy), int(cx + hx), int(cy + hy)
        r, g, b = mean_rgb(img, x0, y0, x1, y1)
        rr, gg, bb = r * gR, g * gG, b * gB
        if rr > 255.5 or gg > 255.5 or bb > 255.5:
            clipped += 1
        r2, g2, b2 = min(255.0, rr), min(255.0, gg), min(255.0, bb)
        lab = rgb_to_lab(r2, g2, b2)
        rows.append(((r2, g2, b2), lab))
        cv2.rectangle(vis, (x0, y0), (x1, y1), color, 1)
    return rows, clipped


def read_boxes(img, boxes, gR, gG, gB, vis, color, inset=0.1):
    """Sample one mean per user-drawn box (manual per-pad mode), central (1-2*inset)
    of each box. Boxes are in pad order (no --reverse: the user drew them ordered)."""
    import cv2
    rows = []
    clipped = 0
    for (x, y, w, h) in boxes:
        ix, iy = int(w * inset), int(h * inset)
        x0, y0, x1, y1 = int(x + ix), int(y + iy), int(x + w - ix), int(y + h - iy)
        if x1 <= x0:
            x0, x1 = int(x), int(x + w)
        if y1 <= y0:
            y0, y1 = int(y), int(y + h)
        r, g, b = mean_rgb(img, x0, y0, x1, y1)
        rr, gg, bb = r * gR, g * gG, b * gB
        if rr > 255.5 or gg > 255.5 or bb > 255.5:
            clipped += 1
        r2, g2, b2 = min(255.0, rr), min(255.0, gg), min(255.0, bb)
        rows.append(((r2, g2, b2), rgb_to_lab(r2, g2, b2)))
        cv2.rectangle(vis, (x0, y0), (x1, y1), color, 1)
    return rows, clipped


def compute_gains(img, white_box):
    """White-balance gains from the white-card box (None -> no balance). Recompute
    per frame so lighting drift over a timed run is corrected each time."""
    if white_box is None:
        return 1.0, 1.0, 1.0, ""
    wx, wy, ww, wh = white_box
    r, g, b = mean_rgb(img, wx, wy, wx + ww, wy + wh)
    if min(r, g, b) < 1.0:
        sys.exit("white card too dark to balance")
    gR, gG, gB = WHITE_TARGET / r, WHITE_TARGET / g, WHITE_TARGET / b
    cast = f"red {'boost' if gR > gG else 'cut'}, blue {'boost' if gB > gG else 'cut'}"
    info = (f"white card raw RGB=({r:.1f},{g:.1f},{b:.1f}) -> norm "
            f"({WHITE_TARGET:.0f},{WHITE_TARGET:.0f},{WHITE_TARGET:.0f})  "
            f"gains gR={gR:.4f} gG={gG:.4f} gB={gB:.4f}  (cast: {cast})")
    return gR, gG, gB, info


def read_zone(img, manual, geom, n, orient, gR, gG, gB, vis, color, reverse):
    """Dispatch: manual -> per-pad boxes; else single box auto-split into n pads."""
    if manual:
        return read_boxes(img, geom, gR, gG, gB, vis, color)
    return read_strip(img, geom, n, orient, gR, gG, gB, vis, color, reverse)


def draw_overlay(cv2, frame, manual, wet_geom, dry_geom, white_box,
                 n, orient, reverse):
    """Cheap rectangle-only overlay for the live preview (no sampling/WB)."""
    def _rects(geom):
        if manual:
            return [(int(x), int(y), int(x + w), int(y + h)) for (x, y, w, h) in geom]
        centers = pad_centers(geom, n, orient)
        if reverse:
            centers = list(reversed(centers))
        return [(int(cx - hx), int(cy - hy), int(cx + hx), int(cy + hy))
                for (cx, cy, hx, hy) in centers]
    if dry_geom is not None:
        for (x0, y0, x1, y1) in _rects(dry_geom):
            cv2.rectangle(frame, (x0, y0), (x1, y1), (0, 255, 0), 1)
    for (x0, y0, x1, y1) in _rects(wet_geom):
        cv2.rectangle(frame, (x0, y0), (x1, y1), (0, 0, 255), 1)
    if white_box is not None:
        wx, wy, ww, wh = white_box
        cv2.rectangle(frame, (int(wx), int(wy)), (int(wx + ww), int(wy + wh)),
                      (255, 255, 0), 1)
    return frame


# ---- self-test (no GUI) --------------------------------------------------

# Sharma et al. 2005 CIEDE2000 supplementary test data (subset of the 34 pairs).
_SHARMA = [
    ((50, 2.6772, -79.7751), (50, 0, -82.7485), 2.0425),
    ((50, 3.1571, -77.2803), (50, 0, -82.7485), 2.8615),
    ((50, 2.8361, -74.0200), (50, 0, -82.7485), 3.4412),
    ((50, -1.3802, -84.2814), (50, 0, -82.7485), 1.0000),
    ((50, -1.1848, -84.8006), (50, 0, -82.7485), 1.0000),
    ((50, -0.9009, -85.5211), (50, 0, -82.7485), 1.0000),
    ((50, 0, 0), (50, -1, 2), 2.3669),
    ((50, -1, 2), (50, 0, 0), 2.3669),
    ((50, 2.4900, -0.0010), (50, -2.4900, 0.0009), 7.1792),
    ((50, 2.4900, -0.0010), (50, -2.4900, 0.0011), 7.2195),
    ((50, -0.0010, 2.4900), (50, 0.0009, -2.4900), 4.8045),
    ((50, -0.0010, 2.4900), (50, 0.0011, -2.4900), 4.7461),
    ((50, 2.5, 0), (50, 0, -2.5), 4.3065),
    ((50, 2.5, 0), (73, 25, -18), 27.1492),
    ((50, 2.5, 0), (61, -5, 29), 22.8977),
    ((50, 2.5, 0), (56, -27, -3), 31.9030),
    ((50, 2.5, 0), (58, 24, 15), 19.4535),
    ((50, 2.5, 0), (50, 3.1736, 0.5854), 1.0000),
    ((50, 2.5, 0), (50, 3.2972, 0), 1.0000),
    ((50, 2.5, 0), (50, 1.8634, 0.5757), 1.0000),
    ((50, 2.5, 0), (50, 3.2592, 0.3350), 1.0000),
    ((60.2574, -34.0099, 36.2677), (60.4626, -34.1751, 39.4387), 1.2644),
    ((63.0109, -31.0961, -5.8663), (62.8187, -29.7946, -4.0864), 1.2630),
    ((61.2901, 3.7196, -5.3901), (61.4292, 2.2480, -4.9620), 1.8731),
    ((35.0831, -44.1164, 3.7933), (35.0232, -40.0716, 1.5901), 1.8645),
    ((22.7233, 20.0904, -46.6940), (23.0331, 14.9730, -42.5619), 2.0373),
    ((36.4612, 47.8580, 18.3852), (36.2715, 50.5065, 21.2231), 1.4146),
    ((90.8027, -2.0831, 1.4410), (91.1528, -1.6435, 0.0447), 1.4441),
    ((90.9257, -0.5406, -0.9208), (88.6381, -0.8985, -0.7239), 1.5381),
    ((6.7747, -0.2908, -2.4247), (5.8714, -0.0985, -2.2286), 0.6377),
    ((2.0776, 0.0795, -1.1350), (0.9033, -0.0636, -0.5514), 0.9082),
]


def selftest() -> int:
    fails = 0
    for lab1, lab2, expect in _SHARMA:
        got = delta_e2000(lab1, lab2)
        if abs(got - expect) > 1e-3:
            fails += 1
            print(f"FAIL dE2000 {lab1} vs {lab2}: got {got:.4f} expect {expect:.4f}")
    # rgb_to_lab anchors
    for rgb, exp in [((255, 255, 255), (100, 0, 0)), ((0, 0, 0), (0, 0, 0))]:
        L, a, b = rgb_to_lab(*rgb)
        if abs(L - exp[0]) > 1e-2 or abs(a - exp[1]) > 1e-2 or abs(b - exp[2]) > 1e-2:
            fails += 1
            print(f"FAIL rgb_to_lab {rgb}: got ({L:.3f},{a:.3f},{b:.3f})")
    # parser round-trip: a matched Lab equal to a reference entry -> dE ~ 0 on it
    ref_path = REPO / "color_ref.h"
    if ref_path.exists():
        pads = parse_color_ref(ref_path)
        if len(pads) != 10:
            fails += 1
            print(f"FAIL parse_color_ref: {len(pads)} pads (expect 10)")
        for pad_name, levels in pads:
            for idx, (lbl, L, a, b) in enumerate(levels):
                mi, mlbl, md, _ = match_level(levels, (L, a, b))
                if mi != idx or md > 1e-6:
                    fails += 1
                    print(f"FAIL match {pad_name}/{lbl}: idx {mi} dE {md:.4f}")
    int_path = REPO / "interpret.cpp"
    if ref_path.exists() and int_path.exists():
        pads = parse_color_ref(ref_path)
        texts = parse_interpret(int_path)
        if len(texts) != len(pads):
            fails += 1
            print(f"FAIL interpret pads {len(texts)} != ref pads {len(pads)}")
        else:
            for (pn, lv), tx in zip(pads, texts):
                if len(lv) != len(tx):
                    fails += 1
                    print(f"FAIL {pn}: {len(lv)} levels vs {len(tx)} interpret rows")
    print(f"selftest: {'OK' if fails == 0 else str(fails) + ' FAILURES'} "
          f"({len(_SHARMA)} dE2000 vectors)")
    return 1 if fails else 0


# ---- reporting -----------------------------------------------------------

def print_report(pads, texts, names, wet_rows, dry_rows, n, read_secs=None,
                 relative=False):
    print("\n-- raw read (white-balanced) --")
    hdr = "pad | RGB                 Lab"
    if dry_rows:
        hdr += "            | dryRGB              Lab              | dE(dry->dip)"
    if read_secs is not None:
        hdr += "  | t(s)"
    print(hdr)
    for i in range(n):
        nm = names[i] if i < len(names) else str(i)
        if wet_rows[i] is None:
            print(f"{nm:>3} | (no data — stream stalled at this pad's timepoint)")
            continue
        (wr, wl) = wet_rows[i]
        line = (f"{nm:>3} | ({wr[0]:5.1f},{wr[1]:5.1f},{wr[2]:5.1f})  "
                f"({wl[0]:5.1f},{wl[1]:6.1f},{wl[2]:6.1f})")
        if dry_rows:
            (dr, dl) = dry_rows[i]
            de = delta_e2000(dl, wl)
            line += (f" | ({dr[0]:5.1f},{dr[1]:5.1f},{dr[2]:5.1f})  "
                     f"({dl[0]:5.1f},{dl[1]:6.1f},{dl[2]:6.1f}) | {de:5.1f}")
        if read_secs is not None:
            line += f"  | {read_secs[i]:>4}"
        print(line)

    if not pads:
        return
    nj = min(n, len(pads))
    rel = relative and bool(dry_rows)
    if relative and not dry_rows:
        print("\nwarn: --relative needs a dry strip (strips=2); falling back to absolute.")
    mode = ("relative Δ(dry→dip) vs chart Δ(neg→level)" if rel
            else "CIEDE2000 vs color_ref.h")
    print(f"\n-- judgment ({mode}) --")
    header = "pad | level     dE   gap  flag"
    if rel:
        header += "  | Δ(dL,da,db)"
    if texts:
        header += "  | sev  繁中"
    print(header)
    saw_abs = False
    for i in range(nj):
        pad_name, levels = pads[i]
        if wet_rows[i] is None:
            print(f"{pad_name:>3} | (no data)")
            continue
        _, wl = wet_rows[i]
        if rel:
            _, dl = dry_rows[i]
            idx, lbl, d, runner, _aligned, dlab = match_level_relative(levels, dl, wl)
        else:
            idx, lbl, d, runner = match_level(levels, wl)
        gap = runner - d
        flag = "ambig" if gap < AMBIGUOUS_DE else ""
        if rel and pad_name in ABSOLUTE_PADS:
            flag = (flag + "*").strip() if flag else "*"
            saw_abs = True
        line = f"{pad_name:>3} | {lbl:<8} {d:5.1f} {gap:5.1f}  {flag:<6}"
        if rel:
            line += f" | ({dlab[0]:5.1f},{dlab[1]:5.1f},{dlab[2]:5.1f})"
        if texts:
            rows = texts[i]
            if 0 <= idx < len(rows):
                sev, zh, _cause = rows[idx]
                line += f"  | {SEV_ZH.get(sev, sev):<4} {zh}"
        print(line)
    if rel and saw_abs:
        print("* pH/SG 為絕對刻度（無陰性零點），乾→濕相對位移僅供參考，建議在穩定光源下核對絕對色。")
    if texts:
        print("\n本結果僅供居家初步參考，非醫療診斷。如有疑似異常請洽合格醫療院所。")


def run_timed(args, cv2) -> None:
    """Live multi-frame read: keep the RTSP stream open the whole time, sample each
    pad from the frame nearest its own develop time, then print one unified table."""
    import os
    if not args.rtsp:
        sys.exit("--timed needs --rtsp (a live stream to sample over time)")
    if not (args.geom and args.geom.exists()):
        sys.exit("--timed needs saved boxes: first run "
                 "'python strip_read.py --rtsp --geom rig.json --manual' to box & save")

    geo = load_geom(args.geom)
    n, orient, reverse = geo["n"], geo["orient"], geo["reverse"]
    strips, no_wb, manual = geo["strips"], geo["no_wb"], geo["manual"]
    white_box = (tuple(geo["white"])
                 if (geo.get("white") and not no_wb and not args.relative) else None)
    if manual:
        wet_geom = [tuple(b) for b in geo["wet_pads"]]
        dry_geom = ([tuple(b) for b in geo["dry_pads"]]
                    if (strips == 2 and geo.get("dry_pads")) else None)
    else:
        wet_geom = tuple(geo["wet"])
        dry_geom = tuple(geo["dry"]) if (strips == 2 and geo.get("dry")) else None
    if args.relative and dry_geom is None:
        sys.exit("--relative needs dry pads in the geom (strips=2); re-box with --rebox.")
    if args.relative:
        print("[relative] white-balance skipped; judging dry→dip change vs chart neg→level.")

    if not (args.ref and args.ref.exists()):
        sys.exit("--timed needs a parseable --ref color_ref.h (pad names drive the schedule)")
    pads = parse_color_ref(args.ref)
    names = [p[0] for p in pads]
    nn = min(n, len(names))
    sched = [READ_SECONDS.get(names[i], DEFAULT_READ_S) for i in range(nn)]
    timepoints = sorted(set(sched))
    texts = None
    if args.interpret and args.interpret.exists():
        try:
            texts = parse_interpret(args.interpret)
            if len(texts) != len(pads):
                texts = None
        except ValueError:
            texts = None

    print(f"[timed] {args.geom.name}: n={n} manual={manual} strips={strips} no_wb={no_wb}")
    print("[timed] schedule (s after dip): "
          + "  ".join(f"{names[i]}{sched[i]}" for i in range(nn)))
    print(f"[timed] capture timepoints: {timepoints} s")

    os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp")
    os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "8")
    cap = cv2.VideoCapture(args.rtsp, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        sys.exit(f"cannot open {args.rtsp} (board RTSP up? same network? one client only)")
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:  # noqa: BLE001
        pass
    print("[timed] warming up stream (waiting for first decodable frame)...")
    got, tries = 0, 0
    while got < 30 and tries < 600:
        ok, ff = cap.read()
        tries += 1
        if ok and ff is not None:
            got += 1
    if got == 0:
        cap.release()
        sys.exit("stream opened but no decodable frame (board only sent broken H264). "
                 "Power-cycle the board, reconnect WiFi, ensure ONE RTSP client, retry.")
    print(f"[timed] stream live ({got} warmup frames over {tries} reads).")

    def latest():
        f = None
        for _ in range(3):
            ok, ff = cap.read()
            if ok and ff is not None:
                f = ff
        return f

    show = getattr(args, "show", False)
    win = "strip_read (live)"
    if show:
        try:
            cv2.namedWindow(win, cv2.WINDOW_NORMAL)
        except Exception:  # noqa: BLE001
            show = False
            print("[timed] no GUI available; continuing without --show.")

    def preview(frame):
        if not show or frame is None:
            return
        vis = frame.copy()
        draw_overlay(cv2, vis, manual, wet_geom, dry_geom, white_box,
                     n, orient, reverse)
        cv2.imshow(win, vis)
        cv2.waitKey(1)

    if args.autostart:
        print("[timed] autostart: clock starts NOW (first live frame). The strip must "
              "ALREADY be dipped & laid flat under the camera before this point.")
        preview(latest())
        t0 = time.monotonic()
    elif show:
        print("[timed] preview: align the strip so each box sits on its pad. "
              "Press SPACE/ENTER in the window to START the clock (q to abort).")
        t0 = None
        while t0 is None:
            ok, ff = cap.read()
            if ok and ff is not None:
                vis = ff.copy()
                draw_overlay(cv2, vis, manual, wet_geom, dry_geom, white_box,
                             n, orient, reverse)
                cv2.imshow(win, vis)
            k = cv2.waitKey(20) & 0xFF
            if k in (32, 13, 10):  # SPACE / ENTER
                t0 = time.monotonic()
            elif k == ord("q"):
                cap.release()
                cv2.destroyAllWindows()
                sys.exit("aborted at preview (q).")
    else:
        try:
            input("\n>>> Dip strip, blot edge, lay it FLAT under the camera, then press "
                  "ENTER at the MOMENT of dipping... ")
        except EOFError:
            cap.release()
            sys.exit("no interactive stdin; run --timed in a real terminal (or add --autostart)")
        t0 = time.monotonic()

    dry_rows = None
    if dry_geom is not None:
        fr = latest()
        if fr is not None:
            gR, gG, gB, _ = compute_gains(fr, white_box)
            dry_rows, _ = read_zone(fr, manual, dry_geom, n, orient,
                                    gR, gG, gB, fr, (0, 255, 0), reverse)

    wet_rows = [None] * nn
    used_t = [0] * nn
    total_clip = 0
    last_overlay = None
    last_good = None
    STALL_S = 25.0
    for tp in timepoints:
        fr = None
        stall0 = time.monotonic()
        stalled = False
        while True:
            ok, ff = cap.read()
            now = time.monotonic()
            if ok and ff is not None:
                fr, last_good, stall0 = ff, ff, now
                preview(ff)
            elif show:
                cv2.waitKey(1)
            elapsed = now - t0
            if elapsed >= tp:
                if fr is not None:
                    break
                if now - stall0 > STALL_S:   # develop time reached but stream dead
                    stalled = True
                    break
        src = fr if fr is not None else last_good
        due = [i for i in range(nn) if sched[i] == tp]
        if src is None:
            print(f"[t={now - t0:5.1f}s] STALL: no frame for "
                  f"{', '.join(names[i] for i in due)} -> left as NO DATA")
            continue
        gR, gG, gB, _ = compute_gains(src, white_box)
        vis = src.copy()
        rows, clip = read_zone(src, manual, wet_geom, n, orient,
                               gR, gG, gB, vis, (0, 0, 255), reverse)
        total_clip += clip
        for i in due:
            wet_rows[i] = rows[i]
            used_t[i] = tp
        last_overlay = vis
        tag = "  (STALE last-good frame)" if stalled else ""
        print(f"[t={now - t0:5.1f}s] captured -> "
              f"{', '.join(names[i] for i in due)}{tag}")
    cap.release()
    if show:
        try:
            cv2.destroyAllWindows()
        except Exception:  # noqa: BLE001
            pass

    if total_clip:
        print(f"warn: {total_clip} pad-read(s) clipped to 255 after white-balance; "
              "the white card must be the brightest surface (re-shoot if needed).")

    print_report(pads, texts, names, wet_rows, dry_rows, nn, read_secs=used_t,
                 relative=args.relative)

    if last_overlay is not None:
        out = HERE / "strip_read_overlay.jpg"
        cv2.imwrite(str(out), last_overlay)
        print(f"\n[overlay] {out}  (boxes from the LAST timepoint frame)")


# ---- main ----------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--img", type=Path, default=HERE / "strip.jpg")
    ap.add_argument("--url", default=None, help="grab live, e.g. http://192.168.x.x/frame.jpg")
    ap.add_argument("--rtsp", nargs="?", const="rtsp://192.168.1.1:554", default=None,
                    help="grab one frame off the board RTSP. Bare flag = rtsp://192.168.1.1:554")
    ap.add_argument("--n", type=int, default=10, help="pads per strip")
    ap.add_argument("--orient", type=int, default=0, choices=(0, 1),
                    help="0=pads horizontal, 1=vertical")
    ap.add_argument("--strips", type=int, default=2, choices=(1, 2))
    ap.add_argument("--reverse", action="store_true",
                    help="strip seen last-pad-first; reverse pad order")
    ap.add_argument("--no-wb", action="store_true", help="skip the white-card step")
    ap.add_argument("--ref", type=Path, default=REPO / "color_ref.h",
                    help="reference table for CIEDE2000 level matching")
    ap.add_argument("--interpret", type=Path, default=REPO / "interpret.cpp",
                    help="clinical interpretation table (severity + 繁中)")
    ap.add_argument("--geom", type=Path, default=None,
                    help="ROI geometry file. If it exists, reuse the saved boxes (no "
                         "boxing GUI) -- ideal for timed wet reads on a fixed rig. If "
                         "it does not exist, box once and save it here.")
    ap.add_argument("--rebox", action="store_true",
                    help="force the boxing GUI even if --geom exists, then overwrite it")
    ap.add_argument("--manual", action="store_true",
                    help="draw one box PER PAD (n boxes per strip, in pad order) instead "
                         "of one box auto-split into n; best for a fixed rig. Stored in --geom.")
    ap.add_argument("--timed", action="store_true",
                    help="timed live read: needs --rtsp + an existing --geom. Keeps the "
                         "stream open, samples each pad at its develop time, prints once at end.")
    ap.add_argument("--autostart", action="store_true",
                    help="with --timed: start the develop-time clock at the first live frame "
                         "(no ENTER prompt). Dip & place the strip BEFORE launching.")
    ap.add_argument("--show", action="store_true",
                    help="with --timed: open a live window with all boxes overlaid. "
                         "Without --autostart it doubles as an alignment preview "
                         "(SPACE/ENTER starts the clock, q aborts).")
    ap.add_argument("--relative", action="store_true",
                    help="judge by the dry->dip colour CHANGE vs the chart's neg->level "
                         "change (needs strips=2). Each pad self-calibrates on its dry twin, "
                         "so no white card / dark box is needed. White balance is skipped.")
    ap.add_argument("--selftest", action="store_true",
                    help="run numeric self-check (Sharma vectors + parsers), no GUI")
    args = ap.parse_args()

    if args.selftest:
        sys.exit(selftest())

    import cv2

    if args.timed:
        run_timed(args, cv2)
        return

    if args.rtsp:
        img = grab_rtsp(args.rtsp)
    elif args.url:
        img = grab_url(args.url)
    else:
        img = cv2.imread(str(args.img))
    if img is None:
        sys.exit(f"cannot read {args.img}")

    geo = None
    reuse = bool(args.geom and args.geom.exists() and not args.rebox)
    manual = args.manual
    if reuse:
        geo = load_geom(args.geom)
        args.n, args.orient = geo["n"], geo["orient"]
        args.reverse, args.strips, args.no_wb = geo["reverse"], geo["strips"], geo["no_wb"]
        manual = geo["manual"]
        print(f"[geom] reuse {args.geom.name}: n={args.n} orient={args.orient} "
              f"strips={args.strips} reverse={args.reverse} no_wb={args.no_wb} "
              f"manual={manual} (white-balance still recomputed from THIS frame's white box)")

    pad_labels = None
    if not reuse and manual:
        try:
            if args.ref and args.ref.exists():
                pad_labels = [p[0] for p in parse_color_ref(args.ref)]
        except ValueError:
            pad_labels = None
        if not pad_labels or len(pad_labels) < args.n:
            pad_labels = [str(i + 1) for i in range(args.n)]

    vis = img.copy()
    white_box = None
    if args.relative:
        print("[relative] white-balance skipped; each pad self-calibrates on its dry twin "
              "(dry→dip change vs chart neg→level change).")
    if not args.no_wb and not args.relative:
        if reuse:
            white_box = tuple(geo["white"]) if geo.get("white") else None
            if white_box is None:
                sys.exit(f"{args.geom.name} has no white box; re-box with --rebox or add --no-wb")
        else:
            white_box = box("Box the WHITE paper (between the strips), then ENTER", img)
    gR, gG, gB, info = compute_gains(img, white_box)
    if info:
        print(info)
        wx, wy, ww, wh = white_box
        cv2.rectangle(vis, (wx, wy), (wx + ww, wy + wh), (255, 255, 255), 2)

    dry_geom = None
    dry_rows = None
    dclip = 0
    if args.strips == 2:
        if reuse:
            if manual:
                dry_geom = ([tuple(b) for b in geo["dry_pads"]] if geo.get("dry_pads") else None)
            else:
                dry_geom = tuple(geo["dry"]) if geo.get("dry") else None
            if dry_geom is None:
                sys.exit(f"{args.geom.name} is strips=2 but has no dry boxes; re-box with --rebox")
        elif manual:
            print(f"Draw {args.n} DRY (control) pad boxes, one window per pad "
                  "(ENTER/SPACE to confirm each).")
            dry_geom = boxes_multi("DRY (control)", img, args.n, pad_labels)
        else:
            dry_geom = box("Box the DRY (top, original) strip pad row, then ENTER", img)
        dry_rows, dclip = read_zone(img, manual, dry_geom, args.n, args.orient,
                                    gR, gG, gB, vis, (0, 255, 0), args.reverse)

    if reuse:
        wet_geom = [tuple(b) for b in geo["wet_pads"]] if manual else tuple(geo["wet"])
    elif manual:
        print(f"Draw {args.n} READING (dipped) pad boxes, one window per pad "
              "(ENTER/SPACE to confirm each).")
        wet_geom = boxes_multi("READING (dipped)", img, args.n, pad_labels)
    else:
        prompt = ("Box the READING (bottom, dipped) strip pad row, then ENTER"
                  if args.strips == 2 else "Box the strip pad row to read, then ENTER")
        wet_geom = box(prompt, img)
    wet_rows, wclip = read_zone(img, manual, wet_geom, args.n, args.orient,
                                gR, gG, gB, vis, (0, 0, 255), args.reverse)

    if args.geom and not reuse:
        if manual:
            save_geom(args.geom, n=args.n, orient=args.orient, reverse=args.reverse,
                      strips=args.strips, no_wb=args.no_wb, manual=True, white=white_box,
                      dry_pads=dry_geom, wet_pads=wet_geom)
        else:
            save_geom(args.geom, n=args.n, orient=args.orient, reverse=args.reverse,
                      strips=args.strips, no_wb=args.no_wb, manual=False, white=white_box,
                      dry=dry_geom, wet=wet_geom)
        print(f"[geom] saved boxes to {args.geom}  ->  reuse next time with: "
              f"--geom {args.geom.name}"
              + ("  (or add --timed for the timed run)" if args.rtsp else ""))

    if not args.no_wb and (wclip or dclip):
        print(f"warn: {wclip + dclip} pad(s) clipped to 255 after white-balance; the "
              "white card must be the BRIGHTEST surface in frame (re-shoot if a near-"
              "white pad collapses onto the wrong level).")

    # reference + interpret tables (optional)
    pads = None
    if args.ref and args.ref.exists():
        try:
            pads = parse_color_ref(args.ref)
        except ValueError as e:
            print(f"warn: could not parse {args.ref.name}: {e}")
        if pads and not args.no_wb:
            prov = args.ref.read_text(encoding="utf-8", errors="ignore")[:800]
            if ("pdf_ref" in prov) or ("extract_chart_colors" in prov) or ("(no-wb)" in prov):
                print(f"warn: {args.ref.name} is NOT white-normalised (ideal-sRGB / no-wb "
                      "provenance); its brightness scale won't match this reader. Rebuild "
                      "with 'python calibrate.py ...' under the deployment lighting.")
    texts = None
    if pads and args.interpret and args.interpret.exists():
        try:
            texts = parse_interpret(args.interpret)
            if len(texts) != len(pads):
                print("warn: interpret pad count != ref pad count; skipping interpret")
                texts = None
        except ValueError as e:
            print(f"warn: could not parse {args.interpret.name}: {e}")

    if args.relative and dry_rows is None:
        sys.exit("--relative needs a dry (control) strip: run with strips=2 / a rig.json "
                 "that has dry_pads.")
    names = [p[0] for p in pads] if pads else [str(i) for i in range(args.n)]
    print_report(pads, texts, names, wet_rows, dry_rows, args.n, relative=args.relative)

    out = HERE / "strip_read_overlay.jpg"
    cv2.imwrite(str(out), vis)
    print(f"\n[overlay] {out}")
    cv2.imshow("strip read (any key to close)", vis)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
