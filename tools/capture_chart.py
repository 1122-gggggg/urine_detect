"""
Interactive capture + per-swatch boxing -> color_ref.h.

Open a live view of the camera (AMB82 over --url, a webcam via --device, or a
still --img), press ENTER to freeze a frame, then box the WHITE swatch and each
colour swatch in order. Every swatch is sampled in the SAME Lab space +
WHITE_TARGET as strip_read.py / the firmware (single source of truth). All boxes
are saved to a geometry JSON so you can reload, re-emit, or re-box single cells
later ("慢慢校正") without re-shooting.

Usage:
    # live from the AMB82, all 10 pads in one frame
    python capture_chart.py --url http://192.168.x.x/frame.jpg

    # webcam, split into two captures (re-frame + ENTER between them)
    python capture_chart.py --device 0 \
        --pads LEU,NIT,URO,PRO,pH \
        --pads BLD,SG,KET,BIL,GLU

    # use an existing still
    python capture_chart.py --img shot.jpg

    # reload saved boxes and re-emit (no GUI)
    python capture_chart.py --geom chart.geom.json
    # reload but re-box a few cells
    python capture_chart.py --geom chart.geom.json --rebox pH:7.0,LEU:Neg

    python capture_chart.py --selftest

Requires: pip install opencv-python numpy
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

from strip_read import WHITE_TARGET
from calibrate import (PAD_LEVEL_LABELS, PAD_ORDER, CANONICAL_OUT,
                       emit_header, _ascii)

HERE = Path(__file__).resolve().parent
DEFAULT_GEOM = HERE / "chart.geom.json"


# ---- camera source -------------------------------------------------------

def make_grabber(args):
    import cv2
    if args.img:
        frame = cv2.imread(str(args.img))
        if frame is None:
            sys.exit(f"cannot read {args.img}")
        return "static", lambda: frame.copy()
    if args.device is not None:
        cap = cv2.VideoCapture(args.device)
        if not cap.isOpened():
            sys.exit(f"cannot open device {args.device}")

        def grab():
            ok, f = cap.read()
            return f if ok else None
        return f"device{args.device}", grab
    if args.rtsp:
        os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS",
                              "rtsp_transport;tcp")
        os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "8")  # fatal: hide H264 startup PPS spam
        cap = cv2.VideoCapture(args.rtsp, cv2.CAP_FFMPEG)
        if not cap.isOpened():
            sys.exit(f"cannot open {args.rtsp} (board RTSP up? same network?)")
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:  # noqa: BLE001 - not all backends honor it
            pass

        def grab():
            ok, f = cap.read()
            return f if ok else None
        return "rtsp", grab
    if args.url:
        import urllib.request

        def grab():
            try:
                sep = "&" if "?" in args.url else "?"
                req = urllib.request.Request(
                    f"{args.url}{sep}t={int(time.time() * 1000)}",
                    headers={"Connection": "close", "Cache-Control": "no-cache"})
                with urllib.request.urlopen(req, timeout=3) as r:
                    data = r.read()
                return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            except Exception:  # noqa: BLE001 - live grab, just retry next loop
                return None
        return "url", grab
    sys.exit("need a source: --url, --device, or --img (or --geom to reload)")


def draw_guides(disp):
    import cv2
    h, w = disp.shape[:2]
    g = (0, 255, 0)
    cv2.line(disp, (w // 2, 0), (w // 2, h), g, 1)
    cv2.line(disp, (0, h // 2), (w, h // 2), g, 1)
    for f in (1 / 3, 2 / 3):
        cv2.line(disp, (int(w * f), 0), (int(w * f), h), (60, 160, 60), 1)
        cv2.line(disp, (0, int(h * f)), (w, int(h * f)), (60, 160, 60), 1)
    cv2.rectangle(disp, (int(w * 0.05), int(h * 0.05)),
                  (int(w * 0.95), int(h * 0.95)), g, 1)


def run_preview(args):
    import cv2
    kind, grab = make_grabber(args)
    if kind == "static":
        sys.exit("--preview needs a live source (--rtsp / --url / --device)")
    title = "preview  ESC=quit"
    while True:
        f = grab()
        if f is not None:
            disp = f.copy()
            draw_guides(disp)
            cv2.putText(disp, f"{disp.shape[1]}x{disp.shape[0]}  ESC=quit",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        else:
            disp = np.zeros((480, 640, 3), np.uint8)
            cv2.putText(disp, "waiting for frame...", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.imshow(title, disp)
        if (cv2.waitKey(30) & 0xFF) == 27:
            cv2.destroyAllWindows()
            return


def live_capture(kind, grab, title):
    import cv2
    if kind == "static":
        return grab()
    last = None
    while True:
        f = grab()
        if f is not None:
            last = f
        disp = last.copy() if last is not None else np.zeros((480, 640, 3), np.uint8)
        if last is not None:
            draw_guides(disp)
        msg = "ENTER=capture  ESC=quit" if last is not None else "waiting for frame..."
        cv2.putText(disp, msg, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow(title, disp)
        k = cv2.waitKey(30) & 0xFF
        if k in (13, 10) and last is not None:
            cv2.destroyWindow(title)
            return last
        if k == 27:
            cv2.destroyWindow(title)
            sys.exit("aborted")


# ---- boxing + sampling ---------------------------------------------------

def box_region(frame, guide, prompt):
    import cv2
    b = cv2.selectROI(prompt, guide, showCrosshair=True, fromCenter=False)
    cv2.destroyWindow(prompt)
    if b[2] == 0 or b[3] == 0:
        return None
    return (int(b[0]), int(b[1]), int(b[2]), int(b[3]))


def box_region_required(frame, guide, prompt):
    """An empty box re-asks the SAME cell (one accidental ENTER must not abort a
    56-box session). Two empties in a row = intentional abort."""
    empties = 0
    while True:
        b = box_region(frame, guide, prompt)
        if b is not None:
            return b
        empties += 1
        if empties >= 2:
            sys.exit("aborted: empty box twice in a row")
        print("  empty selection -- re-asking this cell "
              "(DRAG a rectangle, then ENTER; empty again = abort)")


def draw_box(img, box, label, color):
    import cv2
    x, y, w, h = box
    cv2.rectangle(img, (x, y), (x + w, y + h), color, 2)
    cv2.putText(img, _ascii(label), (x, max(11, y - 4)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1, cv2.LINE_AA)


def white_gains(frame, box):
    x, y, w, h = box
    m = frame[max(0, y):y + h, max(0, x):x + w].reshape(-1, 3).mean(axis=0)  # B,G,R
    r, g, b = float(m[2]), float(m[1]), float(m[0])
    if min(r, g, b) < 1.0:
        sys.exit("white swatch too dark to balance")
    return WHITE_TARGET / r, WHITE_TARGET / g, WHITE_TARGET / b


def sample_box(frame, box, gR, gG, gB, shrink=0.6):
    """Masked median over the central `shrink` of the box -> wb (r,g,b) + clip."""
    x, y, w, h = box
    mx, my = int(w * (1 - shrink) / 2), int(h * (1 - shrink) / 2)
    x0, y0 = max(0, x + mx), max(0, y + my)
    x1, y1 = x + w - mx, y + h - my
    patch = frame[y0:y1, x0:x1].reshape(-1, 3)
    if patch.size == 0:
        return 0.0, 0.0, 0.0, False
    med = np.median(patch, axis=0)  # B,G,R
    rr, gg, bb = float(med[2]) * gR, float(med[1]) * gG, float(med[0]) * gB
    clip = rr > 255.5 or gg > 255.5 or bb > 255.5
    return min(255.0, rr), min(255.0, gg), min(255.0, bb), clip


# ---- coverage guard ------------------------------------------------------

def check_coverage(covered, allow_partial) -> None:
    missing = [p for p in PAD_ORDER if p not in covered]
    if missing:
        msg = f"pads not covered: {', '.join(missing)}"
        if not allow_partial:
            sys.exit(f"{msg}\nRefusing to emit a partial color_ref.h: the firmware "
                     "indexes PAD_REFS positionally against the ROIs, so a gap silently "
                     "misaligns pads. Box all 10 pads, or --allow-partial with a "
                     "non-canonical --out.")
        print(f"warning (--allow-partial): {msg}; N_PADS_REF will be < 10")


def resolve_capture_pads(args) -> list[list[str]]:
    if not args.pads:
        return [list(PAD_ORDER)]
    out = []
    for csv in args.pads:
        pads = [p.strip() for p in csv.split(",") if p.strip()]
        for p in pads:
            if p not in PAD_LEVEL_LABELS:
                sys.exit(f"unknown pad '{p}' (known: {', '.join(PAD_ORDER)})")
        out.append(pads)
    seen = [p for ps in out for p in ps]
    dup = {p for p in seen if seen.count(p) > 1}
    if dup:
        sys.exit(f"pad(s) listed in more than one --pads: {', '.join(sorted(dup))}")
    return out


def parse_rebox(spec) -> set:
    if not spec:
        return set()
    out = set()
    for item in spec.split(","):
        item = item.strip()
        if not item:
            continue
        if ":" not in item:
            sys.exit(f"--rebox item '{item}' must be pad:label")
        pad, label = item.split(":", 1)
        if pad not in PAD_LEVEL_LABELS or label not in PAD_LEVEL_LABELS[pad]:
            sys.exit(f"--rebox unknown cell '{item}'")
        out.add((pad, label))
    return out


# ---- capture + reload flows ----------------------------------------------

def mark_shot(frame, pads, src_label):
    guide = frame.copy()
    white = box_region_required(frame, guide, "Box the WHITE swatch (pure white), ENTER")
    gR, gG, gB = white_gains(frame, white)
    draw_box(guide, white, "WHITE", (255, 255, 255))
    print(f"{src_label}: white->{WHITE_TARGET:.0f} gR={gR:.4f} gG={gG:.4f} gB={gB:.4f}")
    total = sum(len(PAD_LEVEL_LABELS[p]) for p in pads)
    boxes, levels, clip_pads, i = {}, {}, [], 0
    for pad in pads:
        boxes[pad], out_rows, pad_clip = {}, [], False
        for label in PAD_LEVEL_LABELS[pad]:
            i += 1
            b = box_region_required(frame, guide, f"Box {pad}:{label}  ({i}/{total})  ENTER")
            r, g, bb, clip = sample_box(frame, b, gR, gG, gB)
            pad_clip = pad_clip or clip
            boxes[pad][label] = list(b)
            out_rows.append((label, r, g, bb))
            draw_box(guide, b, f"{pad}:{label}", (0, 165, 255) if clip else (0, 0, 255))
            print(f"  {pad:5s} {label:14s} "
                  f"RGB=({r:5.1f},{g:5.1f},{bb:5.1f}){'  CLIP' if clip else ''}")
        if pad_clip:
            clip_pads.append(pad)
        levels[pad] = out_rows
    return {"white": list(white), "pads_order": pads, "boxes": boxes}, levels, guide, clip_pads


def run_capture(args) -> None:
    import cv2
    kind, grab = make_grabber(args)
    shot_pads = resolve_capture_pads(args)
    geom_path = args.geom or DEFAULT_GEOM
    geom = {"white_target": WHITE_TARGET, "source": kind, "shots": []}
    levels_by_pad, covered = {}, set()
    for si, pads in enumerate(shot_pads):
        frame = live_capture(kind, grab,
                             f"capture {si + 1}/{len(shot_pads)}: {','.join(pads)}")
        cap_path = geom_path.with_name(f"{geom_path.stem}_cap{si}.png")
        cv2.imwrite(str(cap_path), frame)
        shot_geom, levels, guide, clip_pads = mark_shot(frame, pads, cap_path.name)
        shot_geom["image"] = cap_path.name
        geom["shots"].append(shot_geom)
        levels_by_pad.update(levels)
        covered.update(pads)
        ov = geom_path.with_name(f"{geom_path.stem}_overlay{si}.png")
        cv2.imwrite(str(ov), guide)
        print(f"[overlay] {ov}")
        if clip_pads:
            print(f"warn: clipped on {', '.join(clip_pads)} (orange boxes); make the "
                  "white swatch the brightest surface and re-shoot.")
    check_coverage(covered, args.allow_partial)
    geom_path.write_text(json.dumps(geom, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"saved geometry {geom_path}")
    emit_header(args.out, levels_by_pad,
                f"capture ({kind}); white-balanced; geom={geom_path.name}")


def run_reload(args) -> None:
    import cv2
    geom = json.loads(args.geom.read_text(encoding="utf-8"))
    rebox = parse_rebox(args.rebox)
    levels_by_pad, covered, changed = {}, set(), False
    for si, shot in enumerate(geom["shots"]):
        frame = cv2.imread(str(args.geom.with_name(shot["image"])))
        if frame is None:
            sys.exit(f"cannot read saved capture {shot['image']}")
        gR, gG, gB = white_gains(frame, tuple(shot["white"]))
        guide = frame.copy()
        draw_box(guide, tuple(shot["white"]), "WHITE", (255, 255, 255))
        clip_pads = []
        for pad in shot["pads_order"]:
            out_rows, pad_clip = [], False
            for label in PAD_LEVEL_LABELS[pad]:
                b = tuple(shot["boxes"][pad][label])
                if (pad, label) in rebox:
                    nb = box_region(frame, guide, f"RE-box {pad}:{label}  ENTER")
                    if nb:
                        b = nb
                        shot["boxes"][pad][label] = list(nb)
                        changed = True
                r, g, bb, clip = sample_box(frame, b, gR, gG, gB)
                pad_clip = pad_clip or clip
                out_rows.append((label, r, g, bb))
                draw_box(guide, b, f"{pad}:{label}", (0, 165, 255) if clip else (0, 0, 255))
            if pad_clip:
                clip_pads.append(pad)
            levels_by_pad[pad] = out_rows
            covered.add(pad)
        ov = args.geom.with_name(f"{args.geom.stem}_overlay{si}.png")
        cv2.imwrite(str(ov), guide)
        print(f"[overlay] {ov}")
        if clip_pads:
            print(f"warn: clipped on {', '.join(clip_pads)}")
    check_coverage(covered, args.allow_partial)
    if changed:
        args.geom.write_text(json.dumps(geom, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"updated geometry {args.geom}")
    emit_header(args.out, levels_by_pad,
                f"capture reload; white-balanced; geom={args.geom.name}")


# ---- selftest (no GUI) ---------------------------------------------------

def selftest() -> int:
    import tempfile
    import strip_read
    fails = 0

    # synthetic frame: white block = WHITE_TARGET (gains -> 1.0), one box per cell.
    cell = 40
    cols = max(len(v) for v in PAD_LEVEL_LABELS.values())
    rows = len(PAD_ORDER)
    frame = np.zeros(((rows + 1) * cell, (cols + 1) * cell, 3), dtype=np.uint8)
    white_box = (0, 0, cell, cell)
    frame[0:cell, 0:cell] = (int(WHITE_TARGET),) * 3
    boxes, planted = {}, {}
    for r, pad in enumerate(PAD_ORDER):
        boxes[pad] = {}
        for c, label in enumerate(PAD_LEVEL_LABELS[pad]):
            rr = (40 + 23 * r) % 200 + 20
            gg = (60 + 31 * c) % 200 + 20
            bb = (90 + 17 * (r + c)) % 200 + 20
            planted[(pad, label)] = (rr, gg, bb)
            x, y = (c + 1) * cell, (r + 1) * cell
            frame[y:y + cell, x:x + cell] = (bb, gg, rr)
            boxes[pad][label] = [x, y, cell, cell]

    gR, gG, gB = white_gains(frame, white_box)
    if abs(gR - 1.0) > 1e-6 or abs(gG - 1.0) > 1e-6 or abs(gB - 1.0) > 1e-6:
        fails += 1
        print(f"FAIL white gains not unity: {gR},{gG},{gB}")

    levels_by_pad = {}
    for pad in PAD_ORDER:
        out_rows = []
        for label in PAD_LEVEL_LABELS[pad]:
            r, g, b, clip = sample_box(frame, tuple(boxes[pad][label]), gR, gG, gB)
            pr, pg, pb = planted[(pad, label)]
            if abs(r - pr) > 1.5 or abs(g - pg) > 1.5 or abs(b - pb) > 1.5:
                fails += 1
                print(f"FAIL sample {pad}/{label}: ({r},{g},{b}) != ({pr},{pg},{pb})")
            out_rows.append((label, r, g, b))
        levels_by_pad[pad] = out_rows

    # geom JSON round-trip
    geom = {"white_target": WHITE_TARGET, "source": "selftest",
            "shots": [{"image": "x.png", "white": list(white_box),
                       "pads_order": list(PAD_ORDER), "boxes": boxes}]}
    with tempfile.TemporaryDirectory() as td:
        gp = Path(td) / "g.json"
        gp.write_text(json.dumps(geom, ensure_ascii=False), encoding="utf-8")
        back = json.loads(gp.read_text(encoding="utf-8"))
        if back["shots"][0]["boxes"]["pH"]["7.0"] != boxes["pH"]["7.0"]:
            fails += 1
            print("FAIL geom json round-trip")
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
            for idx, (lbl, L, a, b) in enumerate(levels):
                mi, _, md, _ = strip_read.match_level(levels, (L, a, b))
                if mi != idx or md > 1e-3:
                    fails += 1
                    print(f"FAIL self-match {order_pad}/{lbl}: idx {mi} dE {md:.3f}")

    # coverage guard rejects partial
    try:
        check_coverage({"LEU", "NIT"}, allow_partial=False)
        fails += 1
        print("FAIL check_coverage should reject partial")
    except SystemExit:
        pass

    print(f"selftest: {'OK' if fails == 0 else str(fails) + ' FAILURES'}")
    return 1 if fails else 0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rtsp", nargs="?", const="rtsp://192.168.1.1:554", default=None,
                    help="RTSP stream (preferred). Bare flag = rtsp://192.168.1.1:554")
    ap.add_argument("--url", default=None, help="live JPEG endpoint, e.g. http://192.168.x.x/frame.jpg")
    ap.add_argument("--device", type=int, default=None, help="webcam index")
    ap.add_argument("--img", type=Path, default=None, help="use an existing still")
    ap.add_argument("--pads", action="append", default=[],
                    help="comma pad list = one capture; repeat to split across shots")
    ap.add_argument("--geom", type=Path, default=None,
                    help="save path (capture) or load path (reload when no source given)")
    ap.add_argument("--rebox", default=None, help="reload: re-box cells, e.g. pH:7.0,LEU:Neg")
    ap.add_argument("--allow-partial", action="store_true")
    ap.add_argument("--out", type=Path, default=CANONICAL_OUT)
    ap.add_argument("--preview", action="store_true", help="just show the live view to align the lens")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()

    if args.selftest:
        sys.exit(selftest())
    if args.preview:
        run_preview(args)
        return
    if args.allow_partial and args.out.resolve() == CANONICAL_OUT.resolve():
        sys.exit("--allow-partial must not overwrite the canonical color_ref.h; "
                 "pass an explicit --out.")
    has_source = bool(args.rtsp or args.url or args.device is not None or args.img)
    if has_source:
        run_capture(args)
    elif args.geom and args.geom.exists():
        run_reload(args)
    else:
        sys.exit("give a source (--rtsp/--url/--device/--img) to capture, or --geom <file> to reload")


if __name__ == "__main__":
    main()
