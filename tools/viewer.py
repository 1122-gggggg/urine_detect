"""RTSP live view + PC-side color scan for the AMB82-Mini urine reader.

The board streams H264 over RTSP (ch0) with the 10 ROI boxes drawn on as an OSD
overlay, so you can aim the strip. Press ENTER in this window to trigger ONE
scan: the current RTSP frame is sampled locally, matched against color_ref.h,
and the per-pad report prints to the console with full 繁中 text.

    python viewer.py                       # rtsp://172.20.10.7:554 + COM7
    python viewer.py --ip 172.20.10.7 --port COM7
    python viewer.py --board-serial        # additionally forward scan commands

Hotkeys:  ENTER = scan   s = save frame   q / ESC = quit

Notes:
  * PC-side scan does not require COM7.
  * pip install opencv-python numpy pillow pyserial
"""
from __future__ import annotations

import argparse
import math
import os
import re
import sys
import threading
import time
from pathlib import Path

# Force TCP transport: phone-hotspot UDP drops H264 NALUs and cv2 shows green
# smear / fails to decode. Must be set before cv2 imports ffmpeg.
os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp")

try:
    import cv2  # noqa: E402
    import numpy as np  # noqa: E402
except ImportError:
    sys.exit("opencv/numpy not installed. Run: pip install opencv-python numpy")

try:
    from PIL import Image, ImageDraw, ImageFont  # type: ignore
except ImportError:
    Image = ImageDraw = ImageFont = None

sys.path.insert(0, str(Path(__file__).resolve().parent))
from capture_jpeg import _parse_roi_defines, _pad_names  # reuse roi_config parse

ROOT = Path(__file__).resolve().parent.parent
FRAME_W = 640
FRAME_H = 480


def _load_font(size: int):
    if ImageFont is None:
        return None
    for path in (
        r"C:\Windows\Fonts\msjh.ttc",
        r"C:\Windows\Fonts\mingliu.ttc",
        r"C:\Windows\Fonts\NotoSansCJK-Regular.ttc",
    ):
        try:
            return ImageFont.truetype(path, size)
        except Exception:
            pass
    return ImageFont.load_default()


FONT_SMALL = _load_font(15)
FONT_MED = _load_font(17)


def _parse_color_refs() -> dict[str, list[dict]]:
    text = (ROOT / "color_ref.h").read_text(encoding="utf-8", errors="ignore")
    refs: dict[str, list[dict]] = {}
    for name, body in re.findall(r"static const LevelRef\s+(\w+)_LV\[\]\s*=\s*\{(.*?)\};", text, re.S):
        rows = []
        for m in re.finditer(
            r'\{\s*"([^"]+)"\s*,\s*([-+]?\d+(?:\.\d+)?)f\s*,\s*'
            r'([-+]?\d+(?:\.\d+)?)f\s*,\s*([-+]?\d+(?:\.\d+)?)f\s*\}',
            body,
        ):
            rows.append({
                "label": m.group(1),
                "lab": (float(m.group(2)), float(m.group(3)), float(m.group(4))),
            })
        refs[name] = rows
    return refs


def _parse_interpret() -> dict[str, list[dict]]:
    text = (ROOT / "interpret.cpp").read_text(encoding="utf-8", errors="ignore")
    out: dict[str, list[dict]] = {}
    for name, body in re.findall(r"static const LevelText\s+(\w+)_TXT\[\]\s*=\s*\{(.*?)\};", text, re.S):
        rows = []
        for m in re.finditer(r'\{\s*(SEV_\w+)\s*,\s*"([^"]*)"\s*,\s*"([^"]*)"\s*\}', body):
            rows.append({"severity": m.group(1), "text": m.group(2), "cause": m.group(3)})
        out[name] = rows
    return out


def _parse_ccm() -> tuple[bool, list[list[float]]]:
    path = ROOT / "color_cal.h"
    if not path.exists():
        return False, []
    text = path.read_text(encoding="utf-8", errors="ignore")
    enabled = bool(re.search(r"#define\s+CCM_ENABLE\s+1", text))
    m = re.search(r"static const float CCM\[3\]\[4\]\s*=\s*\{(.*?)\};", text, re.S)
    if not m:
        return False, []
    nums = [float(x.rstrip("f")) for x in re.findall(r"[-+]?\d+(?:\.\d+)?f?", m.group(1))]
    if len(nums) < 12:
        return False, []
    return enabled, [nums[0:4], nums[4:8], nums[8:12]]


REFS = _parse_color_refs()
INTERPRET = _parse_interpret()
CCM_ENABLED, CCM = _parse_ccm()


def _clamp255(v: float) -> float:
    return max(0.0, min(255.0, v))


def _correct_rgb(r: float, g: float, b: float) -> tuple[float, float, float]:
    if not CCM_ENABLED:
        return r, g, b
    rc = _clamp255(CCM[0][0] * r + CCM[0][1] * g + CCM[0][2] * b + CCM[0][3])
    gc = _clamp255(CCM[1][0] * r + CCM[1][1] * g + CCM[1][2] * b + CCM[1][3])
    bc = _clamp255(CCM[2][0] * r + CCM[2][1] * g + CCM[2][2] * b + CCM[2][3])
    return rc, gc, bc


def _srgb_to_linear(c: float) -> float:
    c /= 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def _f_lab(t: float) -> float:
    return t ** (1.0 / 3.0) if t > 0.008856 else 7.787 * t + 16.0 / 116.0


def _rgb_to_lab(r: float, g: float, b: float) -> tuple[float, float, float]:
    rl, gl, bl = _srgb_to_linear(r), _srgb_to_linear(g), _srgb_to_linear(b)
    x = (rl * 0.4124564 + gl * 0.3575761 + bl * 0.1804375) / 0.95047
    y = (rl * 0.2126729 + gl * 0.7151522 + bl * 0.0721750)
    z = (rl * 0.0193339 + gl * 0.1191920 + bl * 0.9503041) / 1.08883
    fx, fy, fz = _f_lab(x), _f_lab(y), _f_lab(z)
    return 116.0 * fy - 16.0, 500.0 * (fx - fy), 200.0 * (fy - fz)


def _delta_e2000(x: tuple[float, float, float], y: tuple[float, float, float]) -> float:
    l1, a1, b1 = x
    l2, a2, b2 = y
    c1 = math.hypot(a1, b1)
    c2 = math.hypot(a2, b2)
    cbar = 0.5 * (c1 + c2)
    g = 0.5 * (1.0 - math.sqrt((cbar ** 7) / (cbar ** 7 + 25.0 ** 7)))
    a1p, a2p = (1.0 + g) * a1, (1.0 + g) * a2
    c1p, c2p = math.hypot(a1p, b1), math.hypot(a2p, b2)

    def hue(ap: float, bp: float) -> float:
        if ap == 0.0 and bp == 0.0:
            return 0.0
        h = math.degrees(math.atan2(bp, ap))
        return h + 360.0 if h < 0.0 else h

    h1p, h2p = hue(a1p, b1), hue(a2p, b2)
    dlp = l2 - l1
    dcp = c2p - c1p
    if c1p * c2p == 0.0:
        dhp = 0.0
    else:
        diff = h2p - h1p
        dhp = diff - 360.0 if diff > 180.0 else diff + 360.0 if diff < -180.0 else diff
    dhp_term = 2.0 * math.sqrt(c1p * c2p) * math.sin(math.radians(dhp * 0.5))
    lbarp = 0.5 * (l1 + l2)
    cbarp = 0.5 * (c1p + c2p)
    if c1p * c2p == 0.0:
        hbarp = h1p + h2p
    else:
        hsum = h1p + h2p
        hbarp = 0.5 * hsum if abs(h1p - h2p) <= 180.0 else 0.5 * (hsum + 360.0 if hsum < 360.0 else hsum - 360.0)
    t = (1.0 - 0.17 * math.cos(math.radians(hbarp - 30.0))
         + 0.24 * math.cos(math.radians(2.0 * hbarp))
         + 0.32 * math.cos(math.radians(3.0 * hbarp + 6.0))
         - 0.20 * math.cos(math.radians(4.0 * hbarp - 63.0)))
    dtheta = 30.0 * math.exp(-((hbarp - 275.0) / 25.0) ** 2)
    rc = 2.0 * math.sqrt((cbarp ** 7) / (cbarp ** 7 + 25.0 ** 7))
    sl = 1.0 + (0.015 * (lbarp - 50.0) ** 2) / math.sqrt(20.0 + (lbarp - 50.0) ** 2)
    sc = 1.0 + 0.045 * cbarp
    sh = 1.0 + 0.015 * cbarp * t
    rt = -math.sin(math.radians(2.0 * dtheta)) * rc
    tl, tc, th = dlp / sl, dcp / sc, dhp_term / sh
    return math.sqrt(tl * tl + tc * tc + th * th + rt * tc * th)


def _scale_roi(roi: tuple[int, int, int, int], frame_shape) -> tuple[int, int, int, int]:
    h, w = frame_shape[:2]
    sx, sy = w / FRAME_W, h / FRAME_H
    x0, y0, x1, y1 = roi
    x0, x1 = int(round(x0 * sx)), int(round(x1 * sx))
    y0, y1 = int(round(y0 * sy)), int(round(y1 * sy))
    iw = max(2, int((x1 - x0) * 0.25))
    ih = max(2, int((y1 - y0) * 0.25))
    x0, x1 = max(0, x0 + iw), min(w, x1 - iw)
    y0, y1 = max(0, y0 + ih), min(h, y1 - ih)
    return x0, y0, x1, y1


def _match_pad(pad: str, lab: tuple[float, float, float]) -> tuple[int, str, float, float]:
    key = pad.upper()
    refs = REFS.get(key, [])
    best = (-1, "?", 1e9, 1e9)
    for i, ref in enumerate(refs):
        d = _delta_e2000(lab, ref["lab"])
        if d < best[2]:
            best = (i, ref["label"], d, best[2])
        elif d < best[3]:
            best = (best[0], best[1], best[2], d)
    return best


def analyze_frame(frame, rois, names) -> list[dict]:
    results = []
    for i, roi in enumerate(rois or []):
        name = names[i] if i < len(names) else str(i)
        x0, y0, x1, y1 = _scale_roi(roi, frame.shape)
        crop = frame[y0:y1, x0:x1]
        if crop.size == 0:
            continue
        b, g, r = [float(v) for v in crop.reshape(-1, 3).mean(axis=0)]
        rc, gc, bc = _correct_rgb(r, g, b)
        lab = _rgb_to_lab(rc, gc, bc)
        level_idx, level, de, runner = _match_pad(name, lab)
        rows = INTERPRET.get(name.upper(), [])
        info = rows[level_idx] if 0 <= level_idx < len(rows) else {"severity": "SEV_UNKNOWN", "text": "無法判讀", "cause": "-"}
        results.append({
            "name": name,
            "level": level,
            "rgb": (int(round(r)), int(round(g)), int(round(b))),
            "delta_e": de,
            "gap": runner - de if runner < 1e8 else 0.0,
            "severity": info["severity"].replace("SEV_", ""),
            "text": info["text"],
            "cause": info["cause"],
            "roi": (x0, y0, x1, y1),
        })
    return results


def print_scan_results(results: list[dict]) -> None:
    print("=== pc scan ===", flush=True)
    for r in results:
        rr, gg, bb = r["rgb"]
        print(
            f"[{r['name']}] RGB=({rr},{gg},{bb}) -> {r['level']} "
            f"(dE={r['delta_e']:.1f}, gap={r['gap']:.1f}) {r['text']} / 病因：{r['cause']}",
            flush=True,
        )
    print("SCAN_RESULT|" + "|".join(f"{r['name']}={r['level']}" for r in results), flush=True)


def _draw_text_panel(frame, lines: list[str]) -> None:
    if Image is None or ImageDraw is None:
        y = 18
        for line in lines:
            cv2.putText(frame, line.encode("ascii", "ignore").decode(), (8, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(frame, line.encode("ascii", "ignore").decode(), (8, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 0), 1, cv2.LINE_AA)
            y += 18
        return
    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    img = Image.fromarray(rgb)
    draw = ImageDraw.Draw(img)
    x, y = 8, 8
    for line in lines:
        draw.text((x, y), line, font=FONT_SMALL, fill=(0, 0, 0), stroke_width=3, stroke_fill=(0, 0, 0))
        draw.text((x, y), line, font=FONT_SMALL, fill=(255, 255, 80))
        y += 20
    frame[:] = cv2.cvtColor(np.array(img), cv2.COLOR_RGB2BGR)


def serial_worker(port: str, baud: int, state: dict, stop_evt: threading.Event) -> None:
    try:
        import serial
    except ImportError:
        print("[serial] pyserial not installed; running video-only")
        return
    try:
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = baud
        ser.timeout = 0.2
        ser.rtscts = False
        ser.dsrdtr = False
        ser.open()
        ser.setDTR(False)
        ser.setRTS(False)
    except Exception as e:  # noqa: BLE001
        print(f"[serial] cannot open {port}: {e} (Serial Monitor still open?)")
        return
    print(f"[serial] {port} @ {baud} -- ENTER triggers a scan")
    with ser:
        time.sleep(1.5)
        ser.reset_input_buffer()
        buf = b""
        while not stop_evt.is_set():
            command = state.pop("command", None)
            if state.get("trigger") or command:
                state["trigger"] = False
                payload = command if command is not None else b"\r\n"
                print(f"[serial] sending {payload!r} to board")
                ser.write(payload)
                ser.flush()
                with state["lock"]:
                    state["status"] = "scanning..."
            chunk = ser.read(256)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").rstrip("\r")
                if line:
                    _handle_line(line, state)


def _handle_line(line: str, state: dict) -> None:
    if "ch = 0 sf:" in line:
        return
    print(line)
    if line.startswith("SCAN_RESULT"):
        pairs = []
        for tok in line.split("|")[1:]:
            if "=" in tok:
                k, v = tok.split("=", 1)
                pairs.append((k, v))
        with state["lock"]:
            state["result"] = pairs
            state["status"] = f"scan done @ {time.strftime('%H:%M:%S')}"


def _draw_overlay(frame, rois, names, state, draw_boxes: bool) -> None:
    if draw_boxes and rois:
        for i, (x0, y0, x1, y1) in enumerate(rois):
            cv2.rectangle(frame, (x0, y0), (x1, y1), (0, 255, 255), 1)
            lab = names[i] if i < len(names) else str(i)
            cv2.putText(frame, lab, (x0, y0 - 2), cv2.FONT_HERSHEY_SIMPLEX,
                        0.35, (0, 255, 255), 1, cv2.LINE_AA)
    with state["lock"]:
        status = state.get("status", "")
        result = list(state.get("result", []))
    lines = [status or "streaming"]
    for r in result:
        if isinstance(r, dict):
            lines.append(f"{r['name']} {r['level']} {r['severity']} {r['text']}")
        else:
            name, level = r
            lines.append(f"{name} {level}")
    _draw_text_panel(frame, lines[:12])


def main() -> None:
    ap = argparse.ArgumentParser(description="AMB82 RTSP viewer + Enter-to-scan")
    ap.add_argument("--ip", default="172.20.10.7", help="board IP on the hotspot")
    ap.add_argument("--rtsp-port", type=int, default=554)
    ap.add_argument("--url", default=None, help="full RTSP URL (overrides --ip)")
    ap.add_argument("--port", default="COM7", help="serial port for the trigger")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--board-serial", action="store_true",
                    help="also open COM port and forward scan commands to board firmware")
    ap.add_argument("--boxes", action="store_true",
                    help="also draw ROI boxes client-side (if OSD missing)")
    ap.add_argument("--out", default="strip.jpg")
    args = ap.parse_args()

    url = args.url or f"rtsp://{args.ip}:{args.rtsp_port}"
    rois = _parse_roi_defines()
    names = _pad_names()

    state: dict = {"lock": threading.Lock(), "status": "streaming",
                   "result": [], "trigger": False}
    stop_evt = threading.Event()
    th = None
    if args.board_serial:
        th = threading.Thread(target=serial_worker,
                              args=(args.port, args.baud, state, stop_evt),
                              daemon=True)
        th.start()

    print(f"[rtsp] opening {url}")
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    wait_start = time.time()
    while not cap.isOpened() and not stop_evt.is_set():
        if time.time() - wait_start > 180:
            stop_evt.set()
            sys.exit(f"cannot open {url} after 180s -- board streaming? same hotspot? IP right?")
        print("[rtsp] not ready; retrying in 5s...")
        cap.release()
        time.sleep(5)
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)

    win = "AMB82 urine reader (ENTER=scan, q=quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    miss = 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                miss += 1
                if miss > 50:
                    print("[rtsp] stream stalled, reopening...")
                    cap.release()
                    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
                    miss = 0
                if cv2.waitKey(20) & 0xFF in (ord("q"), 27):
                    break
                continue
            miss = 0
            _draw_overlay(frame, rois, names, state, args.boxes)
            cv2.imshow(win, frame)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            elif k in (13, 10, ord(" "), ord("t"), ord("T")):
                results = analyze_frame(frame, rois, names)
                print_scan_results(results)
                with state["lock"]:
                    state["result"] = results
                    state["status"] = f"PC scan done @ {time.strftime('%H:%M:%S')}"
                if args.board_serial:
                    state["trigger"] = True
            elif k in (ord("r"), ord("R")):
                if not args.board_serial:
                    print("[serial] --no-serial: cannot send ROI command")
                else:
                    print("[serial] ROI command requested")
                    state["command"] = b"r\r\n"
            elif k == ord("s"):
                cv2.imwrite(args.out, frame)
                print(f"[save] {args.out}")
    finally:
        stop_evt.set()
        cap.release()
        cv2.destroyAllWindows()
        if th:
            th.join(timeout=1.0)


if __name__ == "__main__":
    main()
