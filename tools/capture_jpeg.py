"""
Capture / live-preview the AMB82-Mini camera over Serial or over the network.

Modes:

  Single capture over Serial (default):
      python capture_jpeg.py COM7                   # writes strip.jpg
      python capture_jpeg.py COM7 -o my.jpg

  Live preview over Serial (needs OpenCV):
      python capture_jpeg.py COM7 --preview
        - Opens a window showing the current camera feed (~1 fps @ 115200).
        - Sends 'v' to enter preview mode on connect, 's' to leave on quit.

  Live preview over the network (needs OpenCV) -- board + PC both on the same
  AP/hotspot, board's IP printed over Serial after boot:
      python capture_jpeg.py --url http://192.168.x.x/frame.jpg
        - Polls the firmware JPEG endpoint over WiFi, no USB cable. No port
          argument needed.

  In every preview window:
        - Overlays ROI rectangles parsed from ../roi_config.h in red, so you
          can frame the strip until each pad lines up inside its box.
        - Hotkeys:
            c / SPACE  -> save current frame to --out (default strip.jpg)
            q / ESC    -> quit

Notes:
  * Serial modes: close the Arduino Serial Monitor first or the port is busy.
  * Single-capture needs the sketch firmware with the 'c' command.
  * Serial preview needs the 'v' / 's' commands; network preview needs /frame.jpg.
  * pip install pyserial opencv-python numpy
"""
from __future__ import annotations

import argparse
import base64
import re
import sys
import time
from pathlib import Path

try:
    import serial  # type: ignore[import-untyped]
except ImportError:
    sys.exit("pyserial not installed. Run: pip install pyserial")


_BEGIN_RE = re.compile(rb"---JPEG_BEGIN\s+bytes=(\d+)---")
_END_MARK = b"---JPEG_END---"
_B64_LINE_RE = re.compile(rb"^[A-Za-z0-9+/=]+$")
_ROI_HEADER = Path(__file__).resolve().parent.parent / "roi_config.h"


def _drain(ser: serial.Serial, seconds: float) -> None:
    end = time.time() + seconds
    while time.time() < end:
        ser.read(ser.in_waiting or 1)
        time.sleep(0.02)


def _read_one_jpeg(ser: serial.Serial, timeout_s: float) -> bytes | None:
    """Block until one fenced JPEG arrives on `ser`. Returns raw JPEG bytes
    or None if the deadline hits before a full BEGIN/END block is seen."""
    expected: int | None = None
    b64_chunks: list[bytes] = []
    in_block = False
    deadline = time.time() + timeout_s

    while time.time() < deadline:
        line = ser.readline()
        if not line:
            continue
        line = line.rstrip(b"\r\n")

        if not in_block:
            m = _BEGIN_RE.search(line)
            if m:
                expected = int(m.group(1))
                in_block = True
                deadline = time.time() + timeout_s
            continue

        if _END_MARK in line:
            break

        if _B64_LINE_RE.match(line):
            b64_chunks.append(line)
    else:
        return None

    if expected is None:
        return None

    b64 = b"".join(b64_chunks)
    pad = (-len(b64)) % 4
    if pad:
        b64 += b"=" * pad
    return base64.b64decode(b64, validate=False)


def _parse_roi_defines() -> list[tuple[int, int, int, int]] | None:
    """Parse [STRIP_ORIENTATION, STRIP_AXIS_START, PAD_PITCH, STRIP_CROSS,
    PAD_HALF_W, PAD_HALF_H, N_PADS] from roi_config.h so the preview overlay
    matches the firmware. Returns list of (x0, y0, x1, y1) per pad, or None
    if parsing fails."""
    if not _ROI_HEADER.exists():
        return None
    text = _ROI_HEADER.read_text(encoding="utf-8", errors="ignore")

    def find_int(name: str) -> int | None:
        m = re.search(rf"#define\s+{re.escape(name)}\s+(-?\d+)", text)
        return int(m.group(1)) if m else None

    n     = find_int("N_PADS") or 10
    ori   = find_int("STRIP_ORIENTATION")
    start = find_int("STRIP_AXIS_START")
    pitch = find_int("PAD_PITCH")
    cross = find_int("STRIP_CROSS")
    hw    = find_int("PAD_HALF_W")
    hh    = find_int("PAD_HALF_H")
    if None in (ori, start, pitch, cross, hw, hh):
        return None

    out: list[tuple[int, int, int, int]] = []
    for i in range(n):
        c = start + i * pitch
        if ori == 0:  # horizontal
            out.append((c - hw, cross - hh, c + hw, cross + hh))
        else:         # vertical
            out.append((cross - hw, c - hh, cross + hw, c + hh))
    return out


def _pad_names() -> list[str]:
    """Pull PAD_NAMES[] string literals from roi_config.h. Falls back to []."""
    if not _ROI_HEADER.exists():
        return []
    text = _ROI_HEADER.read_text(encoding="utf-8", errors="ignore")
    m = re.search(r"PAD_NAMES\s*\[[^\]]*\]\s*=\s*\{([^}]*)\}", text, re.DOTALL)
    if not m:
        return []
    return re.findall(r'"([^"]+)"', m.group(1))


# ---- shared overlay -------------------------------------------------------

def _draw_rois(vis, rois, names) -> None:
    """Draw ROI rectangles + pad labels onto a BGR frame in place."""
    import cv2  # local import: only needed in preview paths
    if not rois:
        return
    for i, (x0, y0, x1, y1) in enumerate(rois):
        cv2.rectangle(vis, (x0, y0), (x1, y1), (0, 0, 255), 1)
        label = names[i] if i < len(names) else str(i)
        cv2.putText(vis, label, (x1 + 2, y1), cv2.FONT_HERSHEY_SIMPLEX,
                    0.35, (0, 0, 255), 1, cv2.LINE_AA)


# ---- single capture -------------------------------------------------------

def cmd_capture(port: str, baud: int, out_path: Path, timeout_s: float) -> None:
    print(f"[open] {port} @ {baud}")
    with serial.Serial(port, baud, timeout=0.5) as ser:
        time.sleep(2.0)
        _drain(ser, 0.3)
        print("[send] 'c'")
        ser.write(b"c\n"); ser.flush()
        data = _read_one_jpeg(ser, timeout_s)

    if data is None:
        sys.exit("never got a complete JPEG; wrong COM port, or Serial Monitor still open?")

    soi = data[:3] == b"\xff\xd8\xff"
    eoi = data[-2:] == b"\xff\xd9"
    if not soi: print(f"warn: missing JPEG SOI; first 6 = {data[:6].hex(' ')}")
    if not eoi: print(f"warn: missing JPEG EOI; last 4 = {data[-4:].hex(' ')}")
    out_path.write_bytes(data)
    print(f"[ok] wrote {out_path} ({len(data)} bytes, SOI={soi}, EOI={eoi})")


# ---- live preview ---------------------------------------------------------

def cmd_preview(port: str, baud: int, out_path: Path, timeout_s: float) -> None:
    try:
        import cv2  # type: ignore[import-untyped]
        import numpy as np
    except ImportError:
        sys.exit("preview needs OpenCV. Run: pip install opencv-python numpy")

    rois  = _parse_roi_defines()
    names = _pad_names()

    print(f"[open] {port} @ {baud}")
    print("[hint] window keys: c/SPACE=save  q/ESC=quit")
    win = "AMB82 preview (c=save  q=quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    last_frame_bgr = None
    frame_idx = 0
    fps_ema = 0.0

    with serial.Serial(port, baud, timeout=0.5) as ser:
        time.sleep(2.0)
        _drain(ser, 0.3)
        print("[send] 'v' (preview on)")
        ser.write(b"v\n"); ser.flush()

        try:
            while True:
                t0 = time.time()
                data = _read_one_jpeg(ser, timeout_s)
                if data is None:
                    print("warn: timeout waiting for frame; retrying")
                    continue
                arr = np.frombuffer(data, dtype=np.uint8)
                bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if bgr is None:
                    print(f"warn: cv2 could not decode {len(data)} byte frame")
                    continue

                dt = time.time() - t0
                inst = 1.0 / max(dt, 1e-3)
                fps_ema = inst if fps_ema == 0 else (0.7 * fps_ema + 0.3 * inst)
                frame_idx += 1

                vis = bgr.copy()
                _draw_rois(vis, rois, names)
                cv2.putText(vis, f"frame {frame_idx}  ~{fps_ema:.1f} fps  c=save  q=quit",
                            (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (0, 255, 0), 1, cv2.LINE_AA)
                cv2.imshow(win, vis)
                last_frame_bgr = bgr

                k = cv2.waitKey(1) & 0xFF
                if k in (ord("q"), 27):
                    break
                if k in (ord("c"), ord(" ")):
                    if last_frame_bgr is not None:
                        out_path.write_bytes(data)  # raw JPEG, not re-encoded
                        # Also dump an overlay copy alongside so the operator
                        # can verify ROI alignment without the live window.
                        overlay_path = out_path.with_name(out_path.stem + "_overlay" + out_path.suffix)
                        cv2.imwrite(str(overlay_path), vis)
                        print(f"[save] {out_path} ({len(data)} bytes) + {overlay_path.name}")
        finally:
            print("[send] 's' (preview off)")
            try:
                ser.write(b"s\n"); ser.flush()
            except Exception:
                pass
            cv2.destroyAllWindows()


# ---- network (HTTP MJPEG) preview -----------------------------------------

def cmd_preview_http(url: str, out_path: Path) -> None:
    """Live preview from the firmware JPEG endpoint over WiFi (no USB cable)."""
    try:
        import cv2  # type: ignore[import-untyped]
        import numpy as np  # type: ignore[import-untyped]
    except ImportError:
        sys.exit("preview needs OpenCV. Run: pip install opencv-python numpy")

    rois  = _parse_roi_defines()
    names = _pad_names()

    print(f"[open] {url}")
    print("[hint] window keys: c/SPACE=save  q/ESC=quit")

    win = "AMB82 net preview (c=save  q=quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    frame_idx = 0
    fps_ema = 0.0

    def read_polled_jpeg():
        import urllib.request
        sep = "&" if "?" in url else "?"
        req = urllib.request.Request(
            f"{url}{sep}t={int(time.time() * 1000)}",
            headers={"Connection": "close", "Cache-Control": "no-cache"},
        )
        with urllib.request.urlopen(req, timeout=5) as resp:
            data = resp.read()
        arr = np.frombuffer(data, dtype=np.uint8)
        return cv2.imdecode(arr, cv2.IMREAD_COLOR)

    use_polled_jpeg = "/frame.jpg" in url.lower() or url.lower().endswith((".jpg", ".jpeg"))
    cap = None
    if not use_polled_jpeg:
        cap = cv2.VideoCapture(url)
        if not cap.isOpened():
            sys.exit(f"cannot open stream {url}; check the board IP and that it is "
                     "on the same hotspot")

    try:
        while True:
            t0 = time.time()
            if use_polled_jpeg:
                try:
                    bgr = read_polled_jpeg()
                    ok = bgr is not None
                except Exception as e:
                    print(f"warn: frame request failed: {e}")
                    ok, bgr = False, None
                    time.sleep(0.5)
            else:
                ok, bgr = cap.read()
            if not ok or bgr is None:
                print("warn: dropped frame; retrying")
                continue

            dt = time.time() - t0
            inst = 1.0 / max(dt, 1e-3)
            fps_ema = inst if fps_ema == 0 else (0.7 * fps_ema + 0.3 * inst)
            frame_idx += 1

            vis = bgr.copy()
            _draw_rois(vis, rois, names)
            cv2.putText(vis, f"frame {frame_idx}  ~{fps_ema:.1f} fps  c=save  q=quit",
                        (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (0, 255, 0), 1, cv2.LINE_AA)
            cv2.imshow(win, vis)

            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            if k in (ord("c"), ord(" ")):
                cv2.imwrite(str(out_path), bgr)  # re-encode; no raw JPEG here
                overlay_path = out_path.with_name(out_path.stem + "_overlay" + out_path.suffix)
                cv2.imwrite(str(overlay_path), vis)
                print(f"[save] {out_path} + {overlay_path.name}")
    finally:
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()


# ---- entry ----------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?",
                    help="serial port, e.g. COM7 or /dev/ttyUSB0 "
                         "(omit when using --url)")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("-o", "--out", type=Path, default=Path("strip.jpg"))
    ap.add_argument("--timeout", type=float, default=15.0,
                    help="seconds to wait for each frame (serial modes)")
    ap.add_argument("--preview", action="store_true",
                    help="live preview window with ROI overlay (serial)")
    ap.add_argument("--url", default=None,
                    help="JPEG frame URL, e.g. http://192.168.x.x/frame.jpg; "
                         "network preview over WiFi, no serial port needed")
    args = ap.parse_args()

    if args.url:
        cmd_preview_http(args.url, args.out)
        return

    if not args.port:
        ap.error("a serial port is required unless --url is given")
    if args.preview:
        cmd_preview(args.port, args.baud, args.out, args.timeout)
    else:
        cmd_capture(args.port, args.baud, args.out, args.timeout)


if __name__ == "__main__":
    main()
