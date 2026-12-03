"""
Extract a JPEG dumped by amb82_urine_reader.ino's 'c' command.

Usage:
    python decode_serial_jpeg.py serial_log.txt out.jpg

Workflow:
    1. In Arduino Serial Monitor, type 'c' and press send.
    2. Wait for the '---JPEG_END---' line to appear (a few seconds).
    3. Select everything from '---JPEG_BEGIN bytes=N---' through
       '---JPEG_END---' (inclusive) and paste into a .txt file.
    4. Run this script. Stray scan log lines mixed in are ignored as long
       as they don't contain only base64 characters.
"""
from __future__ import annotations

import base64
import re
import sys
from pathlib import Path


_BEGIN_RE = re.compile(r"---JPEG_BEGIN\s+bytes=(\d+)---")
_END_RE = re.compile(r"---JPEG_END---")
# A line is treated as base64 payload only if it is non-empty and contains
# nothing but the base64 alphabet. This skips any scan log lines that may
# have leaked in between markers.
_B64_LINE_RE = re.compile(r"^[A-Za-z0-9+/=]+$")


def main() -> None:
    if len(sys.argv) != 3:
        sys.exit(f"usage: {sys.argv[0]} serial_log.txt out.jpg")

    log_path = Path(sys.argv[1])
    out_path = Path(sys.argv[2])
    text = log_path.read_text(encoding="utf-8", errors="ignore")

    begin = _BEGIN_RE.search(text)
    end = _END_RE.search(text, begin.end() if begin else 0)

    expected: int | None
    if begin and end:
        expected = int(begin.group(1))
        payload = text[begin.end():end.start()]
    else:
        print(
            "warn: no ---JPEG_BEGIN.../---JPEG_END--- markers found; treating "
            "the whole file as raw base64 (you probably only copied part of the dump)",
            file=sys.stderr,
        )
        expected = None
        payload = text

    b64 = "".join(
        line.strip() for line in payload.splitlines() if _B64_LINE_RE.match(line.strip())
    )
    if not b64:
        sys.exit("no base64-looking lines in input")

    # Pad to a multiple of 4 chars so partial copies don't blow up base64.b64decode.
    pad_needed = (-len(b64)) % 4
    if pad_needed:
        print(f"warn: payload not 4-char aligned, padding with {pad_needed} '='", file=sys.stderr)
        b64 += "=" * pad_needed

    data = base64.b64decode(b64, validate=False)
    if expected is not None and len(data) != expected:
        print(f"warn: decoded {len(data)} bytes, marker said {expected}", file=sys.stderr)

    # JPEG sanity check.
    has_soi = data[:3] == b"\xff\xd8\xff"
    has_eoi = data[-2:] == b"\xff\xd9"
    if not has_soi:
        print(
            f"warn: output does NOT start with JPEG SOI (FF D8 FF); first 6 bytes = "
            f"{data[:6].hex(' ')}. The capture is probably truncated at the start.",
            file=sys.stderr,
        )
    if not has_eoi:
        print(
            f"warn: output does NOT end with JPEG EOI (FF D9); last 4 bytes = "
            f"{data[-4:].hex(' ')}. The capture is probably truncated at the end.",
            file=sys.stderr,
        )

    out_path.write_bytes(data)
    print(f"wrote {out_path} ({len(data)} bytes, SOI={has_soi}, EOI={has_eoi})")


if __name__ == "__main__":
    main()
