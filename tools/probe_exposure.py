import sys
from pathlib import Path
import strip_read as S

geo = S.load_geom(Path(__file__).resolve().parent / "rig.json")
frame = S.grab_rtsp("rtsp://192.168.1.1:554", warmup=30)
if frame is None:
    sys.exit("no frame (board RTSP busy? close VLC/other viewer first)")

white = tuple(geo["white"])
wx, wy, ww, wh = white
wr, wg, wb = S.mean_rgb(frame, wx, wy, wx + ww, wy + wh)
print(f"white card raw RGB=({wr:.1f},{wg:.1f},{wb:.1f})  "
      f"max={max(wr, wg, wb):.1f}  (want all < ~245, none == 255)")
gR, gG, gB, info = S.compute_gains(frame, white)
print(info)

pads = S.parse_color_ref(S.REPO / "color_ref.h")
names = [p[0] for p in pads]
wet = [tuple(b) for b in geo["wet_pads"]]
rows, clip = S.read_boxes(frame, wet, gR, gG, gB, frame.copy(), (0, 0, 255))
print(f"\nclipped pads after white-balance: {clip}/{len(wet)}  "
      f"{'OK' if clip == 0 else 'TOO BRIGHT -> dim the box'}")
for i, (rgb, _lab) in enumerate(rows):
    nm = names[i] if i < len(names) else str(i)
    flag = "  <CLIP" if max(rgb) >= 255.0 else ""
    print(f"{nm:>3}  balanced RGB=({rgb[0]:5.1f},{rgb[1]:5.1f},{rgb[2]:5.1f}){flag}")
