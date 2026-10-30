"""Search coverage: which ground cells of the field passed through the readable part of the image.

    python3 tools/coverage/analyse.py run.jsonl arena.yaml out.png [readable_fraction]

run.jsonl comes from record.py. A cell counts as seen if it projected into the middle
`readable_fraction` of the image (default 0.5, same meaning as mission.yaml search.readable_fraction)
within 14 m of the camera, at a height above 3.5 m. Prints the % of the field outside the red zone
that was never seen and draws a map (north up): green seen, dark missed, red zone, white path, QRs.
"""
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "skyscan_mission"))
from skyscan_mission.marker_detector import quat_to_R  # noqa: E402

rows = [json.loads(line) for line in open(sys.argv[1])]
arena = yaml.safe_load(open(sys.argv[2]))
obj = {o.get("name"): o for o in arena["objects"]}
f, r = obj["field"], obj["red_zone"]
res = 0.25
x0, y0 = f["center"][0] - f["size"][0] / 2, f["center"][1] - f["size"][1] / 2
W, H = int(f["size"][0] / res), int(f["size"][1] / res)
xs = x0 + (np.arange(W) + 0.5) * res; ys = y0 + (np.arange(H) + 0.5) * res
GX, GY = np.meshgrid(xs, ys)
P = np.stack([GX.ravel(), GY.ravel(), np.zeros(GX.size)], 1)
red = (np.abs(GX - r["center"][0]) <= r["size"][0] / 2) & (np.abs(GY - r["center"][1]) <= r["size"][1] / 2)
seen = np.zeros(GX.size, bool)
K = next(rw["K"] for rw in rows if rw["K"]); Km, w, h = np.array(K[0]).reshape(3, 3), K[1], K[2]
inset = (1 - (float(sys.argv[4]) if len(sys.argv) > 4 else 0.5)) / 2
for rw in rows[::2]:
    pos = np.array(rw["p"]); R = quat_to_R(*rw["q"])
    if pos[2] < 3.5:            # only the search / delivery altitudes
        continue
    c = (P - pos) @ R           # world -> camera optical frame
    z = c[:, 2]
    ok = z > 0.5
    uv = (c[ok] @ Km.T); uv = uv[:, :2] / uv[:, 2:3]
    inside = (uv[:, 0] > inset * w) & (uv[:, 0] < (1 - inset) * w) & (uv[:, 1] > inset * h) & (uv[:, 1] < (1 - inset) * h)
    idx = np.flatnonzero(ok)[inside]
    seen[idx[np.linalg.norm(c[idx], axis=1) < 14.0]] = True
seen = seen.reshape(GX.shape)
free = ~red
miss = free & ~seen
print(f"{sys.argv[1].split('/')[-1]}: uncovered {miss.sum() / free.sum() * 100:.1f}% of the zone outside the red zone "
      f"({miss.sum() * res * res:.0f} m2)")
img = np.zeros(GX.shape + (3,), np.uint8)
img[free & seen] = (90, 200, 90); img[miss] = (40, 40, 40); img[red] = (40, 40, 220)
img = cv2.flip(img, 0)          # north up
img = cv2.resize(img, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
pts = np.array([[(rw["p"][0] - x0) / res * 4, (H - (rw["p"][1] - y0) / res) * 4] for rw in rows if rw["p"][2] > 3.5], np.int32)
cv2.polylines(img, [pts.reshape(-1, 1, 2)], False, (255, 255, 255), 2)
for o in arena["objects"]:
    if o["type"] in ("qr", "aruco") and o["name"].startswith("T"):
        q = (int((o["center"][0] - x0) / res * 4), int((H - (o["center"][1] - y0) / res) * 4))
        cv2.circle(img, q, 10, (0, 220, 255), -1); cv2.putText(img, o["name"], (q[0] + 12, q[1] + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
cv2.putText(img, "green = seen   dark = MISSED   red = red zone   white = path (north up)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
cv2.imwrite(sys.argv[3], img)
