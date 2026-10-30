"""Which ArUco dictionary / marker size / detector setting reads reliably from which height?

    python3 tools/aruco_bench/bench.py                      # sim camera, search tilt -75 deg, 4 m/s
    python3 tools/aruco_bench/bench.py --camera gopro --pitch -90 --sizes 0.5 1.0
    python3 tools/aruco_bench/bench.py --dicts 4X4_50 APRILTAG_36h11 --alts 4 6 8 --trials 100

For every combination it renders the marker the way the drone's camera sees it (perspective from the
flying height and camera tilt, random yaw and position in the readable middle of the image, motion blur
from the ground speed, lens blur, sensor noise, JPEG), runs the same detector as marker_detector
(skyscan_mission/aruco.py) and counts:

    read   the right pattern was read                      (want: high)
    WRONG  another valid pattern was read: a mismatch       (want: 0 - this is what sends the payload
           to the wrong marker)

It prints one table per error_correction setting: for each dictionary and marker size, the read rate
at every height, and the total wrong reads. Choose the smallest-cell dictionary with no wrong reads
whose read rate stays high at the search height, then set marker_detector's dictionaries /
error_correction / min_px_per_cell to match. Synthetic images are optimistic about lighting and
glare: confirm on the real camera with phase p3_marker_read (expect_key set, so wrong reads count).
"""
import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "skyscan_mission"))
from skyscan_mission.aruco import Detector, cells, dictionary, marker_image  # noqa: E402

CAMERAS = {  # name: (width, height, horizontal FOV deg)
    "sim": (1280, 720, 2 * math.degrees(math.atan(16 / 9 * math.tan(math.radians(54.6 / 2))))),
    "gopro": (1920, 1080, 118.0),   # Osmo Action 4 / GoPro wide in webcam mode, ASSUMED: measure it
}


def render(tex, n_cells, quiet, size, alt, pitch, cam, rng, speed, exposure, ss=4):
    """Grayscale crop of the camera image around one marker, or None if it falls outside the image."""
    W, H, hfov = cam
    f = W / 2 / math.tan(math.radians(hfov / 2))
    p = math.radians(pitch)
    d = np.array([0.0, math.cos(p), math.sin(p)])           # optical axis (world: x right, y fwd, z up)
    xr = np.array([1.0, 0.0, 0.0])
    yd = np.cross(d, xr)                                      # image down
    C = np.array([0.0, 0.0, alt])
    # a random point in the middle half of the image, cast onto the ground
    u0, v0 = rng.uniform(0.25, 0.75) * W, rng.uniform(0.25, 0.75) * H
    ray = d + xr * (u0 - W / 2) / f + yd * (v0 - H / 2) / f
    if ray[2] >= -1e-6:
        return None
    g = C + ray * (-alt / ray[2])
    yaw = rng.uniform(0, 2 * math.pi)
    half = size * (n_cells + 2 * quiet) / n_cells / 2      # quiet zone included
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    corners = [g[:2] + R @ np.array(c) * half for c in ((-1, 1), (1, 1), (1, -1), (-1, -1))]
    uv = []
    for c in corners:
        v = np.r_[c, 0.0] - C
        uv.append([f * (v @ xr) / (v @ d) + W / 2, f * (v @ yd) / (v @ d) + H / 2])
    uv = np.array(uv)
    pad = 40
    x0, y0 = np.floor(uv.min(0)) - pad
    x1, y1 = np.ceil(uv.max(0)) + pad
    if x0 < 0 or y0 < 0 or x1 > W or y1 > H:
        return None
    w, h = int(x1 - x0), int(y1 - y0)
    src = np.float32([[0, 0], [tex.shape[1], 0], [tex.shape[1], tex.shape[0]], [0, tex.shape[0]]])
    M = cv2.getPerspectiveTransform(src, np.float32((uv - [x0, y0]) * ss))
    bg = 150 + rng.integers(-20, 20)                         # grass / ground grey level
    big = cv2.warpPerspective(tex, M, (w * ss, h * ss), flags=cv2.INTER_AREA, borderValue=int(bg))
    img = cv2.resize(big, (w, h), interpolation=cv2.INTER_AREA).astype(np.float32)
    # motion blur: ground speed seen through the lens during the exposure, along the image vertical
    rng_m = float(np.linalg.norm(g - C))
    blur = speed * exposure * f / rng_m
    if blur > 0.5:
        k = int(math.ceil(blur)) | 1
        kern = np.zeros((k, k), np.float32)
        kern[:, k // 2] = 1.0 / k
        img = cv2.filter2D(img, -1, kern)
    img = cv2.GaussianBlur(img, (0, 0), 0.7)                   # lens / focus
    img += rng.normal(0, 4.0, img.shape)                       # sensor noise
    img = np.clip(img, 0, 255).astype(np.uint8)
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    return cv2.imdecode(jpg, cv2.IMREAD_GRAYSCALE)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dicts", nargs="+", default=["4X4_50", "5X5_50", "6X6_50", "APRILTAG_36h11", "ARUCO_ORIGINAL"])
    ap.add_argument("--sizes", nargs="+", type=float, default=[0.3, 0.5, 1.0], help="black-square edge, m")
    ap.add_argument("--alts", nargs="+", type=float, default=[3, 5, 6, 8, 10, 12])
    ap.add_argument("--pitch", type=float, default=-75.0, help="camera tilt, deg (-90 = straight down)")
    ap.add_argument("--camera", choices=sorted(CAMERAS), default="sim")
    ap.add_argument("--speed", type=float, default=4.0, help="ground speed, m/s (motion blur)")
    ap.add_argument("--exposure", type=float, default=1 / 250, help="s")
    ap.add_argument("--ec", nargs="+", type=float, default=[0.0, 0.6], help="error_correction values")
    ap.add_argument("--min-px-per-cell", type=float, default=0.0, help="0 = no size filter (see the raw limit)")
    ap.add_argument("--trials", type=int, default=40)
    ap.add_argument("--ids", type=int, default=20, help="test ids 0..N-1 of each dictionary")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    cv2.setNumThreads(1)  # small crops: the thread pool only adds overhead
    cam = CAMERAS[a.camera]
    print(f"camera {a.camera} {cam[0]}x{cam[1]} hfov {cam[2]:.0f} deg, pitch {a.pitch:g} deg, "
          f"{a.speed:g} m/s, exposure {a.exposure * 1000:.1f} ms, {a.trials} trials per cell")
    for ec in a.ec:
        print(f"\n=== error_correction {ec:g}  (read % per height; WRONG = mismatched pattern reads, all heights)")
        print(f"{'dictionary':>16} {'size':>5} | " + " ".join(f"{h:>5g}m" for h in a.alts) + " | WRONG")
        for name in a.dicts:
            nid = min(a.ids, len(dictionary(name).bytesList))
            det = Detector([name], ec, a.min_px_per_cell)
            texs = {i: marker_image(name, i, px_per_cell=24, quiet_cells=1) for i in range(nid)}
            for size in a.sizes:
                rng = np.random.default_rng(a.seed)
                row, wrong = [], 0
                for alt in a.alts:
                    ok = tried = 0
                    while tried < a.trials:
                        mid = int(rng.integers(nid))
                        img = render(texs[mid], cells(name), 1, size, alt, a.pitch, cam, rng, a.speed, a.exposure)
                        if img is None:
                            continue
                        tried += 1
                        ids = [d["id"] for d in det.detect(img)]
                        ok += mid in ids
                        wrong += sum(i != mid for i in ids)
                    row.append(100 * ok / tried)
                print(f"{name:>16} {size:>5g} | " + " ".join(f"{r:>5.0f}%" for r in row) + f" | {wrong}")


if __name__ == "__main__":
    main()
