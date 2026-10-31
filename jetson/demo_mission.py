#!/usr/bin/env python3
"""SkyScan Mission 2, simplified: one file, runs on the Jetson, talks MAVLink straight to the Cube.

    1. read Target A: hover over it at SCAN_ALT and read its ArUco id; if it does not decode (unknown
       dictionary, custom pattern), read its black/white grid instead (PATTERN_*)
    2. fly to the geofence and lawn-mower it at SEARCH_ALT, looking for a marker with that id (or that
       grid, in any rotation)
    3. centre over the marker, step down re-centring, LAND on it
    4. once landed: payload servo (see PAYLOAD_*); then stay, or take off and RTL (RTL_AFTER_DROP)

No ROS, no camera calibration: the camera is a plain UVC camera looking straight down, CAM_HFOV_DEG
is its horizontal field of view (approximate is fine).

    python3 jetson/demo_mission.py                  # pilot takes off in LOITER over Target A, GUIDED starts
    python3 jetson/demo_mission.py --auto-takeoff   # the script arms and takes off (drone on Target A)
    python3 jetson/demo_mission.py --bench          # no flying: print markers seen and where they are
    python3 jetson/demo_mission.py --servo          # no flying: servo high (drop) for 2 s, then low

Safety: switching out of GUIDED (out of LAND while landing on the code) hands the drone to the pilot
and the script stops sending; the servo never moves then. Leaving the geofence by more than
FENCE_BREACH, losing position or camera, the mission timeout, an error or Ctrl-C -> RTL. Not finding
the code -> RTL.
"""
import argparse
import collections
import math
import os
import signal
import threading
import time

import cv2
import numpy as np
from pymavlink import mavutil

# ------------------------------------------------------------------ settings
CONNECTION = "/dev/serial/by-id/usb-CubePilot_CubeOrange+_2A003A000551333232393436-if00"
BAUD = 921600

CAMERA = "/dev/video0"
CAM_W, CAM_H = 1280, 720
CAM_HFOV_DEG = 78.0           # horizontal field of view of the camera
IMAGE_TOP_YAW = 0.0           # deg, where the top of the image points: 0 nose, 90 left side, 180 tail, -90 right
CAM_FORWARD = 0.20            # m, lens ahead of the drone's centre (camera on the nose)

ARUCO_DICTS = ["4X4_50"]      # dictionaries the markers may come from
MIN_PX_PER_CELL = 4.0         # smaller markers in the image are not trusted
PATTERN_FALLBACK = True       # Target A not decoded -> match its grid directly, no dictionary needed
PATTERN_GRIDS = [4, 5, 6, 7]  # inner grid sizes to try (4 = 4x4 bits inside the black border)
PATTERN_MAX_BITS = 1          # bits that may differ (blur) for grids of 5x5 and up; 4x4 must be exact

# Geofence of the delivery zone, [lat, lon], any order (Google My Maps "Geo fence aero")
GEOFENCE = [
    [13.1707789, 77.5329007],
    [13.1705692, 77.5328531],
    [13.1705187, 77.5330140],
    [13.1707344, 77.5330950],
]
TARGET_A = None               # [lat, lon] of Target A; None = where the drone is when the mission starts
FALLBACK_KEY = None           # e.g. "4X4_50:23": searched for if Target A cannot be read
ANY_MARKER_IF_UNREAD = False  # Target A unread and no FALLBACK_KEY: False = RTL, True = land on any marker

TAKEOFF_ALT = 8.0             # m, --auto-takeoff only
SCAN_ALT = 8.0                # m above take-off, reading Target A
SCAN_RETRY_ALTS = [5.0, 3.0]  # m: not read at SCAN_ALT -> try again lower (bigger in the image)
SCAN_TIME = 10.0              # s at most at each height over Target A
SCAN_READS = 5                # reads of the same id needed
SEARCH_ALT = 3.5              # m above take-off, lawn-mower
SEARCH_SPEED = 2.0            # m/s along the lanes (slow: no calibration, short range)
TRANSIT_SPEED = 4.0           # m/s to the geofence and home
READABLE = 0.6                # middle share of the image width where a marker reads while moving
LANE_OVERLAP = 0.15           # lanes this much closer than the readable strip
FENCE_MARGIN = 1.0            # m, lanes never closer than this to the geofence
FENCE_BREACH = 3.0            # m outside the geofence during the search -> RTL
CONFIRM = 3                   # frames with the marker before it counts
CENTRE_TOL = 0.3              # m, drone centre over the marker
CENTRE_TRIES = 4
DESCENT_STEPS = [2.0, 1.2]    # m: re-centre at each on the way down, then LAND from the last
LAND_TIMEOUT = 60.0           # s for LAND to touch down and disarm

PAYLOAD_SERVO = 9             # Cube servo output 9 (AUX1), SERVO9_FUNCTION 0; None = only logged
PAYLOAD_PWM_RELEASE = 2000    # full high drops the payload
PAYLOAD_PWM_HOLD = 1000       # low, holding (only used by --servo)
PAYLOAD_WAIT = 2.0            # s after the servo moves
RTL_AFTER_DROP = False        # True: after the drop, arm, climb to TAKEOFF_ALT and RTL

MISSION_TIMEOUT = 600.0       # s from the start -> RTL

LOG_DIR = os.path.expanduser("~/mission_logs/" + time.strftime("%Y%m%d_%H%M%S"))


def log(msg):
    """To the terminal and LOG_DIR/mission.log. A dead terminal (SSH dropped) must never stop the mission."""
    line = f"[{time.strftime('%H:%M:%S')}] {msg}"
    try:
        os.makedirs(LOG_DIR, exist_ok=True)
        with open(os.path.join(LOG_DIR, "mission.log"), "a") as f:
            f.write(line + "\n")
    except OSError:
        pass
    try:
        print(line, flush=True)
    except (OSError, ValueError):
        pass


class Abort(Exception):
    """Stop the mission and RTL."""


class PilotTookOver(Exception):
    """Mode left GUIDED: stop sending, the pilot flies."""


# ------------------------------------------------------------------ geometry (flat earth, metres east/north)
EARTH_R = 6371000.0


class Frame:
    def __init__(self, origin):
        self.lat0, self.lon0 = origin
        self.k = math.cos(math.radians(self.lat0))

    def xy(self, lat, lon):
        return np.array([math.radians(lon - self.lon0) * self.k * EARTH_R, math.radians(lat - self.lat0) * EARTH_R])

    def ll(self, p):
        return self.lat0 + math.degrees(p[1] / EARTH_R), self.lon0 + math.degrees(p[0] / (EARTH_R * self.k))


def ccw(P):
    c = P.mean(0)
    return P[np.argsort(np.arctan2(P[:, 1] - c[1], P[:, 0] - c[0]))]


def inside_dist(P, p):
    """Signed distance from p to the edge of convex CCW polygon P (positive inside)."""
    d = []
    for a, b in zip(P, np.roll(P, -1, 0)):
        e = (b - a) / np.linalg.norm(b - a)
        d.append(np.cross(e, p - a))
    return min(d)


def inset(P, m):
    lines = []
    for a, b in zip(P, np.roll(P, -1, 0)):
        e = (b - a) / np.linalg.norm(b - a)
        lines.append((a + np.array([-e[1], e[0]]) * m, e))
    out = []
    for (p1, d1), (p2, d2) in zip(lines[-1:] + lines[:-1], lines):
        s = np.linalg.solve(np.column_stack([d1, -d2]), p2 - p1)[0]
        out.append(p1 + s * d1)
    return np.array(out, float)


def chord(Q, c0, u, n, t):
    """s-range where the line t = const is inside polygon Q."""
    ss = []
    for a, b in zip(Q, np.roll(Q, -1, 0)):
        ta, tb = (a - c0) @ n, (b - c0) @ n
        if abs(tb - ta) < 1e-9:
            continue
        f = (t - ta) / (tb - ta)
        if -1e-9 <= f <= 1 + 1e-9:
            ss.append(((a + f * (b - a)) - c0) @ u)
    return (min(ss), max(ss)) if len(ss) >= 2 else None


def band(P, c0, u, n, t0, t1):
    """s-range of the part of polygon P with t0 <= t <= t1."""
    pts = [np.array([(p - c0) @ u, (p - c0) @ n]) for p in P]
    for lim, sign in ((t0, 1.0), (t1, -1.0)):
        out = []
        for a, b in zip(pts, pts[1:] + pts[:1]):
            ina, inb = sign * (a[1] - lim) >= -1e-9, sign * (b[1] - lim) >= -1e-9
            if ina:
                out.append(a)
            if ina != inb:
                out.append(a + (lim - a[1]) / (b[1] - a[1]) * (b - a))
        pts = out
        if not pts:
            return None
    return min(p[0] for p in pts), max(p[0] for p in pts)


def lawnmower(P, start, spacing):
    """[(a, b)] lane segments (xy) covering convex CCW polygon P, from the corner nearest `start`,
    parallel to that corner's longer edge, alternating direction."""
    k = int(np.argmin(np.linalg.norm(P - start, axis=1)))
    c0, e1, e2 = P[k], P[(k + 1) % len(P)] - P[k], P[k - 1] - P[k]
    u = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
    u = u / np.linalg.norm(u)
    n = np.array([-u[1], u[0]])
    if (P.mean(0) - c0) @ n < 0:
        n = -n
    side = max(spacing / 2, FENCE_MARGIN)
    ts = (P - c0) @ n
    t_lo, t_hi = ts.min() + side, ts.max() - side
    if t_hi <= t_lo:
        T = np.array([(ts.min() + ts.max()) / 2])
    else:
        T = np.linspace(t_lo, t_hi, int(math.ceil((t_hi - t_lo) / spacing)) + 1)
    edges = np.r_[ts.min(), (T[1:] + T[:-1]) / 2, ts.max()]
    Q = inset(P, FENCE_MARGIN)
    out = []
    for t, b0, b1 in zip(T, edges[:-1], edges[1:]):
        bs, cs = band(P, c0, u, n, b0, b1), chord(Q, c0, u, n, t)
        if bs is None or cs is None:
            continue
        lo, hi = max(cs[0], bs[0] + side), min(cs[1], bs[1] - side)
        if hi < lo:
            lo = hi = float(np.clip((bs[0] + bs[1]) / 2, cs[0], cs[1]))
        a, b = c0 + u * lo + n * t, c0 + u * hi + n * t
        out.append((a, b) if len(out) % 2 == 0 else (b, a))
    return out


# ------------------------------------------------------------------ camera + ArUco
class Camera:
    def __init__(self, dev):
        self.cap = cv2.VideoCapture(int(dev) if str(dev).isdigit() else dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_W)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_H)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {dev}")
        self.frame, self.t, self.n = None, 0.0, 0
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with self.lock:
                self.frame, self.t, self.n = f, time.monotonic(), self.n + 1

    def latest(self):
        with self.lock:
            return self.frame, self.t, self.n


CELL_PX = 10


def read_grid(gray, quad, with_score=False):
    """(N, NxN uint8 bits, 1 = white) of the square marker in quad, or None: the marker is straightened,
    split into (N + 2)^2 cells for every N in PATTERN_GRIDS, and the N whose cells are the most uniform
    with an all-black border wins. with_score: ((N, bits), score), lower = cleaner read."""
    side = np.linalg.norm(quad[1] - quad[0])
    best = None
    for N in PATTERN_GRIDS:
        c = N + 2
        if side / c < MIN_PX_PER_CELL:
            continue
        S = c * CELL_PX
        dst = np.float32([[0, 0], [S, 0], [S, S], [0, S]])
        w = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(quad.astype(np.float32), dst), (S, S))
        if w.std() < 15:
            return None
        thr = cv2.threshold(w, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[0]
        cells = w.reshape(c, CELL_PX, c, CELL_PX)[:, 2:-2, :, 2:-2].astype(np.float32)  # middle of each cell
        means, stds = cells.mean(axis=(1, 3)), cells.std(axis=(1, 3))
        bits = means > thr
        if np.r_[bits[0], bits[-1], bits[:, 0], bits[:, -1]].mean() > 0.05:
            continue  # the border must be black
        inner = bits[1:-1, 1:-1]
        if inner.all() or not inner.any():
            continue
        score = stds.mean() + np.clip(40 - np.abs(means - thr), 0, None).mean()  # uniform, clear cells
        if best is None or score < best[0]:
            best = (score, N, inner.astype(np.uint8))
    if best is None:
        return None
    return ((best[1], best[2]), best[0]) if with_score else (best[1], best[2])


def find_squares(gray):
    """Square-looking quads in the image (clockwise), biggest first; nested ones are all kept (the
    marker's border, the white margin round it, ...): read_grid tells which one is the marker."""
    min_side = MIN_PX_PER_CELL * (min(PATTERN_GRIDS) + 2)
    quads = []
    for block in (23, 63):
        th = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, block, 7)
        th = cv2.morphologyEx(th, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))  # no speckle contours (fast)
        for c in cv2.findContours(th, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[-2]:
            if len(c) < 4:
                continue
            peri = cv2.arcLength(c, True)
            if peri < 4 * min_side:
                continue
            q = cv2.approxPolyDP(c, 0.04 * peri, True).reshape(-1, 2).astype(np.float32)
            if len(q) != 4 or not cv2.isContourConvex(q):
                continue
            sides = np.linalg.norm(q - np.roll(q, 1, 0), axis=1)
            if sides.min() < min_side or sides.max() > 2 * sides.min():
                continue
            if np.cross(q[1] - q[0], q[2] - q[1]) < 0:
                q = q[::-1].copy()  # clockwise in the image (y down), so grids are never mirrored
            quads.append(q)
    quads.sort(key=lambda q: -cv2.contourArea(q))
    return quads


def canon(pat):
    """Rotation-free form of a grid: the smallest of its 4 rotations."""
    N, bits = pat
    return N, min(np.rot90(bits, k).tobytes() for k in range(4))


def same_pattern(a, b):
    if a is None or b is None or a[0] != b[0]:
        return False
    tol = PATTERN_MAX_BITS if a[0] >= 5 else 0
    return min(int((np.rot90(b[1], k) != a[1]).sum()) for k in range(4)) <= tol


class Aruco:
    def __init__(self, names):
        new = hasattr(cv2.aruco, "ArucoDetector")
        p = cv2.aruco.DetectorParameters() if new else cv2.aruco.DetectorParameters_create()
        p.errorCorrectionRate = 0.0  # a blurred marker is dropped, not read as a wrong id
        self.dets = []
        for name in names:
            d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_" + name))
            cells = d.markerSize + 2
            self.dets.append((name, cells, cv2.aruco.ArucoDetector(d, p) if new else None, d, p))

    def detect(self, img, patterns=False):
        """[(key or None, grid or None, centre_px)]: decoded markers, and with patterns=True also the
        squares no dictionary decoded, read as grids."""
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        out = []
        for name, cells, det, d, p in self.dets:
            corners, ids, _ = det.detectMarkers(gray) if det else cv2.aruco.detectMarkers(gray, d, parameters=p)
            if ids is None:
                continue
            for c, i in zip(corners, ids.ravel()):
                q = c.reshape(4, 2)
                if np.mean(np.linalg.norm(q - np.roll(q, 1, 0), axis=1)) / cells >= MIN_PX_PER_CELL:
                    out.append((f"{name}:{int(i)}", read_grid(gray, q) if patterns else None, q.mean(0), q))
        if patterns:
            # every square that reads as a grid, cleanest first; one per place (a marker's border and
            # the white margin round it are both squares: the border reads cleaner)
            reads = [(r[1], r[0], q) for q in find_squares(gray) for r in [read_grid(gray, q, True)] if r]
            taken = [o[3] for o in out]
            for _, g, q in sorted(reads, key=lambda r: r[0]):
                ctr = tuple(map(float, q.mean(0)))
                if any(cv2.pointPolygonTest(t, ctr, False) >= 0 or
                       cv2.pointPolygonTest(q, tuple(map(float, t.mean(0))), False) >= 0 for t in taken):
                    continue
                out.append((None, g, q.mean(0), q))
                taken.append(q)
        return [o[:3] for o in out]


# ------------------------------------------------------------------ vehicle (pymavlink)
class Vehicle:
    def __init__(self, conn, baud):
        log(f"connecting to {conn}")
        self.m = mavutil.mavlink_connection(conn, baud=baud)
        self.m.wait_heartbeat(timeout=30)
        log(f"heartbeat from system {self.m.target_system}")
        self.lat = self.lon = None
        self.alt, self.yaw, self.t_pos = 0.0, 0.0, 0.0
        for msg_id, hz in ((33, 10), (30, 10)):  # GLOBAL_POSITION_INT, ATTITUDE
            self.cmd(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        while True:
            msg = self.m.recv_match(type=["GLOBAL_POSITION_INT", "ATTITUDE"], blocking=True, timeout=1.0)
            if msg is None:
                continue
            if msg.get_type() == "GLOBAL_POSITION_INT":
                self.lat, self.lon, self.alt = msg.lat * 1e-7, msg.lon * 1e-7, msg.relative_alt * 1e-3
                self.t_pos = time.monotonic()
            else:
                self.yaw = msg.yaw  # rad, clockwise from north

    @property
    def mode(self):
        return self.m.flightmode

    @property
    def armed(self):
        return self.m.motors_armed()

    def cmd(self, command, *p):
        p = list(p) + [0] * (7 - len(p))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, command, 0, *p)

    def set_mode(self, name, timeout=5.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.mode == name:
                return True
            self.m.set_mode(name)
            time.sleep(0.5)
        return self.mode == name

    def arm(self, timeout=10.0):
        self.m.arducopter_arm()
        t0 = time.monotonic()
        while not self.armed and time.monotonic() - t0 < timeout:
            time.sleep(0.2)
        return self.armed

    def takeoff(self, alt):
        self.cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)

    def speed(self, v):
        self.cmd(mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 1, v, -1)

    def goto(self, lat, lon, alt, yaw=None):
        """GUIDED position target; yaw in rad clockwise from north, None = ArduPilot's choice."""
        mask = 0b0000110111111000 if yaw is None else 0b0000100111111000
        self.m.mav.set_position_target_global_int_send(
            0, self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mask, int(lat * 1e7), int(lon * 1e7), alt, 0, 0, 0, 0, 0, 0, yaw or 0.0, 0)

    def servo(self, ch, pwm):
        self.cmd(mavutil.mavlink.MAV_CMD_DO_SET_SERVO, ch, pwm)


# ------------------------------------------------------------------ mission
class Mission:
    def __init__(self, v, cam):
        self.v, self.cam, self.aruco = v, cam, Aruco(ARUCO_DICTS)
        self.fr = Frame(GEOFENCE[0])
        self.fence = ccw(np.array([self.fr.xy(*c) for c in GEOFENCE]))
        self.f = (CAM_W / 2) / math.tan(math.radians(CAM_HFOV_DEG) / 2)  # px per unit, no calibration
        self.t0, self.searching, self.last_n = None, False, 0
        self.in_control = False  # the script flies the drone (RTL on a failure only then)
        self.target = None       # ("key", "4X4_50:7") | ("pattern", (N, bits)) | None = any marker
        os.makedirs(LOG_DIR, exist_ok=True)

    # -- state
    def pos(self):
        return self.fr.xy(self.v.lat, self.v.lon) if self.v.lat is not None else np.zeros(2)

    def check(self):
        """Raise if the mission must stop. Call it in every loop."""
        now = time.monotonic()
        if self.v.mode != "GUIDED":
            raise PilotTookOver(self.v.mode)
        if now - self.v.t_pos > 2.0:
            raise Abort("no position for 2 s")
        if now - self.cam.latest()[1] > 2.0:
            raise Abort("no camera image for 2 s")
        if now - self.t0 > MISSION_TIMEOUT:
            raise Abort(f"mission timeout {MISSION_TIMEOUT:.0f} s")
        if self.searching and inside_dist(self.fence, self.pos()) < -FENCE_BREACH:
            raise Abort(f"more than {FENCE_BREACH} m outside the geofence")

    def markers(self):
        """Markers in the newest frame not looked at yet: [(key, ground xy)], plus the frame."""
        img, _, n = self.cam.latest()
        if img is None or n == self.last_n:
            return [], None
        self.last_n = n
        pats = PATTERN_FALLBACK and (self.target is None or self.target[0] == "pattern")
        return [(k, g, self.ground(c)) for k, g, c in self.aruco.detect(img, pats)], img

    def is_target(self, k, g):
        if self.target is None:
            return k is not None  # nothing to match: any decoded marker
        if self.target[0] == "key":
            return k == self.target[1]
        return same_pattern(self.target[1], g)

    def ground(self, c):
        """Ground position (xy) of an image point, camera straight down, from the drone's height."""
        h = max(self.v.alt, 0.5)
        up, right = -(c[1] - CAM_H / 2) / self.f * h, (c[0] - CAM_W / 2) / self.f * h
        a = math.radians(IMAGE_TOP_YAW)
        fwd = CAM_FORWARD + up * math.cos(a) + right * math.sin(a)
        left = up * math.sin(a) - right * math.cos(a)
        y = self.v.yaw  # clockwise from north
        return self.pos() + fwd * np.array([math.sin(y), math.cos(y)]) + left * np.array([-math.cos(y), math.sin(y)])

    def save(self, img, name):
        if img is not None:
            cv2.imwrite(os.path.join(LOG_DIR, f"{time.strftime('%H%M%S')}_{name}.jpg"), img)

    # -- moves
    def fly(self, xy, alt, yaw=None, tol=0.7, timeout=120.0, on_frame=None, quiet=False):
        """Go to xy at alt; on_frame(markers, img) may return a value to stop early (returned)."""
        lat, lon = self.fr.ll(xy)
        t0, t_send = time.monotonic(), 0.0
        while time.monotonic() - t0 < timeout:
            self.check()
            if time.monotonic() - t_send > 0.5:
                self.v.goto(lat, lon, alt, yaw)
                t_send = time.monotonic()
            if on_frame:
                mk, img = self.markers()
                if img is not None:
                    r = on_frame(mk, img)
                    if r is not None:
                        return r
            if np.linalg.norm(self.pos() - xy) < tol and abs(self.v.alt - alt) < 0.4:
                return None
            time.sleep(0.02)
        if not quiet:
            log(f"   did not reach {np.round(xy, 1)} in {timeout:.0f} s, going on")
        return None

    def hover(self, secs, on_frame=None):
        return self.fly(self.pos(), self.v.alt, tol=-1.0, timeout=secs, on_frame=on_frame, quiet=True)

    # -- steps
    def start(self, auto_takeoff):
        v = self.v
        while v.lat is None:
            time.sleep(0.1)
        if auto_takeoff:
            log("auto take-off: GUIDED, arm, climb")
            if not v.set_mode("GUIDED"):
                raise SystemExit("could not switch to GUIDED")
            if not v.arm():
                raise SystemExit("arming failed (pre-arm checks? see QGC)")
            self.in_control = True
            v.takeoff(TAKEOFF_ALT)
            while v.alt < TAKEOFF_ALT * 0.9:
                if v.mode != "GUIDED":
                    raise PilotTookOver(v.mode)
                time.sleep(0.1)
        else:
            log("PILOT: arm and take off in LOITER over Target A, climb above 1.5 m, then switch to GUIDED. "
                "Switch back to LOITER at any time to take over.")
            while not (v.armed and v.mode == "GUIDED" and v.alt > 1.5):
                time.sleep(0.1)
        self.in_control = True
        self.t0 = time.monotonic()
        log(f"=== mission started, logs and pictures in {LOG_DIR} ===")

    def read_target_a(self):
        ta = self.fr.xy(*TARGET_A) if TARGET_A else self.pos()
        self.ta = ta
        log(f"1/4 read Target A at {np.round(ta, 1)} m (from fence corner 1)")
        reads, grids, best, pats, far = collections.Counter(), collections.Counter(), {}, {}, collections.Counter()

        def on_frame(mk, img):
            for k, g, p in mk:
                if np.linalg.norm(p - ta) > 3.0:
                    far[k or "grid"] += 1
                    continue
                if k is not None:
                    reads[k] += 1
                    best[k] = img
                if g is not None:
                    c = canon(g)
                    grids[c] += 1
                    pats[c], best[c] = g, img
            if reads and reads.most_common(1)[0][1] >= SCAN_READS:
                return True
            # nothing decodes but one grid is read again and again: no need to wait out SCAN_TIME
            if not reads and grids and grids.most_common(1)[0][1] >= 2 * SCAN_READS:
                return True

        self.target = ("pattern", None) if PATTERN_FALLBACK else None  # read grids while hovering
        for alt in [SCAN_ALT] + [a for a in SCAN_RETRY_ALTS if a < SCAN_ALT]:
            log(f"   looking at {alt} m")
            self.fly(ta, alt)
            self.save(self.cam.latest()[0], f"target_A_view_{alt:g}m")  # what the camera saw, read or not
            if self.hover(SCAN_TIME, on_frame):
                break
        if far:
            log(f"   seen more than 3 m from Target A (ignored): {dict(far)}")
        if reads and reads.most_common(1)[0][1] >= SCAN_READS:
            k = reads.most_common(1)[0][0]
            self.target = ("key", k)
            log(f"   Target A is {k} ({reads[k]} reads)")
            self.save(best[k], "target_A")
        elif grids and grids.most_common(1)[0][1] >= SCAN_READS:
            c, n = grids.most_common(1)[0]
            self.target = ("pattern", pats[c])
            log(f"   Target A did not decode as ArUco: matching its {c[0]}x{c[0]} grid ({n} reads)\n"
                + "\n".join("      " + "".join("#" if b == 0 else "." for b in row) for row in pats[c][1]))
            self.save(best[c], "target_A_pattern")
        elif FALLBACK_KEY:
            self.target = ("key", FALLBACK_KEY)
            log(f"   Target A not read (ids {dict(reads)}, grids {len(grids)}) -> searching for {FALLBACK_KEY}")
        elif ANY_MARKER_IF_UNREAD:
            self.target = None
            log(f"   Target A not read (ids {dict(reads)}, grids {len(grids)}) -> any decoded marker")
        else:
            raise Abort(f"Target A not read (ids {dict(reads)}, grids {len(grids)}); pictures in {LOG_DIR}")

    def search(self):
        spacing = 2 * SEARCH_ALT * math.tan(math.radians(CAM_HFOV_DEG) / 2) * READABLE * (1 - LANE_OVERLAP)
        lanes = lawnmower(self.fence, self.pos(), spacing)
        log(f"2/4 lawn-mower: {len(lanes)} lanes {spacing:.1f} m apart at {SEARCH_ALT} m, "
            f"{sum(np.linalg.norm(b - a) for a, b in lanes):.0f} m of lanes")
        seen = collections.deque(maxlen=CONFIRM)

        def on_frame(mk, img):
            hits = [p for k, g, p in mk if self.is_target(k, g) and np.linalg.norm(p - self.ta) > 3.0]
            seen.append(hits[0] if hits else None)
            if hits and len(seen) == CONFIRM and all(s is not None for s in seen):
                self.save(img, "code_seen")
                return np.mean(seen, axis=0)

        a, _ = lanes[0]
        self.v.speed(TRANSIT_SPEED)
        log("   to the first lane")
        r = self.fly(a, SEARCH_ALT)
        self.searching = True
        self.v.speed(SEARCH_SPEED)
        for i, (a, b) in enumerate(lanes):
            d = b - a
            yaw = None
            if np.linalg.norm(d) > 0.5:  # image top along the lane, so the image width is across it
                yaw = (math.atan2(d[0], d[1]) + math.radians(IMAGE_TOP_YAW) + math.pi) % (2 * math.pi) - math.pi
            log(f"   lane {i + 1}/{len(lanes)}")
            for p in (a, b):
                seen.clear()
                r = self.fly(p, SEARCH_ALT, yaw=yaw, timeout=60.0, on_frame=on_frame)
                if r is not None:
                    log(f"   code seen at {np.round(r, 1)} m")
                    return r
        return None

    def centre(self, est, alt):
        for i in range(CENTRE_TRIES):
            self.fly(est, alt, tol=0.3, timeout=20.0)
            got = []

            def on_frame(mk, img):
                got.extend(p for k, g, p in mk if self.is_target(k, g))
                if len(got) >= 5:
                    return True

            if not self.hover(3.0, on_frame):
                log("   code not in view after moving - using the last estimate")
                return est
            est = np.median(np.array(got), axis=0)  # ground() already allows for the camera on the nose
            err = np.linalg.norm(est - self.pos())
            log(f"   try {i + 1}: drone centre {err:.2f} m from the code")
            if err < CENTRE_TOL:
                break
        return est

    def land_on(self, est):
        log("3/4 landing on the code")
        for alt in [SEARCH_ALT] + DESCENT_STEPS:
            log(f"   centring at {alt} m")
            est = self.centre(est, alt)
        self.fly(est, DESCENT_STEPS[-1], tol=0.2, timeout=10.0)
        self.save(self.cam.latest()[0], "over_code")
        log("   LAND")
        if not self.v.set_mode("LAND"):
            raise Abort("could not switch to LAND")
        t0 = time.monotonic()
        while self.v.armed:  # LAND disarms on touch-down
            if self.v.mode != "LAND":
                raise PilotTookOver(self.v.mode)
            if time.monotonic() - t0 > LAND_TIMEOUT:
                raise PilotTookOver(f"LAND, still armed after {LAND_TIMEOUT:.0f} s")
            time.sleep(0.1)
        self.in_control = False
        d = np.linalg.norm(self.pos() - est)
        log(f"   landed {d:.2f} m from the code estimate")

    def release(self):
        log("4/4 payload")
        if PAYLOAD_SERVO is None:
            log("   PAYLOAD_SERVO not set - no servo moved")
        else:
            self.v.servo(PAYLOAD_SERVO, PAYLOAD_PWM_RELEASE)
            log(f"   servo {PAYLOAD_SERVO} -> {PAYLOAD_PWM_RELEASE} us")
        time.sleep(PAYLOAD_WAIT)

    def home(self):
        log("   back up and RTL")
        if not (self.v.set_mode("GUIDED") and self.v.arm()):
            raise PilotTookOver("could not re-arm on the ground: fly it back manually")
        self.in_control = True
        self.v.takeoff(TAKEOFF_ALT)
        t0 = time.monotonic()
        while self.v.alt < TAKEOFF_ALT * 0.9 and time.monotonic() - t0 < 20.0:
            if self.v.mode != "GUIDED":
                raise PilotTookOver(self.v.mode)
            time.sleep(0.1)
        self.v.set_mode("RTL")

    def run(self, auto_takeoff):
        """True when the drone is down on the code (no RTL wanted), False -> RTL."""
        self.start(auto_takeoff)
        self.read_target_a()
        est = self.search()
        if est is None:
            log("   searched the whole zone, code not found")
            return False
        self.land_on(est)
        self.release()
        if RTL_AFTER_DROP:
            self.home()
        return True


def bench(cam, v):
    """Ground check: markers seen, and where they would be (metres east/north of the drone)."""
    m = Mission(v, cam)
    log("bench: show a marker to the camera; Ctrl-C to stop")
    while True:
        mk, _ = m.markers()
        for k, g, p in mk:
            d = p - m.pos()
            name = k or f"grid {g[0]}x{g[0]} " + "/".join("".join("#" if b == 0 else "." for b in r) for r in g[1])
            log(f"   {name}: {d[0]:+.2f} m east, {d[1]:+.2f} m north of the drone (heading {math.degrees(v.yaw):.0f} deg, "
                f"alt {v.alt:.1f} m)")
        time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connection", default=CONNECTION)
    ap.add_argument("--baud", type=int, default=BAUD)
    ap.add_argument("--camera", default=CAMERA)
    ap.add_argument("--auto-takeoff", action="store_true", help="arm and take off from the script")
    ap.add_argument("--bench", action="store_true", help="no flying: print markers and their position")
    ap.add_argument("--servo", action="store_true", help="no flying: payload servo high for 2 s, then low")
    a = ap.parse_args()
    signal.signal(signal.SIGHUP, signal.SIG_IGN)  # keep flying if the SSH session drops

    if a.servo:
        v = Vehicle(a.connection, a.baud)
        log(f"servo {PAYLOAD_SERVO} -> {PAYLOAD_PWM_RELEASE} (drop)")
        v.servo(PAYLOAD_SERVO, PAYLOAD_PWM_RELEASE)
        time.sleep(2.0)
        log(f"servo {PAYLOAD_SERVO} -> {PAYLOAD_PWM_HOLD} (hold)")
        v.servo(PAYLOAD_SERVO, PAYLOAD_PWM_HOLD)
        time.sleep(0.5)
        return

    cam = Camera(a.camera)
    v = Vehicle(a.connection, a.baud)
    if a.bench:
        try:
            bench(cam, v)
        except KeyboardInterrupt:
            return
    m = Mission(v, cam)
    try:
        if m.run(a.auto_takeoff):
            log("=== done: payload delivered ===")
            return
        log("=== code not found: RTL ===")
    except PilotTookOver as e:
        log(f"=== pilot took over (mode {e}): the script stops sending ===")
        return
    except (Abort, Exception, KeyboardInterrupt) as e:
        log(f"=== stopped: {type(e).__name__}: {e} -> RTL ===")
    if v.mode != "RTL" and m.in_control and v.armed:
        v.set_mode("RTL")
    log(f"mode {v.mode}")


if __name__ == "__main__":
    main()
