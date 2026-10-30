"""The phased tests. Each is `name(r, p)`: r = PhaseRunner (runner.py), p = its parameters
from config/phases.yaml. A test PASSes only if every r.expect(name, ok, value) holds and
nothing aborted. Positions go through r.goto(dx, dy, alt): forward / left / height relative
to the take-off point and heading.

To add a phase: write the function, register it in PHASES (with whether it flies), add its
parameters to config/phases.yaml and a row to README.md. Keep phases thin: anything the
mission also needs (flight helpers, perception, drivers) belongs in skyscan_mission.
"""
import math
import time

import numpy as np

from skyscan_mission.corridor_nav import corridor_path


def xtrack(points, a, b):
    """Max horizontal distance (m) of points from the segment a-b; inf if there are no points."""
    pts = np.asarray(points, float).reshape(-1, 3)[:, :2]
    if len(pts) == 0:
        return float("inf")
    a, b = np.asarray(a[:2], float), np.asarray(b[:2], float)
    d = b - a
    s = np.clip((pts - a) @ d / max(float(d @ d), 1e-9), 0.0, 1.0)
    return float(np.max(np.linalg.norm(pts - (a + s[:, None] * d), axis=1)))


def p0_preflight(r, p):
    """Props off, no arming: pose, FC state, EKF, camera and range sensors are alive."""
    t = p["timeout"]
    r.expect("pose_received", r.wait(lambda: r.v.pos is not None, t))
    r.expect("fc_state_received", r.wait(lambda: bool(r.v.fc_state), t))
    r.expect("disarmed", not r.v.fc_state.get("armed", False))
    r.expect("ekf_ok", r.wait(lambda: r.v.fc_state.get("ekf_ok", True), t))
    if p["camera"]:
        n0 = r.cam_frames
        r.expect("camera_frames", r.wait(lambda: r.cam_frames > n0 + 3, t), r.cam_frames - n0)
    for topic in p.get("range_topics") or []:
        r.expect(f"range {topic}", r.wait(lambda tp=topic: r.range(tp) is not None, t), r.range(topic))
    r.v.gimbal(-90.0)
    r.sleep(2.0)
    r.v.gimbal(0.0)
    r.note("gimbal was commanded straight down, then forward: confirm by eye")


def p1_hover(r, p):
    """Take off, hold position, land: position and altitude hold."""
    r.takeoff(p["alt"])
    target = r.goto(0.0, 0.0, p["alt"], settle=1.0, speed_tol=0.3)
    pts = r.hold(p["hold"])
    r.expect("samples", len(pts) > 0, len(pts))
    if len(pts):
        drift = float(np.max(np.linalg.norm(pts[:, :2] - target[:2], axis=1)))
        dz = float(np.max(np.abs(pts[:, 2] - target[2])))
        r.expect("max_drift_m", drift <= p["max_drift"], round(drift, 3))
        r.expect("max_alt_err_m", dz <= p["max_alt_err"], round(dz, 3))


def p2_box(r, p):
    """Fly a square with the speed-limited carrot (as in the corridor): line tracking."""
    a, s = p["alt"], p["side"]
    r.takeoff(a)
    prev = r.goto(0.0, 0.0, a, settle=1.0, speed_tol=0.3)
    worst = 0.0
    for dx, dy in ((s, 0.0), (s, s), (0.0, s), (0.0, 0.0)):
        t0 = time.monotonic()
        nxt = r.goto(dx, dy, a, speed=p["speed"], tol=0.3)
        e = xtrack(r.trail_since(t0), prev, nxt)
        r.metric(f"xtrack_to_{dx:g}_{dy:g}_m", round(e, 3))
        worst, prev = max(worst, e), nxt
    r.expect("max_xtrack_m", worst <= p["max_xtrack"], round(worst, 3))


def p3_marker_read(r, p):
    """ArUco 'understanding': fraction of camera frames in which the marker is read, and how many reads
    give a wrong pattern (fly: false = bench)."""
    r.v.gimbal(-90.0)
    if r.flies:
        r.takeoff(p["alt"])
        r.goto(*p["marker_offset"], p["alt"], settle=2.0, speed_tol=0.2)
    else:
        r.note("bench: hold the camera 2-4 m above the printed marker for the whole window")
        r.sleep(3.0)
    f0, t0 = r.cam_frames, time.monotonic()
    r.sleep(p["window"])
    frames = r.cam_frames - f0
    dets = r.markers_since(t0)
    want = p.get("expect_key")
    good = {d["t"] for d in dets if not want or d["key"] == want}  # one image stamp per frame read
    rate = len(good) / frames if frames else 0.0
    r.metric("patterns", sorted({d["key"] for d in dets}))
    r.expect("camera_frames", frames > 0, frames)
    r.expect("read_rate", rate >= p["min_rate"], round(rate, 3))
    if want:  # accuracy: reads that gave another pattern
        wrong = sum(d["key"] != want for d in dets) / len(dets) if dets else 0.0
        r.expect("wrong_read_rate", wrong <= p["max_wrong_rate"], round(wrong, 3))


def p3b_marker_fetch(r, p):
    """Hover, fly straight ahead until an ArUco marker is read, confirm its pattern, send it to the laptop,
    come back."""
    r.v.gimbal(p["camera_pitch"])
    r.takeoff(p["alt"])
    r.goto(0.0, 0.0, p["alt"], settle=1.0, speed_tol=0.3)
    r.hold(p["hover"])
    yaw = r.heading(p["heading"])
    fwd = np.array([math.cos(yaw), math.sin(yaw)])
    start = r.v.pos.copy()
    want = p.get("expect_key") or None
    t0 = time.monotonic()
    # carrot along the heading at `speed`; stop as soon as a marker is read
    text, k, t_prev = None, 0.0, time.monotonic()
    while k < p["max_distance"]:
        r.check()
        reads = [d["key"] for d in r.markers_since(t0) if not want or d["key"] == want]
        if reads:
            text = reads[0]
            break
        now = time.monotonic()
        k = min(p["max_distance"], k + p["speed"] * (now - t_prev))
        t_prev = now
        r.v.set_position(np.r_[start[:2] + fwd * k, start[2]], yaw)
        time.sleep(0.05)
    travelled = float(np.linalg.norm(r.v.pos[:2] - start[:2]))
    r.v.set_position(r.v.pos, yaw)  # stop here
    if text is None:  # reached max_distance: hover a moment in case it was just coming into view
        r.sleep(2.0)
        reads = [d["key"] for d in r.markers_since(t0) if not want or d["key"] == want]
        text = reads[0] if reads else None
    if text is not None:
        # hold and keep reading for `confirm` s; report the pattern read most often
        r.sleep(p["confirm"])
        reads = [d["key"] for d in r.markers_since(t0) if not want or d["key"] == want]
        text = max(set(reads), key=reads.count)
        r.send_text(text)
        r.metric("pattern", text)
        r.metric("reads", len(reads))
    r.metric("found_after_m", round(travelled, 2))
    r.expect("marker_read", text is not None, text)
    # come back to the start point, facing the way we flew out (the runner then lands / holds)
    r.goto(0.0, 0.0, p["alt"], heading=p["heading"], tol=0.3, speed=p["speed"])


def p4_marker_locate(r, p):
    """ArUco 'locating': map position from the detector vs the measured position, from several viewpoints."""
    qx, qy = p["marker_offset"]
    truth = r.at(qx, qy, 0.0)[:2]
    want = p.get("expect_key")
    r.v.gimbal(-90.0)
    r.takeoff(p["viewpoints"][0][2])
    errs = []
    for dx, dy, alt in p["viewpoints"]:
        r.goto(qx + dx, qy + dy, alt, settle=1.0, speed_tol=0.2)
        t0 = time.monotonic()
        r.sleep(p["window"])
        pts = [d["world"] for d in r.markers_since(t0) if d["world"] and (not want or d["key"] == want)]
        e = float(np.linalg.norm(np.median(pts, axis=0) - truth)) if pts else None
        r.metric(f"error_m_at_{dx:g}_{dy:g}_{alt:g}", None if e is None else round(e, 3))
        if e is not None:
            errs.append(e)
    r.expect("seen_from_every_viewpoint", len(errs) == len(p["viewpoints"]), len(errs))
    if errs:
        r.expect("max_error_m", max(errs) <= p["max_error"], round(max(errs), 3))


def p5_obstacle_stop(r, p):
    """Fly slowly at an obstacle; stop when the range sensor reads < stop_distance, never closer than min_clearance."""
    topic = p["range_topic"]
    r.takeoff(p["alt"])
    r.goto(*p["start"], p["alt"], heading=p["heading"], settle=1.0, speed_tol=0.2)
    r.expect("sensor_live", r.wait(lambda: r.range(topic) is not None, 3.0))
    yaw = r.heading(p["heading"])
    fwd = np.array([math.cos(yaw), math.sin(yaw)])
    z = r.at(0.0, 0.0, p["alt"])[2]
    start = r.v.pos.copy()
    stopped, closest = False, float("inf")
    while np.linalg.norm(r.v.pos[:2] - start[:2]) < p["max_travel"]:
        rng = r.range(topic)
        if rng is None:
            r.fail(f"{topic} went silent")
        closest = min(closest, rng)
        if rng < p["stop_distance"]:
            stopped = True
            break
        r.v.set_velocity([*(p["speed"] * fwd), 0.8 * (z - r.v.pos[2])])
        r.sleep(0.05)
    here = r.v.pos.copy()
    r.v.set_position([here[0], here[1], z], yaw)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:  # watch the overshoot while braking
        rng = r.range(topic)
        closest = min(closest, rng if rng is not None else closest)
        r.sleep(0.05)
    r.metric("travelled_m", round(float(np.linalg.norm(here[:2] - start[:2])), 2))
    r.expect("stopped_on_sensor", stopped)
    r.expect("min_range_m", closest >= p["min_clearance"], round(closest, 3))


def p6_winch(r, p):
    """Lower the payload, detect touchdown, release, reel in (fly: false = bench, drone on a stand)."""
    if r.flies:
        r.takeoff(p["alt"])
        r.goto(*p["drop_offset"], p["alt"], settle=2.0, speed_tol=0.15)
    n_ev = len(r.v.events)
    r.v.winch_length(p["line_length"])
    down = r.wait(lambda: r.v.winch.get("payload_on_ground"), p["timeout"])
    r.expect("touchdown_detected", down)
    if down and p["release"]:
        r.sleep(0.5)
        r.expect("released", r.v.release_payload())
    r.v.winch_length(0.0)
    up = r.wait(lambda: r.v.winch.get("length", 99.0) < 0.2, p["timeout"])
    r.expect("reeled_in", up, r.v.winch.get("length"))
    for e in r.v.events[n_ev:]:
        if e.get("type") == "delivery":
            r.metric("delivery", e["summary"])


def p7_corridor(r, p):
    """Fly a corridor low, threading its obstacles: line tracking and (sim) no contact."""
    c = r.corridor(p["corridor"])
    z = r.at(0.0, 0.0, p["alt"])[2]
    path = corridor_path(c, z, p["reverse"], p["margin"], p["clearance"])
    yaw = math.radians(c.get("heading", 0.0)) + (math.pi if p["reverse"] else 0.0)
    n_ev = len(r.v.events)
    r.takeoff(p["alt"])
    prev = r.goto_map(path[0], yaw, tol=0.3, settle=1.0, speed_tol=0.3)
    worst = 0.0
    for wp in path[1:]:
        t0 = time.monotonic()
        r.goto_map(wp, yaw, tol=0.4, speed=p["speed"])
        worst, prev = max(worst, xtrack(r.trail_since(t0), prev, wp)), wp
    r.expect("max_xtrack_m", worst <= p["max_xtrack"], round(worst, 3))
    if r.target == "sim":
        hits = [e for e in r.v.events[n_ev:] if e.get("type") == "collision"]
        r.expect("no_collisions", not hits, [h["hit"] for h in hits])


# name -> (function, flies). Order = the order to pass them in (see README.md).
PHASES = {
    "p0_preflight": (p0_preflight, False),
    "p1_hover": (p1_hover, True),
    "p2_box": (p2_box, True),
    "p3_marker_read": (p3_marker_read, True),
    "p3b_marker_fetch": (p3b_marker_fetch, True),
    "p4_marker_locate": (p4_marker_locate, True),
    "p5_obstacle_stop": (p5_obstacle_stop, True),
    "p6_winch": (p6_winch, True),
    "p7_corridor": (p7_corridor, True),
}
