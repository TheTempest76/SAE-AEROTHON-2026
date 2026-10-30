"""CorridorMap flown through the arena.yaml exit corridor with ray-cast range sensors (no ROS)."""
import math

import numpy as np
import pytest

from skyscan_mission.corridor_nav import CorridorMap

W, L = 3.505, 6.7056
BOARD = 1.0668                       # 3.5 ft boards against alternate walls
RADIUS, DRONE = 0.45, 0.30
SENSORS = [((0.205, 0.0), (1, 0)), ((0.0, 0.125), (0, 1)), ((0.0, -0.125), (0, -1))]
MAX = 4.0


def segments(boards, extra=()):
    """Walls and boards as 2D segments in the corridor frame (a, l)."""
    segs = [((0, W / 2), (L, W / 2)), ((0, -W / 2), (L, -W / 2))]
    for a, side in boards:
        s = 1 if side == "left" else -1
        segs.append(((a, s * W / 2), (a, s * (W / 2 - BOARD))))
    return segs + list(extra)


def cast(o, d, segs):
    best = None
    for p, q in segs:
        p, q = np.array(p, float), np.array(q, float)
        e = q - p
        den = d[0] * e[1] - d[1] * e[0]
        if abs(den) < 1e-12:
            continue
        w = p - o
        t = (w[0] * e[1] - w[1] * e[0]) / den
        u = (w[0] * d[1] - w[1] * d[0]) / den
        if 0 <= u <= 1 and 0 < t <= MAX and (best is None or t < best):
            best = t
    return best if best is not None else math.inf


def seg_dist(x, p, q):
    p, q = np.array(p, float), np.array(q, float)
    t = np.clip((x - p) @ (q - p) / ((q - p) @ (q - p)), 0, 1)
    return float(np.linalg.norm(x - (p + t * (q - p))))


def fly(boards, extra=(), mouth=(15.5, -2.5), heading=math.pi):
    """The mission loop of demo_mission._fly_corridor with a perfect vehicle. Returns the path (a, l)."""
    axis = np.array([math.cos(heading), math.sin(heading)])
    m = CorridorMap(mouth, axis, W, L)
    segs = segments(boards, extra)
    pos = np.array([-1.5, 0.0])  # corridor frame

    def read(yaw):  # yaw relative to the corridor axis
        R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        Rw = np.array([[math.cos(heading + yaw), -math.sin(heading + yaw)],
                       [math.sin(heading + yaw), math.cos(heading + yaw)]])
        for sp, sd in SENSORS:
            o, d = pos + R @ sp, R @ np.array(sd, float)
            m.add_ray(m.to_world(*o), Rw @ np.array(sd, float), cast(o, d, segs), MAX)

    def move(a1, l1):
        nonlocal pos
        tgt = np.array([a1, l1])
        while np.linalg.norm(tgt - pos) > 1e-6:
            if not m.segment_ok(pos[0], pos[1], a1, l1, RADIUS):
                return
            step = tgt - pos
            pos = pos + step * min(1.0, 0.05 / np.linalg.norm(step))
            path.append(pos.copy())
            m.mark_body(m.to_world(*pos), DRONE)
            read(0.0)

    a_end, path, swept = L + 1.5, [pos.copy()], False
    m.mark_body(m.to_world(*pos), RADIUS)  # as the mission: the start is in the open
    for _ in range(60):
        if pos[0] >= a_end - 0.3:
            break
        m.mark_body(m.to_world(*pos), DRONE)
        p = m.plan(pos[0], pos[1], RADIUS, 2.0, a_end)
        if (p is None or p[1] < min(pos[0] + 2.0, a_end) - 0.05) and not swept:
            for y in np.radians(np.r_[np.arange(0, -75, -3), np.arange(-75, 75, 3), np.arange(75, 0, -3)]):
                read(y)
            swept = True
            continue
        assert p is not None, f"stuck at {pos}"
        move(pos[0], p[0])
        move(p[1], p[0])
        swept = False
    return np.array(path), segs


@pytest.mark.parametrize("boards", [
    [(1.5, "right"), (3.35, "left"), (5.2, "right")],    # arena.yaml (measured from the west end)
    [(1.0, "left"), (2.6, "right"), (4.4, "left")],
    [],
])
def test_threads_the_boards(boards):
    # the drone enters from the field (east) mouth: along from there is L - along from the west end
    path, segs = fly([(L - a, "left" if s == "right" else "right") for a, s in boards])
    assert path[-1][0] >= L + 1.0, "did not get through"
    closest = min(seg_dist(x, p, q) for x in path for p, q in segs)
    assert closest > DRONE + 0.05, f"came within {closest:.2f} m of a wall or board"


def test_free_standing_board_in_the_middle():
    # the centre ray hits it head on: the drone must find a way round one side
    path, segs = fly([], extra=[((3.0, -BOARD / 2), (3.0, BOARD / 2))])
    assert path[-1][0] >= L + 1.0, "did not get through"
    closest = min(seg_dist(x, p, q) for x in path for p, q in segs)
    assert closest > DRONE + 0.05, f"came within {closest:.2f} m of a wall or board"
