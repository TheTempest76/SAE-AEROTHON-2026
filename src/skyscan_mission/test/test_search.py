"""The search planner keeps clear of no-fly zones: search.py lanes + RedMap, and the mission's
red-aware transit planner (DemoMission._plan), with the zone preloaded as the mission does it."""
import itertools
import math
from types import SimpleNamespace

import numpy as np
import pytest

from skyscan_mission.demo_mission import DemoMission
from skyscan_mission.search import DeliveryZone, RedMap

RED = {"center": [42.9, 2.4], "size": [3.048, 3.048], "yaw": 0.0}   # arena.yaml / mission.yaml
TARGETS = [[22.2, 10.6], [48.8, 11.0], [23.0, -3.2], [32.6, -11.1], [43.4, -7.9]]
CORRIDOR_EXITS = [[17.0, 2.5], [17.0, -2.5]]
BUFFER, MARGIN = 1.5, 2.0
TOL = 0.25   # grid resolution (0.2 m) + rounding


def dist_to_rect(p, z):
    d = np.asarray(p, float) - z["center"]
    dx, dy = max(abs(d[0]) - z["size"][0] / 2, 0), max(abs(d[1]) - z["size"][1] / 2, 0)
    return math.hypot(dx, dy)


def min_clearance(pts, step=0.05):
    best = math.inf
    for p, q in zip(pts, pts[1:]):
        p, q = np.asarray(p[:2], float), np.asarray(q[:2], float)
        for t in np.linspace(0, 1, max(2, int(np.linalg.norm(q - p) / step) + 1)):
            best = min(best, dist_to_rect(p + (q - p) * t, RED))
    return best


def make_field(size):
    zone = DeliveryZone([[35.5 - size[0] / 2, -size[1] / 2], [35.5 + size[0] / 2, -size[1] / 2],
                         [35.5 + size[0] / 2, size[1] / 2], [35.5 - size[0] / 2, size[1] / 2]])
    red = RedMap(zone, BUFFER)
    m = SimpleNamespace(red=red, zone=zone, cfg={"no_fly": [dict(RED, name="red")], "no_fly_margin": MARGIN,
                                                 "red_zone": {"buffer": BUFFER}},
                        get_logger=lambda: SimpleNamespace(info=lambda *a: None), _update_red=lambda: None)
    DemoMission._preload_no_fly(m)
    return zone, red, m


@pytest.mark.parametrize("size,spacing,start", list(itertools.product(
    ([40.0, 30.0], [40.0, 40.0]), (4.0, 5.0, 8.0), CORRIDOR_EXITS)))
def test_lanes_keep_clear_and_every_lane_is_flown(size, spacing, start):
    zone, red, _ = make_field(size)
    frame, lanes = zone.lanes(zone.closest_corner(start), 4.0, spacing)
    c0, u, n = frame
    for t, lo, hi in lanes:
        pieces = red.free_intervals(frame, t, lo, hi)
        assert pieces, f"lane t={t} has no free piece"
        for a, b in pieces:
            assert min_clearance([c0 + u * a + n * t, c0 + u * b + n * t]) >= MARGIN - TOL


@pytest.mark.parametrize("a,b", [(t, e) for t in TARGETS for e in CORRIDOR_EXITS] +
                         [(e, t) for t in TARGETS for e in CORRIDOR_EXITS] + [(TARGETS[1], TARGETS[4])])
def test_transits_keep_clear(a, b):
    zone, red, m = make_field([40.0, 30.0])
    m.frame = zone.lanes(zone.closest_corner(a), 4.0, 5.0)[0]
    path = DemoMission._plan(m, np.array(a), np.array(b))
    assert path is not None
    assert min_clearance([np.array(a)] + [np.asarray(p) for p in path]) >= MARGIN - TOL
