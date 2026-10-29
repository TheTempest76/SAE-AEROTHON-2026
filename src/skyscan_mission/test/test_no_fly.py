"""No-fly routing: no planned leg may enter a no-fly zone grown by the margin.

    python3 -m pytest src/skyscan_mission/test/test_no_fly.py -q
"""
import itertools
import math

import numpy as np
import pytest

from skyscan_mission.demo_mission import search_path
from skyscan_mission.no_fly import NoFly, zone_polygon

RED = {"center": [42.9, 2.4], "size": [11.0, 7.6], "yaw": 0.0}   # arena.yaml / mission.yaml
FIELD_C = [35.5, 0.0]
TARGETS = [[22.2, 10.6], [48.8, 11.0], [23.0, -3.2], [32.6, -11.1], [43.4, -7.9]]
CORRIDOR_EXITS = [[17.0, 2.5], [17.0, -2.5]]


def dist_to_rect(p, z):
    """Distance from p to a (possibly rotated) rectangle; 0 inside."""
    a = math.radians(z.get("yaw", 0.0))
    d = np.asarray(p, float) - z["center"]
    lx, ly = d @ [math.cos(a), math.sin(a)], d @ [-math.sin(a), math.cos(a)]
    dx, dy = max(abs(lx) - z["size"][0] / 2, 0), max(abs(ly) - z["size"][1] / 2, 0)
    return math.hypot(dx, dy)


def min_clearance(pts, zones, step=0.05):
    """Smallest distance between the polyline (sampled every `step` m) and any zone."""
    best = math.inf
    for p, q in zip(pts, pts[1:]):
        p, q = np.asarray(p[:2], float), np.asarray(q[:2], float)
        n = max(2, int(np.linalg.norm(q - p) / step) + 1)
        for t in np.linspace(0, 1, n):
            best = min(best, min(dist_to_rect(p + (q - p) * t, z) for z in zones))
    return best


@pytest.mark.parametrize("size,spacing,start", list(itertools.product(
    ([40.0, 30.0], [40.0, 40.0]), (4.0, 5.0, 8.0), CORRIDOR_EXITS)))
def test_search_path_avoids_red_zone(size, spacing, start):
    nf = NoFly([RED], margin=2.0)
    path = search_path(FIELD_C, size, 4.0, spacing, 6.0, np.array(start), nf)
    pts = [np.array(start)] + [p[:2] for p in path]
    assert nf.path_clear(pts)
    assert min_clearance(pts, [RED]) >= 2.0 - 1e-6
    # the lanes still cover the whole field outside the zone: every lane y is visited
    ys = np.arange(FIELD_C[1] - size[1] / 2 + 4.0, FIELD_C[1] + size[1] / 2 - 4.0 + 1e-6, spacing)
    for y in ys:
        assert any(abs(p[1] - y) < 1e-6 for p in path), y


@pytest.mark.parametrize("a,b", [(t, e) for t in TARGETS for e in CORRIDOR_EXITS + [[0.0, 0.0]]] +
                         [(e, t) for t in TARGETS for e in CORRIDOR_EXITS])
def test_transits_avoid_red_zone(a, b):
    nf = NoFly([RED], margin=2.0)
    pts = [np.array(a)] + nf.route(a, b)
    assert np.allclose(pts[-1], b)
    assert min_clearance(pts, [RED]) >= 2.0 - 1e-6


def test_straight_through_is_detoured_and_short():
    nf = NoFly([RED], margin=2.0)
    a, b = [30.0, 2.4], [55.0, 2.4]          # dead centre through the zone
    pts = [np.array(a)] + nf.route(a, b)
    assert len(pts) == 4                       # a, two corners, b
    assert min_clearance(pts, [RED]) >= 2.0 - 1e-6


def test_start_inside_margin_escapes_first():
    nf = NoFly([RED], margin=2.0)
    a = [42.9, 6.2 + 1.0]                      # 1 m north of the zone edge: inside the margin
    pts = nf.route(a, [42.9, 14.0])
    assert not nf.blocked(pts[0])
    assert np.linalg.norm(pts[0] - a) < 1.2    # leaves by the nearest edge


def test_random_rotated_zones():
    rng = np.random.default_rng(1)
    for _ in range(300):
        zones = [{"center": rng.uniform(-20, 20, 2).tolist(), "size": rng.uniform(2, 10, 2).tolist(),
                  "yaw": float(rng.uniform(-90, 90))} for _ in range(int(rng.integers(1, 4)))]
        nf = NoFly(zones, margin=1.5)
        # skip overlapping grown zones (detour corners could fall inside a neighbour)
        if any(nf.blocked(v) for i, z in enumerate(zones) for v in zone_polygon(z, 1.5 + 0.01)):
            continue
        a, b = rng.uniform(-30, 30, 2), rng.uniform(-30, 30, 2)
        if nf.blocked(a) or nf.blocked(b):
            continue
        pts = [a] + nf.route(a, b)
        assert nf.path_clear(pts), (zones, a, b)
        assert np.allclose(pts[-1], b)
