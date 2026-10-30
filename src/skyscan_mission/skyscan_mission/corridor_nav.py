"""Corridor flight from the obstacle range sensors (no ground truth).

CorridorMap is an occupancy grid in the frame of one corridor, filled from single-ray range
readings, and a lane planner on it. No ROS here: demo_mission feeds it readings and flies its plans.

Frame: `a` = metres along the axis from the mouth (into the corridor), `l` = metres to the left of
the axis. A cell is free only once a ray has passed through it (or the drone has been there),
occupied once rays end in it; anything else is unknown and planned around like an obstacle.
"""
import math

import numpy as np


class CorridorMap:
    HIT, MISS, LO, HI = 0.9, -0.4, -2.0, 3.5   # log-odds
    OCC, FREE = 0.5, -0.3                      # thresholds

    def __init__(self, mouth, axis, width, length, cell=0.1, pad_along=4.0, pad_lat=1.0):
        self.p0 = np.asarray(mouth, float)
        self.u = np.asarray(axis, float) / np.linalg.norm(axis)
        self.v = np.array([-self.u[1], self.u[0]])
        self.width, self.length, self.cell = width, length, cell
        self.a_min, self.l_min = -pad_along, -width / 2 - pad_lat
        self.na = int(math.ceil((length + 2 * pad_along) / cell))
        self.nl = int(math.ceil((width + 2 * pad_lat) / cell))
        self.lo = np.zeros((self.na, self.nl))

    # ------------------------------------------------------------------ frames
    def to_local(self, xy):
        d = np.asarray(xy, float)[:2] - self.p0
        return float(d @ self.u), float(d @ self.v)

    def to_world(self, a, l):
        return self.p0 + self.u * a + self.v * l

    def _idx(self, a, l):
        """Cell indices of (arrays of) a, l; -1 where outside the grid."""
        i = np.floor((np.asarray(a) - self.a_min) / self.cell).astype(int)
        j = np.floor((np.asarray(l) - self.l_min) / self.cell).astype(int)
        out = (i < 0) | (i >= self.na) | (j < 0) | (j >= self.nl)
        return np.where(out, -1, i), np.where(out, -1, j)

    # ------------------------------------------------------------------ mapping
    def add_ray(self, origin_xy, dir_xy, rng, max_range):
        """One range reading from origin along dir (world frame). rng = None (or >= max_range): no echo,
        so the ray is free up to max_range."""
        a0, l0 = self.to_local(origin_xy)
        d = np.asarray(dir_xy, float)
        da, dl = float(d @ self.u), float(d @ self.v)
        hit = rng is not None and math.isfinite(rng) and rng < max_range - 1e-3
        end = rng if hit else max_range
        s = np.arange(0.0, max(end - self.cell, 0.0), self.cell / 2)
        i, j = self._idx(a0 + s * da, l0 + s * dl)
        ok = i >= 0
        cells = set(zip(i[ok].tolist(), j[ok].tolist()))
        if hit:
            hi, hj = self._idx(a0 + rng * da, l0 + rng * dl)
            if hi >= 0:
                cells.discard((int(hi), int(hj)))
                self.lo[hi, hj] = min(self.HI, self.lo[hi, hj] + self.HIT)
        for c in cells:
            self.lo[c] = max(self.LO, self.lo[c] + self.MISS)

    def mark_body(self, xy, radius):
        """The drone is here, so nothing is within its radius."""
        a, l = self.to_local(xy)
        r = int(math.ceil(radius / self.cell))
        g = np.arange(-r, r + 1) * self.cell
        A, L = np.meshgrid(a + g, l + g, indexing="ij")
        inside = (A - a) ** 2 + (L - l) ** 2 <= radius ** 2
        i, j = self._idx(A[inside], L[inside])
        ok = i >= 0
        self.lo[i[ok], j[ok]] = np.minimum(self.lo[i[ok], j[ok]], self.FREE - 0.1)

    def occupied_points(self):
        i, j = np.nonzero(self.lo > self.OCC)
        return np.c_[self.a_min + (i + 0.5) * self.cell, self.l_min + (j + 0.5) * self.cell]

    # ------------------------------------------------------------------ planning
    def segment_ok(self, a0, l0, a1, l1, radius):
        """Can a disc of `radius` move straight from (a0, l0) to (a1, l1)? Checks the half of the disc
        facing the way it moves (the trailing half was checked earlier or is where we came from)."""
        d = np.array([a1 - a0, l1 - l0])
        n = float(np.linalg.norm(d))
        if n < 1e-6:
            return True
        d /= n
        r = int(math.ceil(radius / self.cell))
        g = np.arange(-r, r + 1) * self.cell
        GA, GL = np.meshgrid(g, g, indexing="ij")
        keep = (GA ** 2 + GL ** 2 <= radius ** 2) & (GA * d[0] + GL * d[1] >= 0)
        oa, ol = GA[keep], GL[keep]
        s = np.r_[np.arange(0.0, n, self.cell / 2), n]
        A = (a0 + s * d[0])[:, None] + oa[None, :]
        L = (l0 + s * d[1])[:, None] + ol[None, :]
        i, j = self._idx(A, L)
        if (i < 0).any():
            return False
        return bool((self.lo[i, j] < self.FREE).all())

    def plan(self, a0, l0, radius, step, a_end):
        """Best next move from (a0, l0): (lane l, along a) to sidestep to l, then fly along it to a.
        Prefers the most progress (up to `step`, never past a_end), then the lane farthest from anything
        mapped, then the smallest sidestep. None if no lane gets ahead at all."""
        a_goal = min(a0 + step, a_end)
        lanes = np.arange(-self.width / 2, self.width / 2 + 1e-9, self.cell)
        occ = self.occupied_points()
        cands = []
        for l in lanes:
            if not self.segment_ok(a0, l0, a0, l, radius):
                continue
            a = a0
            while a < a_goal - 1e-9:
                nxt = min(a + 2 * self.cell, a_goal)
                if not self.segment_ok(a, l, nxt, l, radius):
                    break
                a = nxt
            cands.append((a - a0, float(l), a))
        if not cands:
            return None
        best = max(c[0] for c in cands)
        if best < self.cell:
            return None

        def clearance(c):
            if len(occ) == 0:
                return 1.0
            near = occ[(occ[:, 0] > a0 - radius) & (occ[:, 0] < c[2] + radius)]
            return min(1.0, float(np.min(np.abs(near[:, 1] - c[1])))) if len(near) else 1.0

        good = [c for c in cands if c[0] >= best - 2 * self.cell]
        c = max(good, key=lambda c: (round(clearance(c), 1), -abs(c[1] - l0)))
        return c[1], c[2]


def corridor_frame(c):
    h = math.radians(c.get("heading", 0.0))
    u = np.array([math.cos(h), math.sin(h)])
    return np.array(c["start"][:2], float), u, np.array([-u[1], u[0]])


def corridor_path(c, alt, reverse, margin, clearance):
    """Waypoints through a corridor of KNOWN layout (arena.yaml style), threading the free gap beside
    each obstacle. Used by phase p7 to test line tracking; the mission maps corridors with CorridorMap."""
    p0, u, v = corridor_frame(c)
    w, L = c["width"], c["length"]
    pts = []  # (along, lateral)
    for ob in c.get("obstacles", []) or []:
        d, half_t = ob["depth"], ob.get("thickness", 0.4) / 2
        if ob["side"] == "left":   # obstacle covers [w/2-d, w/2]; gap is [-w/2, w/2-d]
            lat = (-w / 2 + (w / 2 - d)) / 2
        else:                      # obstacle covers [-w/2, -w/2+d]; gap is [-w/2+d, w/2]
            lat = ((-w / 2 + d) + w / 2) / 2
        for a in (ob["along"] - half_t - clearance, ob["along"], ob["along"] + half_t + clearance):
            pts.append((a, lat))
    pts.sort(reverse=reverse)
    ends = [(-margin, 0.0), (L + margin, 0.0)]
    if reverse:
        ends = ends[::-1]
    pts = [ends[0]] + pts + [ends[1]]
    return [np.r_[p0 + u * a + v * lat, alt] for a, lat in pts]
