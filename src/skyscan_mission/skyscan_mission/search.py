"""Delivery-zone geometry for the search: geofence polygon, lawn-mower lanes, red-zone map.

numpy + OpenCV only (no ROS), so it runs on the Jetson and can be tested on its own.

Frames: everything is in the map frame (ENU metres). Lanes use a per-search frame anchored at
the start corner: s = distance along the lanes, t = distance across them (into the zone).
"""
import math

import cv2
import numpy as np

EARTH_R = 6378137.0


def gps_to_local(latlon, origin):
    """[lat, lon] (deg) -> [east, north] (m) from origin [lat, lon]. Flat earth, fine over a field."""
    lat0, lon0 = map(math.radians, origin[:2])
    lat, lon = map(math.radians, latlon[:2])
    return [(lon - lon0) * math.cos(lat0) * EARTH_R, (lat - lat0) * EARTH_R]


def _line_intersect(p1, d1, p2, d2):
    """Intersection of lines p1 + a d1 and p2 + b d2."""
    a = np.linalg.solve(np.column_stack([d1, -d2]), p2 - p1)[0]
    return p1 + a * d1


class DeliveryZone:
    """Convex 4-corner geofence of the delivery zone. Corners may be given in any order."""

    def __init__(self, corners):
        P = np.asarray(corners, float)[:, :2]
        if len(P) != 4:
            raise ValueError(f"delivery zone needs 4 corners, got {len(P)}")
        c = P.mean(axis=0)
        self.corners = P[np.argsort(np.arctan2(P[:, 1] - c[1], P[:, 0] - c[0]))]  # counter-clockwise
        self.center = c

    @classmethod
    def from_config(cls, cfg):
        """cfg: {frame: local | gps, corners: [[x, y] | [lat, lon]] x 4, origin_gps: [lat, lon]}."""
        frame, corners = cfg.get("frame", "local"), cfg["corners"]
        if frame == "gps":
            if not cfg.get("origin_gps"):
                raise ValueError("delivery_zone.frame is gps: set delivery_zone.origin_gps to the take-off point")
            corners = [gps_to_local(c, cfg["origin_gps"]) for c in corners]
        elif frame != "local":
            raise ValueError(f"delivery_zone.frame must be local or gps, not {frame!r}")
        return cls(corners)

    def contains(self, xy, margin=0.0):
        """True if xy is inside and at least `margin` m from the edge (negative margin = tolerance)."""
        d = cv2.pointPolygonTest(self.corners.astype(np.float32), (float(xy[0]), float(xy[1])), True)
        return d >= margin

    def inset(self, margin):
        """Corners of the polygon shrunk by margin (convex: offset each edge inwards)."""
        P, n = self.corners, len(self.corners)
        lines = []
        for i in range(n):
            a, b = P[i], P[(i + 1) % n]
            d = (b - a) / np.linalg.norm(b - a)
            lines.append((a + np.array([-d[1], d[0]]) * margin, d))  # left normal = inwards (ccw)
        return np.array([_line_intersect(*lines[i - 1], *lines[i]) for i in range(n)])

    def closest_corner(self, xy):
        return int(np.argmin(np.linalg.norm(self.corners - np.asarray(xy[:2]), axis=1)))

    def lanes(self, corner, margin, spacing):
        """Lawn-mower lanes starting at `corner` (index), parallel to its longer adjacent edge.

        Returns (frame, lanes): frame = (origin, u, n) so that point(s, t) = origin + u s + n t,
        lanes = [(t, s_lo, s_hi)] ordered from the start corner across the zone.
        """
        P = self.corners
        c0, nxt, prv = P[corner], P[(corner + 1) % 4], P[corner - 1]
        e1, e2 = nxt - c0, prv - c0
        a = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
        u = a / np.linalg.norm(a)
        n = np.array([-u[1], u[0]])
        if (self.center - c0) @ n < 0:
            n = -n
        # lanes `margin` in from the zone's own extent across them (not the inset's vertices: on a skewed
        # zone those leave a wedge unseen); each lane covers its band of the zone, ends `margin` short of
        # the fence, never closer than 1 m
        ts = (P - c0) @ n
        t_lo, t_hi = float(ts.min()) + margin, float(ts.max()) - margin
        if t_hi < t_lo:
            t_lo = t_hi = float(ts.min() + ts.max()) / 2
        k = max(1, int(math.ceil((t_hi - t_lo) / spacing)))
        T = np.linspace(t_lo, t_hi, k + 1) if t_hi > t_lo else np.array([t_lo])
        edges = np.r_[ts.min(), (T[1:] + T[:-1]) / 2, ts.max()]
        Q = self.inset(min(1.0, margin))
        out = []
        for t, b0, b1 in zip(T, edges[:-1], edges[1:]):
            band = self._band_s(P, c0, u, n, b0, b1)
            s = self._chord(Q, c0, u, n, t)
            if band is None or s is None:
                continue
            lo, hi = max(s[0], band[0] + margin), min(s[1], band[1] - margin)
            if hi < lo:
                lo = hi = float(np.clip((band[0] + band[1]) / 2, s[0], s[1]))
            out.append((float(t), float(lo), float(hi)))
        return (c0, u, n), out

    @staticmethod
    def _band_s(P, c0, u, n, t0, t1):
        """s-range of the part of polygon P with t0 <= t <= t1, or None."""
        pts = [(p - c0) @ np.c_[u, n] for p in P]
        for lim, sign in ((t0, 1.0), (t1, -1.0)):  # clip to t >= t0, then t <= t1
            out = []
            for i in range(len(pts)):
                a, b = pts[i], pts[(i + 1) % len(pts)]
                ina, inb = sign * (a[1] - lim) >= -1e-9, sign * (b[1] - lim) >= -1e-9
                if ina:
                    out.append(a)
                if ina != inb:
                    out.append(a + (lim - a[1]) / (b[1] - a[1]) * (b - a))
            pts = out
            if not pts:
                return None
        ss = [p[0] for p in pts]
        return float(min(ss)), float(max(ss))

    @staticmethod
    def _chord(Q, c0, u, n, t):
        """s-range where the line {t = const} is inside polygon Q, or None."""
        ss = []
        for i in range(len(Q)):
            a, b = Q[i], Q[(i + 1) % len(Q)]
            ta, tb = (a - c0) @ n, (b - c0) @ n
            if abs(tb - ta) < 1e-9:
                if abs(ta - t) < 1e-6:
                    ss += [(a - c0) @ u, (b - c0) @ u]
                continue
            f = (t - ta) / (tb - ta)
            if -1e-9 <= f <= 1 + 1e-9:
                ss.append(((a + f * (b - a)) - c0) @ u)
        if len(ss) < 2:
            return None
        return float(min(ss)), float(max(ss))


class RedMap:
    """Occupancy grid of red (no-fly) zones seen by the camera, plus a safety buffer."""

    def __init__(self, zone, buffer, res=0.2, pad=15.0):
        lo, hi = zone.corners.min(axis=0) - pad, zone.corners.max(axis=0) + pad
        self.origin, self.res, self.buffer = lo, res, buffer
        self.shape = tuple(np.ceil((hi - lo)[::-1] / res).astype(int) + 1)  # rows = y, cols = x
        self.grid = np.zeros(self.shape, np.uint8)
        self._inflated = {}  # extra margin (m) -> grid dilated by buffer + extra

    def _cell(self, xy):
        return np.round((np.asarray(xy, float)[..., :2] - self.origin) / self.res).astype(int)

    def add_polygon(self, pts):
        pts = np.asarray(pts, float)
        if len(pts) < 3:
            return
        cv2.fillPoly(self.grid, [self._cell(pts).reshape(-1, 1, 2).astype(np.int32)], 1)
        self._inflated = {}

    @property
    def empty(self):
        return not self.grid.any()

    def inflated(self, extra=0.0):
        """Red grid dilated by buffer + extra metres."""
        if extra not in self._inflated:
            r = max(1, int(round((self.buffer + extra) / self.res)))
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
            self._inflated[extra] = cv2.dilate(self.grid, k)
        return self._inflated[extra]

    def blocked(self, xy, extra=0.0):
        c = self._cell(xy)
        if not (0 <= c[0] < self.shape[1] and 0 <= c[1] < self.shape[0]):
            return False
        return bool(self.inflated(extra)[c[1], c[0]])

    def first_block(self, a, b, step=None, extra=0.0):
        """Distance from a along a->b to the first blocked point, or None if the segment is clear."""
        a, b = np.asarray(a[:2], float), np.asarray(b[:2], float)
        L = float(np.linalg.norm(b - a))
        if self.empty:
            return None
        step = step or self.res / 2
        for s in np.arange(0.0, L + step, step):
            if self.blocked(a + (b - a) * min(s, L) / max(L, 1e-9), extra):
                return float(min(s, L))
        return None

    def clear(self, a, b, extra=0.0):
        return self.first_block(a, b, extra=extra) is None

    def nearest_red(self, xy):
        """Map xy of the red cell nearest xy, or None if no red is known."""
        ys, xs = np.nonzero(self.grid)
        if len(xs) == 0:
            return None
        pts = self.origin + np.c_[xs, ys] * self.res
        return pts[np.argmin(np.linalg.norm(pts - np.asarray(xy[:2]), axis=1))]

    def same_blob(self, p, q):
        """True if red cells p and q (map xy) belong to the same connected red region."""
        _, lab = cv2.connectedComponents(self.grid)
        (cp, rp), (cq, rq) = self._cell(p), self._cell(q)
        return lab[rp, cp] != 0 and lab[rp, cp] == lab[rq, cq]

    def ring(self, xy, offset):
        """Closed outline (N x 2 map xy, consistent winding) at buffer + offset around the red region
        nearest xy, and that region's centre; (None, None) if no red is known."""
        ref = self.nearest_red(xy)
        if ref is None:
            return None, None
        _, lab = cv2.connectedComponents(self.grid)
        c = self._cell(ref)
        blob = (lab == lab[c[1], c[0]]).astype(np.uint8)
        r = max(1, int(round((self.buffer + offset) / self.res)))
        grown = cv2.dilate(blob, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))
        cnts, _ = cv2.findContours(grown, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cnt = max(cnts, key=cv2.contourArea).reshape(-1, 2)
        ys, xs = np.nonzero(blob)
        return self.origin + cnt * self.res, self.origin + np.array([xs.mean(), ys.mean()]) * self.res

    def free_intervals(self, frame, t, s_lo, s_hi, min_len=1.0, gap=0.5):
        """Free [s0, s1] pieces of lane t between s_lo and s_hi (lane frame). Ends that meet a red
        zone stop `gap` m short of its buffer, so the drone can fly to them without tripping it."""
        out = []
        for a, b in self._free_raw(frame, t, s_lo, s_hi):
            a, b = (a + gap if a > s_lo + 1e-6 else a), (b - gap if b < s_hi - 1e-6 else b)
            if b - a >= min_len:
                out.append((a, b))
        return out

    def _free_raw(self, frame, t, s_lo, s_hi):
        c0, u, n = frame
        out, start, prev = [], None, s_lo
        ss = np.arange(s_lo, s_hi + 1e-9, self.res / 2)
        if len(ss) == 0 or ss[-1] < s_hi:
            ss = np.r_[ss, s_hi]
        for s in ss:
            free = not self.blocked(c0 + u * s + n * t)
            if free and start is None:
                start = s
            if not free and start is not None:
                out.append((start, prev))
                start = None
            prev = s
        if start is not None:
            out.append((start, prev))
        return [(float(a), float(b)) for a, b in out]

    def blobs(self):
        """(centre xy, size xy) of each connected red region seen so far, for logging."""
        n, _, stats, cents = cv2.connectedComponentsWithStats(self.grid)
        return [(self.origin + cents[i] * self.res, stats[i, 2:4] * self.res) for i in range(1, n)]
