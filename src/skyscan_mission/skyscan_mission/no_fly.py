"""No-fly zones (the red zone): keep every horizontal path out of them.

Each zone is a rectangle {center: [x, y], size: [sx, sy], yaw: deg} in the map frame, grown by
`margin` on every side (position error + corner cutting). Paths are straight lines between
waypoints, so a leg that would cross a zone is replaced by a detour along the grown rectangle's
edges, taking the shorter way round (preferring the side that stays inside `bounds`).
"""
import math

import numpy as np

EPS = 1e-6


def zone_polygon(z, margin=0.0):
    """Corners (counter-clockwise) of a zone rectangle grown by margin."""
    hx, hy = z["size"][0] / 2 + margin, z["size"][1] / 2 + margin
    a = math.radians(z.get("yaw", 0.0))
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    local = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]])
    return local @ R.T + np.array(z["center"][:2], float)


def _normals(poly):
    e = np.roll(poly, -1, axis=0) - poly
    return np.stack([e[:, 1], -e[:, 0]], axis=1)  # outward for a CCW polygon


def segment_hit(a, b, poly):
    """(t_in, t_out, entry edge, exit edge) where segment a->b passes through the polygon's interior,
    or None. Touching or running along an edge is not a hit."""
    d = b - a
    t_in, t_out, e_in, e_out = 0.0, 1.0, None, None
    for i, n in enumerate(_normals(poly)):
        num, den = n @ (a - poly[i]), n @ d
        if abs(den) < EPS:
            if num > -EPS:
                return None  # parallel to this edge and not strictly inside it
            continue
        t = (-EPS - num) / den
        if den < 0:      # moving inwards across this edge
            if t > t_in:
                t_in, e_in = t, i
        elif t < t_out:  # moving outwards
            t_out, e_out = t, i
        if t_in >= t_out:
            return None
    if t_out - t_in < EPS:
        return None
    return t_in, t_out, e_in, e_out


def inside(p, poly):
    return all(n @ (p - poly[i]) < -EPS for i, n in enumerate(_normals(poly)))


def path_length(pts):
    return float(sum(np.linalg.norm(np.subtract(q, p)) for p, q in zip(pts, pts[1:])))


class NoFly:
    def __init__(self, zones, margin=2.0, bounds=None):
        """zones: list of {center, size, yaw}; bounds: (xmin, xmax, ymin, ymax) of the flying area."""
        self.zones = list(zones or [])
        self.margin = margin
        self.polys = [zone_polygon(z, margin) for z in self.zones]
        self.bounds = bounds

    def blocked(self, p, margin=True):
        """True if p is inside a zone (grown by the margin unless margin=False)."""
        p = np.asarray(p[:2], float)
        polys = self.polys if margin else [zone_polygon(z) for z in self.zones]
        return any(inside(p, poly) for poly in polys)

    def _in_bounds(self, pts):
        if self.bounds is None:
            return True
        x0, x1, y0, y1 = self.bounds
        return all(x0 - EPS <= p[0] <= x1 + EPS and y0 - EPS <= p[1] <= y1 + EPS for p in pts)

    def escape(self, p):
        """Nearest point just outside the grown zone containing p (p itself if it is clear)."""
        p = np.asarray(p[:2], float)
        for poly in self.polys:
            if inside(p, poly):
                best = None
                for i, n in enumerate(_normals(poly)):
                    n = n / np.linalg.norm(n)
                    q = p - (n @ (p - poly[i])) * n + 0.05 * n
                    if best is None or np.linalg.norm(q - p) < np.linalg.norm(best - p):
                        best = q
                return best
        return p

    def route(self, a, b, _depth=0):
        """Waypoints (2D, excluding a, ending at b) from a to b that never cross a grown zone."""
        a, b = np.asarray(a[:2], float), np.asarray(b[:2], float)
        if _depth == 0 and self.blocked(a):  # already inside the margin: leave it the shortest way first
            e = self.escape(a)
            return [e] + self.route(e, b, 1)
        first = None
        for poly in self.polys:
            h = segment_hit(a, b, poly)
            if h and (first is None or h[0] < first[1][0]):
                first = (poly, h)
        if first is None or _depth > 8:
            return [b]
        poly, (_, _, e_in, e_out) = first
        n = len(poly)
        # an endpoint inside the grown zone has no entry/exit edge: route from/to the nearest edge
        e_in = e_in if e_in is not None else int(np.argmin([np.linalg.norm(a - v) for v in poly]))
        e_out = e_out if e_out is not None else int(np.argmin([np.linalg.norm(b - v) for v in poly]))
        ccw = [poly[(e_in + 1 + k) % n] for k in range((e_out - e_in) % n)]
        cw = [poly[(e_in - k) % n] for k in range((e_in - e_out) % n)]
        options = [c for c in (ccw, cw) if c]
        if not options:
            return [b]
        options.sort(key=lambda c: (not self._in_bounds(c), path_length([a] + c + [b])))
        pts, out = [a] + options[0] + [b], []
        for p, q in zip(pts, pts[1:]):
            out += self.route(p, q, _depth + 1)
        return out

    def clip(self, a, b):
        """Parts of segment a->b outside every grown zone, as [(p, q), ...] in order."""
        a, b = np.asarray(a[:2], float), np.asarray(b[:2], float)
        cuts, pad = [], 0.01 / max(np.linalg.norm(b - a), EPS)  # cut 1 cm outside the boundary
        for poly in self.polys:
            h = segment_hit(a, b, poly)
            if h:
                cuts.append((max(h[0] - pad, 0.0), min(h[1] + pad, 1.0)))
        cuts.sort()
        parts, t = [], 0.0
        for t0, t1 in cuts:
            if t0 > t + EPS:
                parts.append((a + (b - a) * t, a + (b - a) * t0))
            t = max(t, t1)
        if t < 1.0 - EPS:
            parts.append((a + (b - a) * t, b))
        return parts

    def path_clear(self, pts, margin=True):
        """True if no leg of the polyline enters a zone (grown by the margin unless margin=False)."""
        polys = self.polys if margin else [zone_polygon(z) for z in self.zones]
        pts = [np.asarray(p[:2], float) for p in pts]
        return not any(inside(p, poly) for p in pts for poly in polys) and \
            not any(segment_hit(p, q, poly) for p, q in zip(pts, pts[1:]) for poly in polys)
