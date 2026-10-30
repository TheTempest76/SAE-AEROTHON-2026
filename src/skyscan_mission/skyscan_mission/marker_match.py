"""Which ArUco marker on the ground matches Target A: sightings grouped by pattern and place.

A marker's pattern is its key "<dictionary>:<id>". From altitude a single frame can misread a
marker (blur, glare, a few pixels per cell), so nothing is decided on one frame:
  * a place counts as a marker only after `confirm` sightings within `radius` m of each other;
  * its pattern is the key most of those sightings agree on, and it must have at least
    `min_agreement` of them, otherwise the place stays undecided (read it again, closer).
No ROS here, so it is unit-tested on its own.
"""
import collections

import numpy as np


def vote(keys, min_agreement):
    """(most common key, its share, accepted) over a list of keys."""
    if not keys:
        return None, 0.0, False
    key, n = collections.Counter(keys).most_common(1)[0]
    share = n / len(keys)
    return key, share, share >= min_agreement


class MarkerTracks:
    def __init__(self, confirm=3, radius=1.5, min_agreement=0.8):
        self.confirm, self.radius, self.min_agreement = confirm, radius, min_agreement
        self.places = []   # {"pts": [xy], "keys": [key], "last": t}

    def add(self, key, xy, t):
        """One sighting; returns its place."""
        xy = np.asarray(xy, float)
        best, bd = None, self.radius
        for p in self.places:
            d = float(np.linalg.norm(np.median(p["pts"], axis=0) - xy))
            if d < bd:
                best, bd = p, d
        if best is None:
            best = {"pts": [], "keys": [], "last": t}
            self.places.append(best)
        best["pts"].append(xy)
        best["keys"].append(key)
        best["last"] = t
        return best

    def decided(self, place):
        """(key, centre xy) of a place once it has `confirm` sightings that agree, else None."""
        if len(place["keys"]) < self.confirm:
            return None
        key, _, ok = vote(place["keys"], self.min_agreement)
        if not ok:
            return None
        pts = [p for p, k in zip(place["pts"], place["keys"]) if k == key]
        return key, np.median(pts, axis=0)

    def undecided_recent(self, now, recent=0.5):
        """A place seen in the last `recent` s that is not decided yet: slow down and look at it."""
        return any(now - p["last"] < recent and self.decided(p) is None for p in self.places)
