"""ArUco marker detection and generation, shared by marker_detector, the phases and tools/aruco_bench.

Works with OpenCV >= 4.7 (cv2.aruco.ArucoDetector, in the main package) and with the older
contrib API of 4.5 / 4.6 (Ubuntu 22.04's python3-opencv), so the same code runs on the laptop and the
Jetson.

A marker's identity is its key "<dictionary>:<id>", e.g. "4X4_50:7". Two markers match when their
keys are equal: the decoded bit pattern is the same up to rotation.

Accuracy from altitude (see tools/aruco_bench for the numbers behind the defaults):
  * fewer, bigger cells read from farther away: 4X4 markers have 6 x 6 cells with the border,
    6X6 markers 8 x 8;
  * error_correction 0.0 accepts only a perfect bit pattern, so a blurred or distant marker is
    dropped instead of read as a wrong id;
  * min_px_per_cell drops markers too small in the image to trust;
  * valid_ids limits the ids accepted to the ones actually in use.
"""
import cv2
import numpy as np

_NEW_API = hasattr(cv2.aruco, "ArucoDetector")


def dictionary(name):
    """'4X4_50', 'APRILTAG_36h11', ... -> cv2.aruco dictionary."""
    attr = "DICT_" + name
    if not hasattr(cv2.aruco, attr):
        raise ValueError(f"unknown ArUco dictionary {name!r}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, attr))


def cells(name):
    """Cells across a marker of this dictionary, border included (4X4 -> 6)."""
    return dictionary(name).markerSize + 2


def marker_image(name, marker_id, px_per_cell=16, quiet_cells=1):
    """Grayscale marker (black border included) with a white quiet zone of `quiet_cells` around it."""
    d, n = dictionary(name), cells(name)
    side = n * px_per_cell
    img = cv2.aruco.generateImageMarker(d, marker_id, side, borderBits=1) if _NEW_API \
        else cv2.aruco.drawMarker(d, marker_id, side, borderBits=1)
    q = quiet_cells * px_per_cell
    return np.pad(img, q, constant_values=255)


class Detector:
    def __init__(self, dictionaries=("4X4_50",), error_correction=0.0, min_px_per_cell=3.0, valid_ids=None):
        self.names = [dictionaries] if isinstance(dictionaries, str) else list(dictionaries)
        self.min_px_per_cell = min_px_per_cell
        self.valid_ids = set(valid_ids) if valid_ids else None
        if _NEW_API:
            p = cv2.aruco.DetectorParameters()
        else:
            p = cv2.aruco.DetectorParameters_create()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.errorCorrectionRate = float(error_correction)
        p.minMarkerPerimeterRate = 0.01   # small markers far away (min_px_per_cell decides what is kept)
        p.adaptiveThreshWinSizeMax = 53   # big markers close up (refining at drop height)
        self.params = p
        self.dicts = [(n, dictionary(n)) for n in self.names]
        self._det = [(n, cv2.aruco.ArucoDetector(d, p)) for n, d in self.dicts] if _NEW_API else None

    def detect(self, gray):
        """[{"dict", "id", "key", "corners" 4x2, "px_per_cell"}] in a grayscale image. A quad read by
        more than one dictionary is kept once, for the first dictionary in the list."""
        out = []
        for i, (name, d) in enumerate(self.dicts):
            if _NEW_API:
                corners, ids, _ = self._det[i][1].detectMarkers(gray)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=self.params)
            if ids is None:
                continue
            n = cells(name)
            for c, mid in zip(corners, ids.ravel()):
                q = c.reshape(4, 2).astype(float)
                side = float(np.mean(np.linalg.norm(q - np.roll(q, 1, axis=0), axis=1)))
                ppc = side / n
                if ppc < self.min_px_per_cell:
                    continue
                if self.valid_ids is not None and int(mid) not in self.valid_ids:
                    continue
                ctr = q.mean(0)
                if any(np.linalg.norm(ctr - o["corners"].mean(0)) < side / 2 for o in out):
                    continue
                out.append({"dict": name, "id": int(mid), "key": f"{name}:{int(mid)}", "corners": q,
                            "px_per_cell": ppc})
        return out
