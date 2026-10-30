"""ArUco matching: a place needs several agreeing sightings; one misread never decides it."""
import numpy as np

from skyscan_mission.marker_match import MarkerTracks, vote


def test_vote():
    assert vote([], 0.8) == (None, 0.0, False)
    assert vote(["4X4_50:23"] * 4 + ["4X4_50:22"], 0.8)[2]
    assert not vote(["4X4_50:23"] * 3 + ["4X4_50:22"] * 2, 0.8)[2]


def test_needs_confirm_sightings():
    t = MarkerTracks(confirm=3, radius=1.5, min_agreement=0.8)
    p = t.add("4X4_50:23", [10.0, 5.0], 0.0)
    t.add("4X4_50:23", [10.2, 5.1], 0.1)
    assert t.decided(p) is None
    assert t.undecided_recent(0.2)
    t.add("4X4_50:23", [9.9, 4.9], 0.2)
    key, xy = t.decided(p)
    assert key == "4X4_50:23" and np.allclose(xy, [10.0, 5.0], atol=0.15)
    assert not t.undecided_recent(0.3)


def test_one_misread_does_not_decide_a_place():
    t = MarkerTracks(confirm=3, radius=1.5, min_agreement=0.8)
    p = t.add("4X4_50:22", [10.0, 5.0], 0.0)          # misread first
    for i in range(3):
        t.add("4X4_50:23", [10.0 + 0.1 * i, 5.0], 0.1 * i)
    assert t.decided(p) is None                        # 3 of 4 = 75 % < 80 %: read it more
    t.add("4X4_50:23", [10.0, 5.0], 0.5)
    assert t.decided(p)[0] == "4X4_50:23"              # 4 of 5


def test_separate_places():
    t = MarkerTracks(confirm=1, radius=1.5, min_agreement=0.8)
    a = t.add("4X4_50:3", [0.0, 0.0], 0.0)
    b = t.add("4X4_50:23", [5.0, 0.0], 0.0)
    assert a is not b and len(t.places) == 2
