"""Headless regression tests:  colcon test --packages-select skyscan_sim  (or pytest src/skyscan_sim/test)."""
import copy
import math
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pytest  # noqa: E402

from skyscan_sim.config import load_configs  # noqa: E402
from skyscan_sim.sim_core import SkyScanSim  # noqa: E402

CONFIG = Path(__file__).resolve().parent.parent / "config"


@pytest.fixture(scope="module")
def sim(tmp_path_factory):
    s = SkyScanSim(CONFIG, out_dir=tmp_path_factory.mktemp("world"))
    yield s
    s.close()


def test_model_matches_sketch(sim):
    d = sim.drone_cfg
    xs = sorted({abs(m["pos"][0]) for m in d["motors"]})
    ys = sorted({abs(m["pos"][1]) for m in d["motors"]})
    assert xs == [0.0985] and ys == [0.1358]
    assert d["propulsion"]["prop_diameter"] == pytest.approx(0.1778)
    assert 1.2 < sim.model.body_subtreemass[sim.body] < 2.0


def test_rests_on_ground(sim):
    sim.reset()
    sim.run_for(1.0)
    assert sim.state["on_ground"]
    assert not sim.collisions


def test_hover_and_step(sim):
    sim.reset()
    sim.arm()
    sim.set_position([0, 0, 2.0], 0.0)
    sim.run_for(5.0)
    assert np.allclose(sim.state["pos"], [0, 0, 2.0], atol=0.1)
    sim.set_position([5, 0, 2.0], np.pi)
    sim.run_for(6.0)
    assert np.allclose(sim.state["pos"], [5, 0, 2.0], atol=0.15)


def test_land_ignores_late_setpoints(sim):
    # a setpoint arriving just after LAND must not pull the vehicle out of it (as in ArduPilot)
    sim.reset()
    sim.arm()
    sim.set_position([0, 0, 1.5], 0.0)
    sim.run_for(4.0)
    sim.land()
    assert not sim.set_position([0, 0, 1.5], 0.0)
    sim.run_for(8.0)
    assert not sim.state["armed"]


def _aruco_ids(img, dictionary):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_" + dictionary))
    gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    if hasattr(cv2.aruco, "ArucoDetector"):
        _, ids, _ = cv2.aruco.ArucoDetector(d).detectMarkers(gray)
    else:
        _, ids, _ = cv2.aruco.detectMarkers(gray, d)
    return [] if ids is None else ids.ravel().tolist()


@pytest.mark.parametrize("alt, pitch", [(5.0, -90), (6.0, -75)])
def test_aruco_readable_from_gimbal(sim, alt, pitch):
    # drop height straight down, and search height with the search camera tilt (marker ahead)
    sim.reset()
    t4 = next(m for m in sim.info["markers"] if m["name"] == "T4")
    back = alt / math.tan(math.radians(-pitch)) if pitch > -89 else 0.0
    sim.arm()
    sim.set_gimbal(pitch, 0)
    sim.teleport([t4["center"][0] - back, t4["center"][1], alt])
    sim.run_for(2.0)
    assert _aruco_ids(sim.render_camera(), t4["dictionary"]) == [t4["id"]]


def test_winch_delivery(sim):
    sim.reset()
    sim.arm()
    sim.teleport([10.0, 0.0, 5.0])
    sim.run_for(1.0)
    sim.set_winch_length(5.5)
    for _ in range(40):
        sim.run_for(0.5)
        if sim.payload_state()["on_ground"]:
            break
    assert sim.payload_state()["on_ground"]
    ok, _ = sim.release_payload()
    assert ok and sim.delivery["on_ground"]
    assert np.linalg.norm(np.array(sim.delivery["pos"]) - [10.0, 0.0]) < 0.3


def test_range_sensor_sees_obstacle(sim):
    # first obstacle of corridor_return: face at x = 8.7944 + 1.5 - 0.025, spans y -4.25 .. -3.19
    sim.reset()
    sim.teleport([8.0, -3.7, 1.2])
    rs = sim.range_sensors()
    front = next(r for r in sim.drone_cfg["sensors"]["range_sensors"] if r["name"] == "us_front")
    assert rs["us_front"] == pytest.approx(10.2694 - 8.0 - front["pos"][0], abs=0.02)
    assert rs["us_left"] == -1.0  # open side: nothing within 4 m


def test_arena_is_extensible(tmp_path):
    d, a, s = load_configs(CONFIG)
    a = copy.deepcopy(a)
    a["objects"].append({"type": "box", "name": "extra_pillar", "center": [2.0, 0.0], "size": [0.5, 0.5, 3.0]})
    a["objects"].append({"type": "qr", "name": "T9", "center": [30, 0], "data": "SKYSCAN T9"})
    sim = SkyScanSim(drone_cfg=d, arena_cfg=a, sim_cfg=s, out_dir=tmp_path)
    assert sim.model.geom("extra_pillar") is not None
    assert any(m["name"] == "T9" for m in sim.info["markers"])
    sim.close()
