"""Straight-down camera: a ground point projected into the image and back must land where it started.

    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/skyscan_mission/test/test_camera_pose.py -q
"""
import math

import cv2
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped

from skyscan_mission.camera_pose import R_to_quat, mount_rotation
from skyscan_mission.marker_detector import MarkerDetector, quat_to_R

K = np.array([[1000.0, 0, 960], [0, 1000.0, 540], [0, 0, 1]])


def euler_R(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (f(math.radians(a)) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def cam_pose(drone_pos, R_mb, top_yaw=0.0, offset=(0.0, 0.0, -0.05)):
    R_mc = R_mb @ mount_rotation(top_yaw)
    pos = np.asarray(drone_pos, float) + R_mb @ np.asarray(offset)
    ps = PoseStamped()
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, pos)
    w, x, y, z = R_to_quat(R_mc)
    ps.pose.orientation.w, ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z = w, x, y, z
    return ps, pos, R_mc


@pytest.fixture(scope="module")
def det():
    rclpy.init()
    d = MarkerDetector()
    yield d
    d.destroy_node()
    rclpy.shutdown()


def test_quaternion_roundtrip():
    for r, p, y in ((0, 0, 0), (10, -5, 30), (-20, 15, -170), (0, 0, 180)):
        R = euler_R(r, p, y) @ mount_rotation(0.0)
        assert np.allclose(quat_to_R(*R_to_quat(R)), R, atol=1e-9)


def test_forward_is_image_top():
    _, pos, R_mc = cam_pose([0, 0, 6], euler_R(0, 0, 0))
    g = np.array([2.0, 0.0, 0.0])             # 2 m ahead of the nose, on the ground
    xc = R_mc.T @ (g - pos)
    u, v = (K @ xc)[:2] / xc[2]
    assert xc[2] > 0 and v < 540 and abs(u - 960) < 1e-6
    g = np.array([0.0, -2.0, 0.0])            # 2 m to the right
    xc = R_mc.T @ (g - pos)
    assert (K @ xc)[0] / xc[2] > 960


@pytest.mark.parametrize("model", ["none", "plumb_bob", "equidistant"])
@pytest.mark.parametrize("att", [(0, 0, 0), (0, 0, 30), (8, -6, 120), (-10, 12, -75)])
def test_ground_point_roundtrip(det, model, att):
    det.K = K
    det.D = {"none": np.zeros(5), "plumb_bob": np.array([-0.28, 0.09, 0.0005, -0.0003, -0.012]),
             "equidistant": np.array([0.05, -0.02, 0.004, -0.001])}[model]
    det.fisheye = model == "equidistant"
    drone = np.array([30.0, -4.0, 6.0])
    ps, pos, R_mc = cam_pose(drone, euler_R(*att), top_yaw=0.0)
    for g in (np.array([31.5, -3.0, 0.0]), np.array([28.0, -6.5, 0.0]), drone * [1, 1, 0]):
        xc = R_mc.T @ (g - pos)
        rvec = np.zeros(3)
        if det.fisheye:
            uv = cv2.fisheye.projectPoints(xc.reshape(1, 1, 3), rvec, np.zeros(3), K, det.D)[0][0, 0]
        else:
            uv = cv2.projectPoints(xc.reshape(1, 3), rvec, np.zeros(3), K, det.D)[0][0, 0]
        w = det.project(uv, ps)
        assert w is not None and np.linalg.norm(np.array(w) - g[:2]) < 0.01, (model, att, g, w)
