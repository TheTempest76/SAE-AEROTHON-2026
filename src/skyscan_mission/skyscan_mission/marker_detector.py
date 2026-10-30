"""ArUco marker detection + ground projection.

Subscribes  /skyscan/camera/image_raw, /skyscan/camera/camera_info, /skyscan/camera/pose
Publishes   /skyscan/perception/markers   std_msgs/String JSON list of
            {"key": "4X4_50:7", "dict": "4X4_50", "id": 7, "pixel": [u, v], "pixel_norm": [u/W, v/H],
             "corners": [[u, v] x4], "px_per_cell": float, "world": [x, y] | null, "t": float}

Two markers match when their keys are equal (same dictionary, same id = same bit pattern). Which
dictionaries, how strict the decoding is and which ids are accepted are parameters (see aruco.py and
tools/aruco_bench for how to choose them for the marker size and flying height).

"world" is where the marker centre ray hits the ground plane z = ground_z in the map frame,
using the camera pose *at the image timestamp* (message_filters time sync). Works the same
on the Jetson as long as camera_pose publishes the camera pose and camera_info holds the
calibrated intrinsics.

Detection runs in its own thread on the newest synced pair, so a slow decode drops frames
instead of building latency or starving the other subscriptions.
"""
import json
import threading

import cv2
import message_filters
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .aruco import Detector


def quat_to_R(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


class MarkerDetector(Node):
    def __init__(self):
        super().__init__("marker_detector")
        self.declare_parameter("ground_z", 0.0)
        self.declare_parameter("show", False)
        self.declare_parameter("sync_slop", 0.03)  # s, image <-> pose
        self.declare_parameter("use_pose", True)   # false: detect in images alone, "world" is always null
        self.declare_parameter("dictionaries", "4X4_50")  # comma-separated, e.g. "4X4_50,APRILTAG_36h11"
        self.declare_parameter("error_correction", 0.0)   # 0: only a perfect bit pattern counts
        self.declare_parameter("min_px_per_cell", 3.0)    # smaller in the image -> ignored
        self.declare_parameter("valid_ids", "")           # comma-separated ids to accept; empty = all
        # OpenCV's own thread pool brings nothing at 1280x720 / 10 Hz (measured: same ms per frame on
        # 1 thread as on 16) but keeps every core busy, which starves the sim / the other nodes.
        self.declare_parameter("cv_threads", 1)
        cv2.setNumThreads(self.get_parameter("cv_threads").value)
        self.K, self.D, self.fisheye = None, np.zeros(5), False
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        ids = [int(x) for x in str(gp("valid_ids")).split(",") if x.strip()]
        self.det = Detector([n.strip() for n in gp("dictionaries").split(",") if n.strip()],
                            gp("error_correction"), gp("min_px_per_cell"), ids or None)
        self._latest = None
        self._cv = threading.Condition()

        self.create_subscription(CameraInfo, "/skyscan/camera/camera_info", self.on_info, 10)
        img_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.get_parameter("use_pose").value:
            sub_img = message_filters.Subscriber(self, Image, "/skyscan/camera/image_raw", qos_profile=img_qos)
            sub_pose = message_filters.Subscriber(self, PoseStamped, "/skyscan/camera/pose", qos_profile=50)
            self.sync = message_filters.ApproximateTimeSynchronizer(
                [sub_img, sub_pose], queue_size=20, slop=self.get_parameter("sync_slop").value)
            self.sync.registerCallback(self.on_pair)
        else:
            self.create_subscription(Image, "/skyscan/camera/image_raw", lambda m: self.on_pair(m, None), img_qos)
        self.get_logger().info(f"dictionaries={self.det.names} error_correction={gp('error_correction')} "
                               f"min_px_per_cell={gp('min_px_per_cell')} valid_ids={ids or 'all'} "
                               f"use_pose={gp('use_pose')}")
        self.pub = self.create_publisher(String, "/skyscan/perception/markers", 10)
        threading.Thread(target=self._worker, daemon=True).start()

    def on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)
        self.D = np.array(m.d, float)
        self.fisheye = m.distortion_model == "equidistant"

    def on_pair(self, img, pose):
        with self._cv:
            self._latest = (img, pose)
            self._cv.notify()

    def project(self, uv, pose):
        if self.K is None or pose is None:
            return None
        if self.D.any():  # undistort the pixel first (wide lens); P=K keeps it in pixel units
            pt = np.array([[uv]], float)
            und = cv2.fisheye.undistortPoints(pt, self.K, self.D[:4], P=self.K) if self.fisheye \
                else cv2.undistortPoints(pt, self.K, self.D, P=self.K)
            uv = und[0, 0]
        p, q = pose.pose.position, pose.pose.orientation
        pos, R = np.array([p.x, p.y, p.z]), quat_to_R(q.w, q.x, q.y, q.z)
        ray = R @ (np.linalg.inv(self.K) @ np.array([uv[0], uv[1], 1.0]))
        if ray[2] >= -1e-6:
            return None  # looking at/above the horizon
        s = (self.get_parameter("ground_z").value - pos[2]) / ray[2]
        return (pos + s * ray)[:2].tolist()

    def _worker(self):
        while rclpy.ok():
            with self._cv:
                self._cv.wait_for(lambda: self._latest is not None, timeout=0.5)
                pair, self._latest = self._latest, None
            if pair is not None:
                self.process(*pair)

    def process(self, m, pose):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
        gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY) if img.shape[2] == 3 else img[..., 0]
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        out = []
        for d in self.det.detect(gray):
            c = d["corners"].mean(axis=0)
            out.append({"key": d["key"], "dict": d["dict"], "id": d["id"], "pixel": c.tolist(),
                        "pixel_norm": [float(c[0]) / m.width, float(c[1]) / m.height],
                        "corners": d["corners"].tolist(), "px_per_cell": round(d["px_per_cell"], 1),
                        "world": self.project(c, pose), "t": t})
        if out:
            self.pub.publish(String(data=json.dumps(out)))
        if self.get_parameter("show").value:
            vis = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            for d in out:
                cv2.polylines(vis, [np.int32(d["corners"])], True, (0, 0, 255), 3)
                cv2.putText(vis, d["key"], tuple(np.int32(d["pixel"])), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            cv2.imshow("markers", vis)
            cv2.waitKey(1)


def main():
    rclpy.init()
    n = MarkerDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
