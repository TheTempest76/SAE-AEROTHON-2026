"""Coloured ground-patch detection + ground projection (red no-fly zones, green / blue corridor cloths).

Subscribes  /skyscan/camera/image_raw, /skyscan/camera/camera_info, /skyscan/camera/pose
Publishes   /skyscan/perception/zones   std_msgs/String JSON list of
            {"color": "red" | "blue" | "green", "world": [[x, y], ...] outline on the ground, "center": [x, y],
             "area_m2": float, "edge": bool (touches the image border, so probably cut off), "t": float}

Each colour is an HSV threshold (OpenCV ranges: H 0..180, S, V 0..255), cleaned with a morphological
opening so QR modules and small specks vanish. Outlines are projected to the ground plane like the
QR centres in qr_detector, using the camera pose at the image timestamp. Tune the thresholds on real
footage of the cloth and the red zone: sunlight and the GoPro's colour profile shift them.
"""
import json
import threading

import cv2
import message_filters
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .qr_detector import quat_to_R

# name -> list of (lo, hi) HSV ranges (red wraps around H = 0)
COLORS = {
    "red": [((0, 120, 70), (6, 255, 255)), ((172, 120, 70), (180, 255, 255))],
    "blue": [((100, 120, 60), (130, 255, 255))],
    "green": [((55, 150, 60), (85, 255, 255))],   # entrance cloth; the grass-green field (H ~46, S ~140) stays out
}


class ZoneDetector(Node):
    def __init__(self):
        super().__init__("zone_detector")
        self.declare_parameter("ground_z", 0.0)
        self.declare_parameter("show", False)
        self.declare_parameter("sync_slop", 0.03)
        # OpenCV's own thread pool brings nothing at 1280x720 / 10 Hz (measured: same ms per frame on
        # 1 thread as on 16) but keeps every core busy, which starves the sim / the other nodes.
        self.declare_parameter("cv_threads", 1)
        cv2.setNumThreads(self.get_parameter("cv_threads").value)
        self.declare_parameter("min_area_m2", 0.4)   # smaller blobs are ignored
        self.declare_parameter("open_px", 9)         # opening kernel: removes QR modules / specks
        self.declare_parameter("colors_json", "")    # override COLORS, same structure, as JSON
        cj = self.get_parameter("colors_json").value
        self.colors = json.loads(cj) if cj else COLORS
        self.K = None
        self._latest = None
        self._cv = threading.Condition()

        self.create_subscription(CameraInfo, "/skyscan/camera/camera_info", self.on_info, 10)
        img_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub_img = message_filters.Subscriber(self, Image, "/skyscan/camera/image_raw", qos_profile=img_qos)
        sub_pose = message_filters.Subscriber(self, PoseStamped, "/skyscan/camera/pose", qos_profile=50)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [sub_img, sub_pose], queue_size=20, slop=self.get_parameter("sync_slop").value)
        self.sync.registerCallback(self.on_pair)
        self.pub = self.create_publisher(String, "/skyscan/perception/zones", 10)
        threading.Thread(target=self._worker, daemon=True).start()

    def on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)

    def on_pair(self, img, pose):
        with self._cv:
            self._latest = (img, pose)
            self._cv.notify()

    def project(self, uv, pose):
        """Pixels (N x 2) -> ground points (N x 2); None if any ray misses the ground."""
        p, q = pose.pose.position, pose.pose.orientation
        pos, R = np.array([p.x, p.y, p.z]), quat_to_R(q.w, q.x, q.y, q.z)
        rays = (R @ (np.linalg.inv(self.K) @ np.c_[uv, np.ones(len(uv))].T)).T
        if np.any(rays[:, 2] >= -1e-6):
            return None
        s = (self.get_parameter("ground_z").value - pos[2]) / rays[:, 2]
        return (pos + s[:, None] * rays)[:, :2]

    def _worker(self):
        while rclpy.ok():
            with self._cv:
                self._cv.wait_for(lambda: self._latest is not None, timeout=0.5)
                pair, self._latest = self._latest, None
            if pair is not None and self.K is not None:
                self.process(*pair)

    def process(self, m, pose):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[..., :3]
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        k = self.get_parameter("open_px").value
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
        min_area = self.get_parameter("min_area_m2").value
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        out, vis_cnts = [], []
        for name, ranges in self.colors.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                c = cv2.approxPolyDP(c, 2.0, True).reshape(-1, 2)
                if len(c) < 3:
                    continue
                w = self.project(c.astype(float), pose)
                if w is None:
                    continue
                area = float(cv2.contourArea(w.astype(np.float32)))
                if area < min_area:
                    continue
                x, y, bw, bh = cv2.boundingRect(c)
                edge = x <= 1 or y <= 1 or x + bw >= m.width - 1 or y + bh >= m.height - 1
                out.append({"color": name, "world": w.round(3).tolist(), "center": w.mean(axis=0).round(3).tolist(),
                            "area_m2": round(area, 2), "edge": bool(edge), "t": t})
                vis_cnts.append((name, c))
        if out:
            self.pub.publish(String(data=json.dumps(out)))
        if self.get_parameter("show").value:
            vis = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            for name, c in vis_cnts:
                col = (0, 0, 255) if name == "red" else (255, 128, 0)
                cv2.polylines(vis, [c.astype(np.int32)], True, col, 3)
                cv2.putText(vis, name, tuple(int(v) for v in c[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
            cv2.imshow("zones", vis)
            cv2.waitKey(1)


def main():
    rclpy.init()
    n = ZoneDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
