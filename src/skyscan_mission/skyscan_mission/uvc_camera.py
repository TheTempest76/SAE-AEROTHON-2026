"""USB (UVC) camera -> ROS, for the real drone (DJI Osmo Action 4 in webcam mode).

Publishes   /skyscan/camera/image_raw   sensor_msgs/Image (rgb8), stamped at capture

No camera_info yet: publish one only after calibrating, or qr_detector would project
QR positions with made-up intrinsics.
"""
import array
import threading
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class UvcCamera(Node):
    def __init__(self):
        super().__init__("uvc_camera")
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("width", 1920)
        self.declare_parameter("height", 1080)
        self.declare_parameter("frame_id", "camera")
        self.cap = self._open()
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open {self.get_parameter('device').value}")
        self.pub = self.create_publisher(Image, "/skyscan/camera/image_raw",
                                         QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.frame_id = self.get_parameter("frame_id").value
        threading.Thread(target=self._loop, daemon=True).start()

    def _open(self):
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        cap = cv2.VideoCapture(gp("device"), cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, gp("width"))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, gp("height"))
        return cap

    def _loop(self):
        n = fails = 0
        while rclpy.ok():
            ok, frame = self.cap.read()
            stamp = self.get_clock().now().to_msg()
            if not ok:
                fails += 1
                self.get_logger().warn("camera read failed", throttle_duration_sec=2.0)
                if fails >= 5:  # the Osmo sometimes stops streaming; reopening the device recovers it
                    self.get_logger().warn("reopening camera")
                    self.cap.release()
                    time.sleep(0.5)
                    self.cap = self._open()
                    fails = 0
                continue
            fails = 0
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            msg = Image(height=rgb.shape[0], width=rgb.shape[1], encoding="rgb8", step=rgb.shape[1] * 3)
            msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
            # array.array skips rclpy's per-element validation (bytes/list take ~2 s per HD frame)
            msg.data = array.array("B", rgb.tobytes())
            self.pub.publish(msg)
            n += 1
            if n == 1:
                self.get_logger().info(f"streaming {msg.width}x{msg.height}")


def main():
    rclpy.init()
    n = UvcCamera()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.cap.release()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
