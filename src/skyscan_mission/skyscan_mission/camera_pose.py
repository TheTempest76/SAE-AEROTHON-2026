"""Camera pose for the fixed, straight-down camera (real drone; the sim publishes its own).

Subscribes  /mavros/local_position/pose   PoseStamped, base_link (FLU) in map (ENU)
Publishes   /skyscan/camera/pose          PoseStamped, camera optical frame in map, same stamp
            (optical frame: x = image right, y = image down, z = out of the lens)

Parameters
  offset            [x, y, z] m, lens position in base_link (forward, left, up)
  image_top_yaw_deg 0 = the top of the image points at the drone's nose; 90 = at its left side
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .marker_detector import quat_to_R


def R_to_quat(R):
    """(w, x, y, z) of a rotation matrix (Shepperd's method: stable near 180 deg, e.g. looking down)."""
    t = np.trace(R)
    if t > max(R[0, 0], R[1, 1], R[2, 2]):
        s = 2 * math.sqrt(1 + t)
        return s / 4, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2 * math.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0]
    q[i], q[j], q[k] = s / 4, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s
    return (R[k, j] - R[j, k]) / s, q[0], q[1], q[2]


def mount_rotation(image_top_yaw_deg):
    """Optical frame -> base_link for a camera looking straight down."""
    # columns: image right = -y (right), image down = -x (back), lens axis = -z (down)
    R = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    a = math.radians(image_top_yaw_deg)
    Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    return Rz @ R


class CameraPose(Node):
    def __init__(self):
        super().__init__("camera_pose")
        self.declare_parameter("offset", [0.0, 0.0, -0.05])
        self.declare_parameter("image_top_yaw_deg", 0.0)
        self.offset = np.array(self.get_parameter("offset").value, float)
        self.R_bc = mount_rotation(self.get_parameter("image_top_yaw_deg").value)
        self.pub = self.create_publisher(PoseStamped, "/skyscan/camera/pose", 50)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self.on_pose, 50)

    def on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        R_mb = quat_to_R(q.w, q.x, q.y, q.z)
        pos = np.array([p.x, p.y, p.z]) + R_mb @ self.offset
        w, x, y, z = R_to_quat(R_mb @ self.R_bc)
        out = PoseStamped()
        out.header.stamp, out.header.frame_id = m.header.stamp, "map"
        out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, pos)
        out.pose.orientation.w, out.pose.orientation.x = float(w), float(x)
        out.pose.orientation.y, out.pose.orientation.z = float(y), float(z)
        self.pub.publish(out)


def main():
    rclpy.init()
    n = CameraPose()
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
