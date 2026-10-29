"""Minimal MAVLink <-> ROS 2 bridge (pymavlink), MAVROS-compatible topic names.

Use it with ArduPilot SITL (tcp:127.0.0.1:5760) or the real Cube Orange+
(e.g. connection:=/dev/ttyTHS1 baud:=921600). MAVROS is the standard tool for this job and
can replace this node once installed (backend: mavros in mission.yaml); this bridge exists
because it needs only `pip install pymavlink` and exposes exactly what the mission uses.

Published   /mavros/local_position/pose (PoseStamped, map ENU)
            /mavros/local_position/velocity_local (TwistStamped, ENU linear, FLU body rates)
            /mavros/imu/data (Imu, FLU)   /mavros/rangefinder/rangefinder (Range)
            /skyscan/fc/state (String JSON: armed, mode, agl, ekf_ok)
Subscribed  /mavros/setpoint_position/local (PoseStamped)  -> SET_POSITION_TARGET_LOCAL_NED
            /mavros/setpoint_velocity/cmd_vel (TwistStamped) -> SET_POSITION_TARGET_LOCAL_NED
Services    /skyscan/fc/arm (SetBool)  GUIDED + arm (retries until the EKF is ready)
            /skyscan/fc/land (Trigger) LAND mode
Take-off: ArduCopter ignores GUIDED position targets on the ground, so the first position
setpoint above 0.5 m while armed and landed is turned into MAV_CMD_NAV_TAKEOFF.

Frames: ArduPilot local NED (origin = EKF origin on the ground) / body FRD
        -> ROS map ENU / base_link FLU. `origin_offset` is added to positions so the map
        frame can match the simulator's world (SITL) or any surveyed origin.
"""
import json
import math
import os
import threading
import time

os.environ.setdefault("MAVLINK20", "1")

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped, TwistStamped  # noqa: E402
from pymavlink import mavutil  # noqa: E402
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Imu, Range  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402

T = np.array([[0.0, 1, 0], [1, 0, 0], [0, 0, -1]])  # ENU <-> NED (self-inverse)
F = np.diag([1.0, -1, -1])                         # FLU <-> FRD (self-inverse)
G = 9.80665

MASK_POS_YAW = 0b0000_1001_1111_1000   # use x,y,z + yaw
MASK_VEL_YAWRATE = 0b0000_0101_1100_0111  # use vx,vy,vz + yaw_rate


def quat_to_R(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def R_to_quat(R):
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((0.25 * s), (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    i = int(np.argmax(np.diag(R)))
    if i == 0:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
    if i == 1:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)


def yaw_enu_from_quat(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MavlinkBridge(Node):
    def __init__(self):
        super().__init__("mavlink_bridge")
        self.declare_parameter("connection", "tcp:127.0.0.1:5760")
        self.declare_parameter("baud", 921600)
        self.declare_parameter("origin_offset", [0.0, 0.0, 0.0])
        self.declare_parameter("arm_timeout", 120.0)
        self.declare_parameter("stream_rate", 50.0)
        self.offset = np.array(self.get_parameter("origin_offset").value, float)
        self.lock = threading.Lock()
        self.armed, self.mode, self.ekf_ok = False, "", False
        self.pos_ned = None
        self.vel_ned = np.zeros(3)
        self.R_ef = np.eye(3)
        self.rates_flu = np.zeros(3)
        self.taking_off = None   # target alt while a NAV_TAKEOFF is in progress
        self.mav = None

        P = self.create_publisher
        self.pub_pose = P(PoseStamped, "/mavros/local_position/pose", 10)
        self.pub_vel = P(TwistStamped, "/mavros/local_position/velocity_local", 10)
        self.pub_imu = P(Imu, "/mavros/imu/data", 10)
        self.pub_rng = P(Range, "/mavros/rangefinder/rangefinder", 10)
        self.pub_state = P(String, "/skyscan/fc/state", 10)
        cb_sp = MutuallyExclusiveCallbackGroup()
        self.create_subscription(PoseStamped, "/mavros/setpoint_position/local", self.on_pos_sp, 10,
                                 callback_group=cb_sp)
        self.create_subscription(TwistStamped, "/mavros/setpoint_velocity/cmd_vel", self.on_vel_sp, 10,
                                 callback_group=cb_sp)
        cb_srv = ReentrantCallbackGroup()
        self.create_service(SetBool, "/skyscan/fc/arm", self.srv_arm, callback_group=cb_srv)
        self.create_service(Trigger, "/skyscan/fc/land", self.srv_land, callback_group=cb_srv)
        self.create_timer(1.0, self.heartbeat)
        threading.Thread(target=self.rx_loop, daemon=True).start()

    # ------------------------------------------------------------------ link
    def connect(self):
        conn = self.get_parameter("connection").value
        self.get_logger().info(f"connecting to {conn} ...")
        # Keep ONE connection and wait on it: SITL only sends heartbeats once it is getting physics
        # frames, and serves a single client per port, so opening a new socket every few seconds
        # leaves it talking to an abandoned one while we listen on another.
        m, waited = None, 0
        while rclpy.ok():
            try:
                if m is None:
                    m = mavutil.mavlink_connection(conn, baud=self.get_parameter("baud").value,
                                                   source_system=255, source_component=191, autoreconnect=True)
                if m.wait_heartbeat(timeout=5):
                    self.mav = m
                    self.get_logger().info(f"heartbeat from system {m.target_system} ({conn})")
                    self.request_streams()
                    return
                waited += 5
                self.get_logger().info(f"  connected, no heartbeat after {waited} s (autopilot still booting?)")
            except OSError as e:
                self.get_logger().info(f"  not up yet ({e}); retrying")
                if m is not None:
                    try:
                        m.close()
                    except Exception:
                        pass
                m, waited = None, 0
                time.sleep(1.0)

    def request_streams(self):
        hz = self.get_parameter("stream_rate").value
        for msg_id, rate in ((32, hz), (31, hz), (26, hz), (132, 20), (193, 5), (33, 5)):
            self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component,
                                           mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                           msg_id, 1e6 / rate, 0, 0, 0, 0, 0)

    def heartbeat(self):
        if self.mav:
            with self.lock:
                self.mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def rx_loop(self):
        self.connect()
        while rclpy.ok():
            m = self.mav.recv_match(blocking=True, timeout=0.5)
            if m is None:
                continue
            t = m.get_type()
            if t == "HEARTBEAT" and m.get_srcComponent() == 1 and m.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.armed = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = mavutil.mode_string_v10(m)
            elif t == "LOCAL_POSITION_NED":
                self.pos_ned = np.array([m.x, m.y, m.z])
                self.vel_ned = np.array([m.vx, m.vy, m.vz])
                self.publish_pose()
            elif t == "ATTITUDE_QUATERNION":
                self.R_ef = T @ quat_to_R(m.q1, m.q2, m.q3, m.q4) @ F
                self.rates_flu = F @ np.array([m.rollspeed, m.pitchspeed, m.yawspeed])
            elif t == "SCALED_IMU":
                self.publish_imu(m)
            elif t == "DISTANCE_SENSOR":
                r = Range()
                r.header.stamp, r.header.frame_id = self.get_clock().now().to_msg(), "rangefinder"
                r.radiation_type, r.field_of_view = Range.INFRARED, 0.04
                r.min_range, r.max_range = m.min_distance / 100.0, m.max_distance / 100.0
                r.range = m.current_distance / 100.0
                self.pub_rng.publish(r)
            elif t == "EKF_STATUS_REPORT":
                f = m.flags
                self.ekf_ok = bool(f & mavutil.mavlink.EKF_POS_HORIZ_ABS) and bool(f & mavutil.mavlink.EKF_VELOCITY_HORIZ)
            elif t == "STATUSTEXT":
                self.get_logger().info(f"[ArduPilot] {m.text}")

    # ------------------------------------------------------------------ publish
    def map_pos(self):
        return T @ self.pos_ned + self.offset

    def publish_pose(self):
        stamp = self.get_clock().now().to_msg()
        p = self.map_pos()
        w, x, y, z = R_to_quat(self.R_ef)
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = stamp, "map"
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, p)
        ps.pose.orientation.w, ps.pose.orientation.x = float(w), float(x)
        ps.pose.orientation.y, ps.pose.orientation.z = float(y), float(z)
        self.pub_pose.publish(ps)
        tw = TwistStamped()
        tw.header = ps.header
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = map(float, T @ self.vel_ned)
        tw.twist.angular.x, tw.twist.angular.y, tw.twist.angular.z = map(float, self.rates_flu)
        self.pub_vel.publish(tw)
        agl = -self.pos_ned[2]
        if self.taking_off is not None and (agl > 0.9 * self.taking_off or not self.armed):
            self.get_logger().info(f"take-off to {self.taking_off:.1f} m complete")
            self.taking_off = None
        self.pub_state.publish(String(data=json.dumps({"armed": self.armed, "mode": self.mode,
                                                       "agl": round(float(agl), 3), "ekf_ok": self.ekf_ok})))

    def publish_imu(self, m):
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = self.get_clock().now().to_msg(), "base_link"
        w, x, y, z = R_to_quat(self.R_ef)
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = map(float, (w, x, y, z))
        g = F @ (np.array([m.xgyro, m.ygyro, m.zgyro]) / 1000.0)
        a = F @ (np.array([m.xacc, m.yacc, m.zacc]) * G / 1000.0)
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, g)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, a)
        self.pub_imu.publish(imu)

    # ------------------------------------------------------------------ commands
    def _target(self, mask, pos_ned=(0, 0, 0), vel_ned=(0, 0, 0), yaw=0.0, yaw_rate=0.0):
        with self.lock:
            self.mav.mav.set_position_target_local_ned_send(
                0, self.mav.target_system, self.mav.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                *map(float, pos_ned), *map(float, vel_ned), 0, 0, 0, float(yaw), float(yaw_rate))

    def _maybe_takeoff(self, z_local):
        """True while a take-off is in progress (setpoints are held back until it completes)."""
        if self.taking_off is not None:
            return True
        landed = self.pos_ned is not None and -self.pos_ned[2] < 0.3
        if self.armed and landed and z_local > 0.5 and self.mode == "GUIDED":
            self.get_logger().info(f"NAV_TAKEOFF to {z_local:.1f} m")
            self.taking_off = z_local
            with self.lock:
                self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component,
                                               mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, z_local)
            return True
        return False

    def on_pos_sp(self, msg):
        if self.mav is None or self.pos_ned is None:
            return
        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]) - self.offset
        if self._maybe_takeoff(p[2]):
            return
        q = msg.pose.orientation
        yaw_enu = yaw_enu_from_quat(q) if (q.w or q.z) else math.atan2(self.R_ef[1, 0], self.R_ef[0, 0])
        self._target(MASK_POS_YAW, pos_ned=T @ p, yaw=math.pi / 2 - yaw_enu)

    def on_vel_sp(self, msg):
        if self.mav is None or self.taking_off is not None:
            return
        v = np.array([msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z])
        self._target(MASK_VEL_YAWRATE, vel_ned=T @ v, yaw_rate=-msg.twist.angular.z)

    def _set_mode(self, name, timeout=5.0):
        mapping = self.mav.mode_mapping()
        with self.lock:
            self.mav.mav.set_mode_send(self.mav.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                       mapping[name])
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.mode == name:
                return True
            time.sleep(0.05)
        return False

    def srv_arm(self, req, res):
        if not req.data:
            if self.mav is None:
                res.success, res.message = False, "no MAVLink connection"
                return res
            with self.lock:
                self.mav.arducopter_disarm()
            res.success, res.message = True, "disarm sent"
            return res
        t0 = time.monotonic()
        timeout = self.get_parameter("arm_timeout").value
        while time.monotonic() - t0 < timeout:
            if self.mav is None or not self.ekf_ok:  # SITL / FC still booting
                time.sleep(0.5)
                continue
            if self.mode != "GUIDED" and not self._set_mode("GUIDED"):
                time.sleep(1.0)
                continue
            with self.lock:
                self.mav.arducopter_arm()
            for _ in range(30):
                if self.armed:
                    res.success, res.message = True, f"armed in GUIDED after {time.monotonic() - t0:.0f} s"
                    self.get_logger().info(res.message)
                    return res
                time.sleep(0.1)
            time.sleep(1.0)  # pre-arm checks failing (see [ArduPilot] messages); retry
        res.success, res.message = False, f"could not arm within {timeout:.0f} s (ekf_ok={self.ekf_ok})"
        return res

    def srv_land(self, req, res):
        self.taking_off = None
        res.success = self.mav is not None and self._set_mode("LAND")
        res.message = "LAND" if res.success else "mode change failed"
        return res


def main():
    rclpy.init()
    node = MavlinkBridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
