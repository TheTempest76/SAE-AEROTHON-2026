"""One vehicle API for both the simulator and the real drone.

Mission code only talks to `Vehicle`. The differences between sim and hardware are
confined to the backend:

    backend      arm / mode / takeoff / land                       pose, setpoints
    "sim"        /skyscan/fc/arm, /skyscan/fc/land (std_srvs)       MAVROS topics (same)
    "mavros"     /mavros/set_mode GUIDED, /mavros/cmd/arming,       MAVROS topics (same)
                 /mavros/cmd/takeoff, /mavros/set_mode LAND

Gimbal and winch are plain topics in both cases (/skyscan/gimbal/cmd,
/skyscan/winch/cmd_length, /skyscan/winch/release). On the drone a small driver node
(SIYI SDK over UDP for the A8 mini, servo/GPIO for the winch) subscribes to them.
"""
import json
import math
import threading
import time

import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool, Trigger


def yaw_to_quat(yaw):
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))  # w, x, y, z


def quat_to_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Vehicle:
    """Thread-safe, blocking helpers. Call from a mission thread while the node spins elsewhere."""

    def __init__(self, node: Node, backend="sim", setpoint_rate=20.0):
        self.node = node
        self.backend = backend
        self.log = node.get_logger()
        self.pos = None
        self.yaw = 0.0
        self.vel = np.zeros(3)
        self.fc_state = {}
        self.winch = {}
        self.events = []
        self.aborted = False  # set by abort(): no more setpoints, goto() returns False
        self._lock = threading.Lock()
        self._sp = None  # ("pos", xyz, yaw) or ("vel", vxyz, yaw_rate)

        node.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_pose, 10)
        node.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", self._on_vel, 10)
        node.create_subscription(String, "/skyscan/fc/state", self._on_fc, 10)
        node.create_subscription(String, "/skyscan/winch/state", self._on_winch, 10)
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "/skyscan/sim/events", self._on_event, latched)

        self.pub_pos = node.create_publisher(PoseStamped, "/mavros/setpoint_position/local", 10)
        self.pub_vel = node.create_publisher(TwistStamped, "/mavros/setpoint_velocity/cmd_vel", 10)
        self.pub_gimbal = node.create_publisher(Vector3, "/skyscan/gimbal/cmd", 10)
        self.pub_winch = node.create_publisher(Float32, "/skyscan/winch/cmd_length", 10)
        self.cli_release = node.create_client(Trigger, "/skyscan/winch/release")

        if backend == "sim":
            self.cli_arm = node.create_client(SetBool, "/skyscan/fc/arm")
            self.cli_land = node.create_client(Trigger, "/skyscan/fc/land")
        elif backend == "mavros":
            from mavros_msgs.srv import CommandBool, CommandTOL, SetMode  # needs ros-humble-mavros-msgs

            self._mv = {"CommandBool": CommandBool, "CommandTOL": CommandTOL, "SetMode": SetMode}
            self.cli_arm = node.create_client(CommandBool, "/mavros/cmd/arming")
            self.cli_mode = node.create_client(SetMode, "/mavros/set_mode")
            self.cli_takeoff = node.create_client(CommandTOL, "/mavros/cmd/takeoff")
            node.create_subscription(__import__("mavros_msgs.msg", fromlist=["State"]).State,
                                     "/mavros/state", self._on_mavros_state, 10)
        else:
            raise ValueError(f"unknown backend {backend}")

        # stream the active setpoint continuously (ArduPilot/PX4 expect a steady stream)
        node.create_timer(1.0 / setpoint_rate, self._stream)

    # ------------------------------------------------------------------ callbacks
    def _on_pose(self, m):
        p = m.pose.position
        with self._lock:
            self.pos = np.array([p.x, p.y, p.z])
            self.yaw = quat_to_yaw(m.pose.orientation)

    def _on_vel(self, m):
        v = m.twist.linear
        self.vel = np.array([v.x, v.y, v.z])

    def _on_fc(self, m):
        self.fc_state = json.loads(m.data)

    def _on_mavros_state(self, m):
        self.fc_state = {"armed": m.armed, "mode": m.mode}

    def _on_winch(self, m):
        self.winch = json.loads(m.data)

    def _on_event(self, m):
        self.events.append(json.loads(m.data))

    def _stream(self):
        sp = self._sp
        if sp is None:
            return
        now = self.node.get_clock().now().to_msg()
        if sp[0] == "pos":
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = now, "map"
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, sp[1])
            w, x, y, z = yaw_to_quat(sp[2])
            msg.pose.orientation.w, msg.pose.orientation.z = w, z
            self.pub_pos.publish(msg)
        else:
            msg = TwistStamped()
            msg.header.stamp, msg.header.frame_id = now, "map"
            msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = map(float, sp[1])
            msg.twist.angular.z = float(sp[2])
            self.pub_vel.publish(msg)

    # ------------------------------------------------------------------ helpers
    def _call(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"service {client.srv_name} not available")
        fut = client.call_async(req)
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(f"service {client.srv_name} timed out")
            time.sleep(0.01)
        return fut.result()

    def wait_ready(self, timeout=150.0):
        t0 = time.monotonic()
        while self.pos is None:
            if time.monotonic() - t0 > timeout:
                raise RuntimeError("no pose received - is the sim / MAVROS running?")
            time.sleep(0.05)

    def sleep(self, seconds):
        """Sleep in ROS time (works with use_sim_time and a faster/slower-than-real-time sim)."""
        clock = self.node.get_clock()
        end = clock.now().nanoseconds + seconds * 1e9
        while clock.now().nanoseconds < end:
            time.sleep(0.01)

    # ------------------------------------------------------------------ flight
    def arm(self):
        if self.backend == "sim":
            # with ArduPilot SITL the bridge waits for the EKF / pre-arm checks, so allow time
            r = self._call(self.cli_arm, SetBool.Request(data=True), timeout=150.0)
        else:
            mv = self._mv
            self._call(self.cli_mode, mv["SetMode"].Request(custom_mode="GUIDED"))
            r = self._call(self.cli_arm, mv["CommandBool"].Request(value=True))
        self.log.info(f"arm -> {r.success}")
        return r.success

    def takeoff(self, alt, tol=0.25, timeout=30.0):
        x, y, _ = self.pos
        if self.backend == "mavros":
            self._call(self.cli_takeoff, self._mv["CommandTOL"].Request(altitude=float(alt)))
            t0 = time.monotonic()
            while self.pos[2] < alt - tol and time.monotonic() - t0 < timeout:
                time.sleep(0.05)
        return self.goto([x, y, alt], yaw=self.yaw, tol=tol, timeout=timeout)

    def set_position(self, xyz, yaw=None):
        if self.aborted:
            return
        self._sp = ("pos", np.array(xyz, float), self.yaw if yaw is None else yaw)

    def set_velocity(self, vxyz, yaw_rate=0.0):
        if self.aborted:
            return
        self._sp = ("vel", np.array(vxyz, float), yaw_rate)

    def ros_time(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def goto(self, xyz, yaw="auto", tol=0.3, timeout=60.0, settle=0.0, speed_tol=None, speed=None):
        """Fly to xyz (map frame). Returns True on arrival.

        yaw='auto' faces the direction of travel. With `speed`, the setpoint is a carrot that
        slides along the straight line from the previous setpoint at that speed, so the drone
        tracks the line instead of cutting corners (what ArduPilot's WPNAV does internally).
        """
        xyz = np.array(xyz, float)
        if isinstance(yaw, str):
            d = xyz[:2] - self.pos[:2]
            yaw = math.atan2(d[1], d[0]) if np.linalg.norm(d) > 1.0 else self.yaw
        start = self._sp[1].copy() if self._sp is not None and self._sp[0] == "pos" else self.pos.copy()
        seg = xyz - start
        length = float(np.linalg.norm(seg))
        t0, t_ros0 = time.monotonic(), self.ros_time()
        arrived_at = None
        while time.monotonic() - t0 < timeout:
            if self.aborted or not self.node.context.ok():
                return False
            if speed and length > 1e-3:
                s = min(length, speed * (self.ros_time() - t_ros0))
                self.set_position(start + seg * (s / length), yaw)
                carrot_done = s >= length
            else:
                self.set_position(xyz, yaw)
                carrot_done = True
            err = np.linalg.norm(self.pos - xyz)
            slow = speed_tol is None or np.linalg.norm(self.vel) < speed_tol
            if carrot_done and err < tol and slow:
                arrived_at = arrived_at or time.monotonic()
                if time.monotonic() - arrived_at >= settle:
                    return True
            else:
                arrived_at = None
            time.sleep(0.02)
        self.log.warn(f"goto {np.round(xyz, 2)} timed out, at {np.round(self.pos, 2)}")
        return False

    def follow_path(self, waypoints, tol=0.4, **kw):
        for wp in waypoints:
            if not self.goto(wp, tol=tol, **kw):
                return False
        return True

    def land(self, timeout=60.0):
        self._sp = None  # stop streaming first, or a setpoint sent after LAND can pull the vehicle out of it
        if self.backend == "sim":
            self._call(self.cli_land, Trigger.Request())
        else:
            self._call(self.cli_mode, self._mv["SetMode"].Request(custom_mode="LAND"))
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout and self.node.context.ok():
            if not self.fc_state.get("armed", True):
                return True
            time.sleep(0.1)
        return False

    def abort(self, reason="", land=True):
        """Stop all setpoints for good (any thread) and land. A mission thread blocked in goto() gets False.

        land=False only stops the setpoints: use it when the pilot has taken over on the RC,
        so a LAND command does not fight them.
        """
        self.aborted = True
        self._sp = None
        self.log.error(f"ABORT: {reason}" + (" - landing" if land else " - setpoints stopped, pilot has control"))
        if not land:
            return True
        try:
            return self.land()
        except RuntimeError as e:
            self.log.error(f"abort: land failed ({e}) - pilot must take over")
            return False

    # ------------------------------------------------------------------ payload / gimbal
    def gimbal(self, pitch_deg, yaw_deg=0.0):
        self.pub_gimbal.publish(Vector3(x=0.0, y=float(pitch_deg), z=float(yaw_deg)))

    def winch_length(self, length):
        self.pub_winch.publish(Float32(data=float(length)))

    def release_payload(self):
        r = self._call(self.cli_release, Trigger.Request())
        self.log.info(f"release -> {r.success}: {r.message}")
        return r.success
