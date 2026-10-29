"""ROS 2 wrapper around SkyScanSim.

The vehicle side speaks the same topics/types MAVROS uses, so mission code written
against this sim talks to the real Cube Orange+ (ArduPilot + MAVROS) with only the
arming / mode / land calls swapped (see skyscan_mission/vehicle_interface.py).

Published
  /mavros/local_position/pose            geometry_msgs/PoseStamped   (map, ENU)
  /mavros/local_position/velocity_local  geometry_msgs/TwistStamped  (map, ENU)
  /mavros/local_position/odom            nav_msgs/Odometry
  /mavros/imu/data                       sensor_msgs/Imu             (base_link, FLU)
  /mavros/rangefinder/rangefinder        sensor_msgs/Range
  /skyscan/range/<name>                  sensor_msgs/Range  obstacle sensors (drone.yaml sensors.range_sensors)
  /skyscan/fc/state                     std_msgs/String  JSON {armed, mode}
  /skyscan/camera/image_raw              sensor_msgs/Image (rgb8)
  /skyscan/camera/camera_info            sensor_msgs/CameraInfo
  /skyscan/camera/pose                   geometry_msgs/PoseStamped  optical frame in map
  /skyscan/winch/state                   std_msgs/String  JSON
  /skyscan/payload/pose                  geometry_msgs/PoseStamped
  /skyscan/sim/events                    std_msgs/String  JSON (collisions, red-zone overflights, delivery result)
  /clock, /tf
Subscribed
  /mavros/setpoint_position/local        geometry_msgs/PoseStamped
  /mavros/setpoint_velocity/cmd_vel      geometry_msgs/TwistStamped (linear ENU + angular.z yaw rate)
  /skyscan/gimbal/cmd                    geometry_msgs/Vector3  (y = pitch deg, z = yaw deg; SIYI convention)
  /skyscan/winch/cmd_length              std_msgs/Float32 (m of line)
Services
  /skyscan/fc/arm       std_srvs/SetBool   (real drone: /mavros/set_mode GUIDED + /mavros/cmd/arming)
  /skyscan/fc/land      std_srvs/Trigger   (real drone: /mavros/set_mode LAND)
  /skyscan/winch/release std_srvs/Trigger
  /skyscan/sim/reset    std_srvs/Trigger
"""
import array
import json
import math
import os
import threading
import time

os.environ.setdefault("MUJOCO_GL", "egl")  # offscreen camera rendering; viewer uses its own GLFW window

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped, Vector3  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, Imu, Range  # noqa: E402
from std_msgs.msg import Float32, String  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

from .sim_core import SkyScanSim  # noqa: E402


def quat_from_R(R):
    """Rotation matrix -> (w, x, y, z)."""
    import mujoco

    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R).flatten())
    return q


def yaw_from_quat(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class SimNode(Node):
    def __init__(self):
        super().__init__("skyscan_sim")
        self.declare_parameter("config_dir", "")
        self.declare_parameter("drone_config", "")
        self.declare_parameter("arena_config", "")
        self.declare_parameter("sim_config", "")
        self.declare_parameter("headless", False)
        self.declare_parameter("real_time_factor", -1.0)
        self.declare_parameter("camera_enabled", True)
        self.declare_parameter("autopilot", "")   # internal | sitl  (default: sim.yaml)

        from .config import load_configs

        gp = lambda n: self.get_parameter(n).value or None  # noqa: E731
        d, a, s = load_configs(gp("config_dir"), gp("drone_config"), gp("arena_config"), gp("sim_config"))
        self.sim = SkyScanSim(drone_cfg=d, arena_cfg=a, sim_cfg=s)
        self.get_logger().info(f"world: {self.sim.xml_path}")
        self.cfg = s
        self.rtf = self.get_parameter("real_time_factor").value
        if self.rtf <= 0:
            self.rtf = s["viewer"].get("real_time_factor", 1.0)
        self.headless = self.get_parameter("headless").value or not s["viewer"].get("enabled", True)
        self.camera_enabled = self.get_parameter("camera_enabled").value
        self.autopilot = self.get_parameter("autopilot").value or s.get("autopilot", "internal")
        self.sitl = self.autopilot == "sitl"
        self.sim.external_fc = self.sitl
        if self.sitl:
            from .sitl_json import ArduPilotJSON

            self.json = ArduPilotJSON(port=s["sitl"]["json_port"])
            self.get_logger().info(f"autopilot: ArduPilot SITL, JSON physics on udp:{s['sitl']['json_port']}")
        self.lock = threading.Lock()
        r = s["ros"]
        self.f_map, self.f_base, self.f_cam = r["frame_map"], r["frame_base"], r["frame_camera"]
        self.noise = s.get("noise", {})
        self.rng = np.random.default_rng(1)

        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        P = self.create_publisher
        self.pub_pose = P(PoseStamped, "/mavros/local_position/pose", 10)
        self.pub_vel = P(TwistStamped, "/mavros/local_position/velocity_local", 10)
        self.pub_odom = P(Odometry, "/mavros/local_position/odom", 10)
        self.pub_imu = P(Imu, "/mavros/imu/data", 10)
        self.pub_range = P(Range, "/mavros/rangefinder/rangefinder", 10)
        self.pub_fc = P(String, "/skyscan/fc/state", 10)
        self.pub_img = P(Image, "/skyscan/camera/image_raw", sensor_qos)
        self.pub_info = P(CameraInfo, "/skyscan/camera/camera_info", 10)
        self.pub_campose = P(PoseStamped, "/skyscan/camera/pose", 10)
        self.pub_winch = P(String, "/skyscan/winch/state", 10)
        self.pub_payload = P(PoseStamped, "/skyscan/payload/pose", 10)
        self.pub_events = P(String, "/skyscan/sim/events", latched)
        self.pub_clock = P(Clock, "/clock", 10)
        self.pub_arena = P(String, "/skyscan/sim/arena", latched)
        self.pub_gt = P(PoseStamped, "/skyscan/sim/ground_truth/pose", 10)
        self.range_cfg = self.sim.drone_cfg["sensors"].get("range_sensors") or []
        self.pub_ranges = {rs["name"]: P(Range, f"/skyscan/range/{rs['name']}", sensor_qos) for rs in self.range_cfg}
        self.tf = TransformBroadcaster(self)

        S = self.create_subscription
        if not self.sitl:  # with SITL, ArduPilot (via the MAVLink bridge) owns these
            S(PoseStamped, "/mavros/setpoint_position/local", self.on_pos_sp, 10)
            S(TwistStamped, "/mavros/setpoint_velocity/cmd_vel", self.on_vel_sp, 10)
            self.create_service(SetBool, "/skyscan/fc/arm", self.srv_arm)
            self.create_service(Trigger, "/skyscan/fc/land", self.srv_land)
        S(Vector3, "/skyscan/gimbal/cmd", self.on_gimbal, 10)
        S(Float32, "/skyscan/winch/cmd_length", self.on_winch, 10)
        self.create_service(Trigger, "/skyscan/winch/release", self.srv_release)
        self.create_service(Trigger, "/skyscan/sim/reset", self.srv_reset)

        # arena description for mission / rviz tooling (the ground truth layout)
        self.pub_arena.publish(String(data=json.dumps({"markers": self.sim.info["markers"], "arena": a})))
        self._n_events = 0
        self._n_red = 0

    # ---------------------------------------------------------------- callbacks
    def on_pos_sp(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        yaw = yaw_from_quat(q.x, q.y, q.z, q.w) if (q.x or q.y or q.z or q.w) else None
        with self.lock:
            self.sim.set_position([p.x, p.y, p.z], yaw)

    def on_vel_sp(self, msg):
        v = msg.twist.linear
        with self.lock:
            self.sim.set_velocity([v.x, v.y, v.z], msg.twist.angular.z)

    def on_gimbal(self, msg):
        with self.lock:
            self.sim.set_gimbal(msg.y, msg.z)

    def on_winch(self, msg):
        with self.lock:
            self.sim.set_winch_length(msg.data)

    def srv_arm(self, req, res):
        with self.lock:
            res.success = self.sim.arm() if req.data else self.sim.disarm()
        res.message = "armed" if req.data else "disarmed"
        return res

    def srv_land(self, req, res):
        with self.lock:
            res.success = self.sim.land()
        res.message = "landing" if res.success else "not armed"
        return res

    def srv_release(self, req, res):
        with self.lock:
            res.success, res.message = self.sim.release_payload()
        if res.success:
            self._event({"type": "delivery", **self.sim.delivery})
        return res

    def srv_reset(self, req, res):
        with self.lock:
            self.sim.reset()
        res.success, res.message = True, "reset"
        return res

    # ---------------------------------------------------------------- publishing
    def stamp(self):
        t = self.sim.time
        return Time(sec=int(t), nanosec=int((t % 1) * 1e9))

    def _event(self, ev):
        self.pub_events.publish(String(data=json.dumps(ev)))
        self.get_logger().warn(f"EVENT {ev}")

    def _n(self, key, shape):
        sd = self.noise.get(key, 0.0)
        return self.rng.normal(0, sd, shape) if sd > 0 else np.zeros(shape)

    def publish_state(self):
        st = self.sim.state
        stamp = self.stamp()
        pos = st["pos"] + self._n("pos", 3)
        vel = st["vel"] + self._n("vel", 3)
        w, x, y, z = st["quat"]

        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = stamp, self.f_map
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, pos)
        ps.pose.orientation.w, ps.pose.orientation.x = float(w), float(x)
        ps.pose.orientation.y, ps.pose.orientation.z = float(y), float(z)
        self.pub_gt.publish(ps)
        self.publish_ranges(stamp)  # not ArduPilot sensors: published in SITL mode too
        if self.sitl:
            self.publish_tf(st, ps)
            return  # vehicle topics come from ArduPilot through the MAVLink bridge
        self.pub_pose.publish(ps)

        tw = TwistStamped()
        tw.header = ps.header
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = map(float, vel)
        tw.twist.angular.x, tw.twist.angular.y, tw.twist.angular.z = map(float, st["omega"])
        self.pub_vel.publish(tw)

        od = Odometry()
        od.header = ps.header
        od.child_frame_id = self.f_base
        od.pose.pose = ps.pose
        vb = st["R"].T @ vel  # nav_msgs twist is in child frame
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = map(float, vb)
        od.twist.twist.angular = tw.twist.angular
        self.pub_odom.publish(od)

        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, self.f_base
        imu.orientation = ps.pose.orientation
        g = st["omega"] + self._n("gyro", 3)
        a = st["acc"] + self._n("accel", 3)
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = map(float, g)
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, a)
        self.pub_imu.publish(imu)

        rg = Range()
        rg.header.stamp, rg.header.frame_id = stamp, "rangefinder"
        rg.radiation_type = Range.INFRARED
        rg.field_of_view = 0.04
        rg.min_range, rg.max_range = 0.1, float(self.sim.drone_cfg["sensors"]["rangefinder_max"])
        rg.range = float(st["range"] + self._n("range", 1)[0]) if st["range"] >= 0 else float("inf")
        self.pub_range.publish(rg)

        self.pub_fc.publish(String(data=json.dumps({"armed": st["armed"], "mode": st["mode"],
                                                    "agl": round(float(st["agl"]), 3)})))

        self.publish_tf(st, ps)

    def publish_ranges(self, stamp):
        dist = self.sim.range_sensors()
        for rs in self.range_cfg:
            m = Range()
            m.header.stamp, m.header.frame_id = stamp, rs["name"]
            m.radiation_type = Range.ULTRASOUND
            m.field_of_view = math.radians(rs.get("fov_deg", 15.0))
            m.min_range, m.max_range = float(rs.get("min", 0.02)), float(rs["max"])
            d = dist[rs["name"]]
            m.range = float(d + self._n("range", 1)[0]) if d >= 0 else float("inf")
            self.pub_ranges[rs["name"]].publish(m)

    def publish_tf(self, st, ps):
        stamp = ps.header.stamp
        t = TransformStamped()
        t.header = ps.header
        t.child_frame_id = self.f_base
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, st["pos"])
        t.transform.rotation = ps.pose.orientation
        cp, cR = self.sim.camera_pose()
        tc = TransformStamped()
        tc.header.stamp, tc.header.frame_id, tc.child_frame_id = stamp, self.f_base, self.f_cam
        rel_p = st["R"].T @ (cp - st["pos"])
        qw, qx, qy, qz = quat_from_R(st["R"].T @ cR)
        tc.transform.translation.x, tc.transform.translation.y, tc.transform.translation.z = map(float, rel_p)
        tc.transform.rotation.w, tc.transform.rotation.x = float(qw), float(qx)
        tc.transform.rotation.y, tc.transform.rotation.z = float(qy), float(qz)
        self.tf.sendTransform([t, tc])

    def publish_winch(self):
        ps_ = self.sim.payload_state()
        self.pub_winch.publish(String(data=json.dumps({
            "length": round(float(ps_["winch_length"]), 3), "target": round(float(ps_["winch_target"]), 3),
            "stowed": ps_["stowed"], "released": ps_["released"], "payload_on_ground": bool(ps_["on_ground"])})))
        p = PoseStamped()
        p.header.stamp, p.header.frame_id = self.stamp(), self.f_map
        p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, ps_["pos"])
        p.pose.orientation.w = 1.0
        self.pub_payload.publish(p)
        while self._n_events < len(self.sim.collisions):
            self._event({"type": "collision", **self.sim.collisions[self._n_events]})
            self._n_events += 1
        while self._n_red < len(self.sim.red_incursions):
            self._event({"type": "red_zone", **self.sim.red_incursions[self._n_red]})
            self._n_red += 1

    def publish_camera(self):
        img = self.sim.render_camera()
        stamp = self.stamp()
        # pose first, so a detector that receives the image can already look up its pose
        cp, cR = self.sim.camera_pose()
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = stamp, self.f_map
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, cp)
        qw, qx, qy, qz = quat_from_R(cR)
        ps.pose.orientation.w, ps.pose.orientation.x = float(qw), float(qx)
        ps.pose.orientation.y, ps.pose.orientation.z = float(qy), float(qz)
        self.pub_campose.publish(ps)
        msg = Image()
        msg.header.stamp, msg.header.frame_id = stamp, self.f_cam
        msg.height, msg.width = img.shape[:2]
        msg.encoding, msg.step = "rgb8", img.shape[1] * 3
        # array.array skips rclpy's per-element validation (bytes/list take ~2 s per HD frame)
        msg.data = array.array("B", img.tobytes())
        self.pub_img.publish(msg)
        k = self.sim.camera_intrinsics()
        ci = CameraInfo()
        ci.header = msg.header
        ci.width, ci.height = k["width"], k["height"]
        ci.distortion_model = "plumb_bob"
        ci.d = [0.0] * 5
        ci.k = [k["fx"], 0.0, k["cx"], 0.0, k["fy"], k["cy"], 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [k["fx"], 0.0, k["cx"], 0.0, 0.0, k["fy"], k["cy"], 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_info.publish(ci)

    # ---------------------------------------------------------------- main loop
    def run(self):
        viewer = None
        if not self.headless:
            import mujoco.viewer

            viewer = mujoco.viewer.launch_passive(self.sim.model, self.sim.data, show_left_ui=False)
            viewer.cam.type = 1  # mjCAMERA_TRACKING
            viewer.cam.trackbodyid = self.sim.body
            viewer.cam.distance, viewer.cam.elevation, viewer.cam.azimuth = 4.0, -20, 180

        r = self.cfg["ros"]
        cam_rate = self.sim.drone_cfg["gimbal"]["camera"]["rate"]
        self._next = {"state": 0.0, "winch": 0.0, "cam": 0.0}
        fps = self.cfg["viewer"].get("fps", 60)
        last_sync = 0.0

        def publish_due():
            t = self.sim.time
            self.pub_clock.publish(Clock(clock=self.stamp()))
            if t >= self._next["state"]:
                self.publish_state()
                self._next["state"] = t + 1.0 / r["state_rate"]
            if t >= self._next["winch"]:
                self.publish_winch()
                self._next["winch"] = t + 1.0 / r["winch_rate"]
            if self.camera_enabled and t >= self._next["cam"]:
                self.publish_camera()
                self._next["cam"] = t + 1.0 / cam_rate

        try:
            if self.sitl:
                # Lock-step with ArduPilot: one physics frame per servo packet.
                waiting_logged = False
                while rclpy.ok() and (viewer is None or viewer.is_running()):
                    pkt = self.json.recv()
                    if pkt is None:
                        if not self.json.connected and not waiting_logged:
                            self.get_logger().info("waiting for ArduPilot SITL ...")
                            waiting_logged = True
                    else:
                        with self.lock:
                            dt = 1.0 / max(pkt.frame_rate, 1)
                            if abs(self.sim.model.opt.timestep - dt) > 1e-9:
                                self.sim.model.opt.timestep = dt
                                self.sim.dt = dt
                                self.get_logger().info(f"SITL frame rate {pkt.frame_rate} Hz")
                            self.sim.set_motor_pwm(pkt.pwm)
                            if viewer is not None:
                                with viewer.lock():
                                    self.sim.step(1)
                            else:
                                self.sim.step(1)
                            st = self.sim.state
                            self.json.send(self.json.fdm_from_state(
                                self.sim.time, st["pos"], st["vel"], st["R"], st["omega"], st["acc"], st["range"]))
                            publish_due()
                    if viewer is not None and time.monotonic() - last_sync > 1.0 / fps:
                        viewer.sync()
                        last_sync = time.monotonic()
                return

            wall0, sim0 = time.monotonic(), self.sim.time
            max_chunk = int(0.05 / self.sim.dt)
            while rclpy.ok() and (viewer is None or viewer.is_running()):
                target = sim0 + (time.monotonic() - wall0) * self.rtf
                n = min(max_chunk, int((target - self.sim.time) / self.sim.dt))
                if n <= 0:
                    time.sleep(0.001)
                    continue
                with self.lock:
                    if viewer is not None:
                        with viewer.lock():
                            self.sim.step(n)
                    else:
                        self.sim.step(n)
                    publish_due()
                if self.sim.time < sim0:  # reset happened
                    wall0, sim0 = time.monotonic(), self.sim.time
                    self._next = {"state": 0.0, "winch": 0.0, "cam": 0.0}
                if viewer is not None and time.monotonic() - last_sync > 1.0 / fps:
                    viewer.sync()
                    last_sync = time.monotonic()
                lag = self.sim.time - (sim0 + (time.monotonic() - wall0) * self.rtf)
                if lag < -0.5:  # cannot keep up: drop the backlog instead of spiralling
                    wall0, sim0 = time.monotonic(), self.sim.time
        finally:
            if viewer is not None:
                viewer.close()
            self.sim.close()


def main():
    rclpy.init()
    node = SimNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
