"""Harness for the phased tests: start gate, safety watchdog, abort, PASS/FAIL record.

    ros2 launch skyscan_phases phase.launch.py phase:=p1_hover               (target:=sim)
    ros2 launch skyscan_phases phase.launch.py phase:=p1_hover target:=drone record:=true

The tests themselves are in phases.py and fly through skyscan_mission's Vehicle, the same
API the mission uses. When a test fails, fix the cause in skyscan_mission / skyscan_mavlink /
the drivers / the .parm files, not with a workaround here, then run the test again.

Take-off modes (config/phases.yaml -> safety.<target>.takeoff, or takeoff:=):
    auto    the Jetson arms and takes off (after /skyscan/phase/start unless autostart)
    pilot   the pilot takes off in LOITER and switches to GUIDED to start the test; switching
            out of GUIDED at any time stops the test and leaves the pilot in control

Watchdog (every 0.1 s while flying): altitude, distance from take-off, test duration, pose
age. Any breach -> Vehicle.abort() -> LAND.

Published  /skyscan/phase/result  std_msgs/String JSON (latched), also written to log_dir
           /skyscan/phase/marker  std_msgs/String (latched): marker pattern ("4X4_50:23") a phase
                                  read, sent as soon as it is confirmed (the bench console shows it)
Services   /skyscan/phase/start   std_srvs/Trigger
           /skyscan/phase/abort   std_srvs/Trigger  -> LAND
"""
import datetime
import json
import math
import os
import threading
import time
import traceback
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Range
from std_msgs.msg import String
from std_srvs.srv import Trigger

from skyscan_mission.vehicle_interface import Vehicle

from .phases import PHASES


class PhaseAbort(Exception):
    pass


def load_params(cfg, phase, target):
    """(test parameters, safety parameters) for a phase on a target: phases.<p> + overrides.<target>.<p>."""
    p = dict(cfg["phases"].get(phase) or {})
    p.update(((cfg.get("overrides") or {}).get(target) or {}).get(phase) or {})
    return p, dict(cfg["safety"][target])


class PhaseRunner(Node):
    def __init__(self):
        super().__init__("skyscan_phase")
        dyn = ParameterDescriptor(dynamic_typing=True)
        for name, default in (("phase", ""), ("target", "sim"), ("config", ""), ("takeoff", ""),
                              ("autostart", ""), ("backend", "sim"), ("log_dir", "~/skyscan_test_logs")):
            self.declare_parameter(name, default, dyn)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.phase, self.target = gp("phase"), gp("target")
        if self.phase not in PHASES:
            raise SystemExit(f"unknown phase '{self.phase}', have {list(PHASES)}")
        path = gp("config") or Path(get_package_share_directory("skyscan_phases")) / "config" / "phases.yaml"
        with open(path) as f:
            self.cfg = yaml.safe_load(f)
        self.p, self.safety = load_params(self.cfg, self.phase, self.target)
        if gp("takeoff"):
            self.safety["takeoff"] = gp("takeoff")
        a = gp("autostart")
        if a not in ("", None):
            self.safety["autostart"] = a if isinstance(a, bool) else str(a).lower() in ("true", "1")
        self.log_dir = Path(os.path.expanduser(gp("log_dir")))
        func, flies = PHASES[self.phase]
        self.func, self.flies = func, flies and self.p.get("fly", True)

        self.v = Vehicle(self, backend=gp("backend"))
        self.home, self.home_yaw, self.ground_z = np.zeros(3), 0.0, 0.0
        self.flying = False
        self.abort_reason = None
        self.started = threading.Event()
        self.t_start = time.monotonic()
        self.pose_rx = 0.0
        self.trail = []        # (monotonic t, map position) while flying, 10 Hz
        self.checks, self.metrics, self.notes = [], {}, []
        self.cam_frames = 0
        self.markers = []      # ArUco detections with "rx" (monotonic receive time)
        self.ranges = {}       # topic -> (range, monotonic receive time)
        self.arena = None

        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_pose, 10)
        self.create_subscription(CameraInfo, "/skyscan/camera/camera_info", self._on_cam, 10)
        self.create_subscription(String, "/skyscan/perception/markers", self._on_markers, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/skyscan/sim/arena", self._on_arena, latched)
        best_effort = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic in set(self.p.get("range_topics") or []) | ({self.p["range_topic"]} if "range_topic" in self.p else set()):
            self.create_subscription(Range, topic, lambda m, t=topic: self._on_range(t, m), best_effort)
        self.pub_result = self.create_publisher(String, "/skyscan/phase/result", latched)
        self.pub_marker = self.create_publisher(String, "/skyscan/phase/marker", latched)
        self.create_service(Trigger, "/skyscan/phase/start", self._srv_start)
        self.create_service(Trigger, "/skyscan/phase/abort", self._srv_abort)
        threading.Thread(target=self._watchdog, daemon=True).start()

    # ---------------------------------------------------------------- callbacks
    def _on_pose(self, m):
        self.pose_rx = time.monotonic()

    def _on_cam(self, m):
        self.cam_frames += 1

    def _on_markers(self, m):
        now = time.monotonic()
        self.markers = [d for d in self.markers if now - d["rx"] < 60.0]
        for d in json.loads(m.data):
            d["rx"] = now
            self.markers.append(d)

    def _on_arena(self, m):
        self.arena = json.loads(m.data)["arena"]

    def _on_range(self, topic, m):
        self.ranges[topic] = (m.range, time.monotonic())

    def _srv_start(self, req, res):
        self.started.set()
        res.success, res.message = True, f"starting {self.phase}"
        return res

    def _srv_abort(self, req, res):
        self.abort("abort requested on /skyscan/phase/abort")
        res.success, res.message = True, "aborting: LAND"
        return res

    # ---------------------------------------------------------------- safety
    def abort(self, reason, land=True):
        if self.abort_reason is not None:
            return
        self.abort_reason = reason
        self.get_logger().error(f"ABORT: {reason}")
        if land:
            threading.Thread(target=self.v.abort, args=(reason,), daemon=True).start()
        else:
            self.v.abort(reason, land=False)

    def _watchdog(self):
        pilot_mode = self.safety["takeoff"] == "pilot" or self.target == "drone"
        while rclpy.ok():
            time.sleep(0.1)
            if not self.flying or self.abort_reason is not None or self.v.pos is None:
                continue
            pos = self.v.pos.copy()
            self.trail.append((time.monotonic(), pos))
            s = self.safety
            alt = pos[2] - self.ground_z
            radius = float(np.linalg.norm(pos[:2] - self.home[:2]))
            mode = self.v.fc_state.get("mode", "")
            if pilot_mode and mode and mode != "GUIDED":
                self.abort(f"pilot took over (mode {mode})", land=False)
            elif alt > s["max_alt"]:
                self.abort(f"altitude {alt:.1f} m > max_alt {s['max_alt']} m")
            elif radius > s["max_radius"]:
                self.abort(f"{radius:.1f} m from take-off > max_radius {s['max_radius']} m")
            elif time.monotonic() - self.t_start > s["phase_timeout"]:
                self.abort(f"test took longer than phase_timeout {s['phase_timeout']} s")
            elif time.monotonic() - self.pose_rx > 1.0:
                self.abort("no pose for 1 s")

    # ---------------------------------------------------------------- helpers for phases.py
    def check(self):
        if self.abort_reason is not None or self.v.aborted:
            raise PhaseAbort(self.abort_reason or "aborted")
        if not rclpy.ok():
            raise PhaseAbort("ROS is shutting down")

    def fail(self, reason):
        raise PhaseAbort(reason)

    def sleep(self, seconds):
        """Sleep in ROS time, raising if the test is aborted meanwhile."""
        clock = self.get_clock()
        end = clock.now().nanoseconds + seconds * 1e9
        while clock.now().nanoseconds < end:
            self.check()
            time.sleep(0.02)

    def wait(self, cond, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.check()
            if cond():
                return True
            time.sleep(0.05)
        return False

    def at(self, dx, dy, alt):
        """Map position of (forward dx, left dy, alt above ground) relative to the take-off point and heading."""
        c, s = math.cos(self.home_yaw), math.sin(self.home_yaw)
        return np.array([self.home[0] + c * dx - s * dy, self.home[1] + s * dx + c * dy, self.ground_z + alt])

    def heading(self, deg=0.0):
        """Map yaw (rad) of a heading given in degrees relative to the take-off heading."""
        return self.home_yaw + math.radians(deg)

    def takeoff(self, alt):
        if self.safety["takeoff"] == "pilot":
            return self.goto(0.0, 0.0, alt, settle=1.0, speed_tol=0.3)
        if not self.v.arm():
            self.fail("arming failed")
        self.flying = True
        ok = self.v.takeoff(self.ground_z + alt, timeout=60.0)
        self.check()
        if not ok:
            self.fail("take-off timed out")
        return self.v.pos.copy()

    def goto_map(self, xyz, yaw, **kw):
        ok = self.v.goto(xyz, yaw=yaw, **kw)
        self.check()
        if not ok:
            self.fail(f"goto {np.round(xyz, 2)} timed out at {np.round(self.v.pos, 2)}")
        return np.array(xyz, float)

    def goto(self, dx, dy, alt, heading=0.0, **kw):
        """Fly to a take-off-relative point (see at()); raises on timeout or abort."""
        return self.goto_map(self.at(dx, dy, alt), self.heading(heading), **kw)

    def hold(self, seconds):
        """Keep the current setpoint for `seconds`; returns the positions flown meanwhile (N x 3)."""
        t0 = time.monotonic()
        self.sleep(seconds)
        return self.trail_since(t0)

    def trail_since(self, t0):
        return np.array([p for t, p in list(self.trail) if t >= t0]).reshape(-1, 3)

    def markers_since(self, t0):
        return [d for d in list(self.markers) if d["rx"] >= t0]

    def range(self, topic, max_age=0.5):
        """Latest reading of a Range topic, or None if nothing arrived in the last max_age s."""
        r = self.ranges.get(topic)
        return r[0] if r and time.monotonic() - r[1] < max_age else None

    def corridor(self, spec):
        """A corridor dict in the map frame: a name looked up in /skyscan/sim/arena, or an inline take-off-relative dict."""
        if isinstance(spec, str):
            if not self.wait(lambda: self.arena is not None, 5.0):
                self.fail(f"no /skyscan/sim/arena to look up '{spec}': give the corridor inline in phases.yaml")
            return next(o for o in self.arena["objects"] if o.get("name") == spec)
        c = dict(spec)
        c["start"] = self.at(spec["start"][0], spec["start"][1], 0.0)[:2].tolist()
        c["heading"] = math.degrees(self.home_yaw) + spec.get("heading", 0.0)
        return c

    def expect(self, name, ok, value=None):
        """A pass condition. The test passes only if every expect() holds."""
        ok = bool(ok)
        self.checks.append({"name": name, "ok": ok, "value": value})
        self.get_logger().info(f"   [{'ok' if ok else 'FAILED'}] {name}" + ("" if value is None else f" = {value}"))

    def metric(self, name, value):
        self.metrics[name] = value
        self.get_logger().info(f"   {name} = {value}")

    def send_text(self, text):
        """Send a read marker pattern to the laptop right away (/skyscan/phase/marker, latched)."""
        self.pub_marker.publish(String(data=text))
        self.get_logger().info(f"   sent to laptop: {text!r}")

    def note(self, text):
        self.notes.append(text)
        self.get_logger().warn(text)

    # ---------------------------------------------------------------- run
    def _start_gate(self):
        log = self.get_logger()
        if not self.flies:
            self.wait(lambda: self.v.pos is not None, 10.0)
        elif self.safety["takeoff"] == "pilot":
            log.warn("PILOT: arm and take off in LOITER, climb above 1 m, then switch to GUIDED to start. "
                     "Switch back to LOITER at any time to take over.")
            while not (self.v.fc_state.get("armed") and self.v.fc_state.get("mode") == "GUIDED"
                       and self.v.fc_state.get("agl", 0.0) > 1.0 and self.v.pos is not None):
                time.sleep(0.05)
            self.ground_z = self.v.pos[2] - self.v.fc_state["agl"]
            self.flying = True
        else:
            self.v.wait_ready()
            if not self.safety["autostart"]:
                log.warn("ready: ros2 service call /skyscan/phase/start std_srvs/srv/Trigger")
                self.started.wait()
            self.ground_z = self.v.pos[2]
        if self.v.pos is not None:
            self.home = self.v.pos.copy()
            self.home_yaw = self.v.yaw
        if self.flying:
            self.v.set_position(self.v.pos, self.v.yaw)

    def _finish(self):
        s = self.safety
        if s["takeoff"] == "pilot":
            self.v.set_position(self.v.pos, self.v.yaw)
            self.note("test done, holding position: PILOT switch to LOITER and land")
            return
        if s.get("return_home"):
            here = self.v.pos.copy()
            up = max(here[2], self.ground_z + s["safe_alt"])
            self.goto_map([here[0], here[1], up], self.v.yaw, tol=0.4)
            self.goto(0.0, 0.0, up - self.ground_z, tol=0.4)
            self.goto(0.0, 0.0, 1.5, tol=0.3)
        self.flying = False  # watchdog off: LAND is not a breach
        if not self.v.land():
            self.note("landing did not complete (still armed after 60 s)")

    def _wait_landed(self, timeout=90.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout and rclpy.ok():
            if not self.v.fc_state.get("armed", True) or self.safety["takeoff"] == "pilot":
                return
            time.sleep(0.1)

    def run(self):
        log = self.get_logger()
        result, reason = "FAIL", ""
        t_wall = datetime.datetime.now()
        try:
            self._start_gate()
            self.t_start = time.monotonic()
            log.info(f"=== {self.phase} on {self.target}: "
                     f"{'flight, take-off ' + self.safety['takeoff'] if self.flies else 'no flight'} ===")
            self.func(self, self.p)
            self.check()
            if self.flies:
                self._finish()
            result = "PASS" if self.checks and all(c["ok"] for c in self.checks) else "FAIL"
        except Exception as e:  # PhaseAbort, or a bug: either way get the drone down
            result, reason = "ABORT", str(e) or type(e).__name__
            if not isinstance(e, PhaseAbort):
                log.error(traceback.format_exc())
            if self.flying:
                self.abort(reason)
                self._wait_landed()
        self.flying = False
        self._record(result, reason, t_wall)

    def _record(self, result, reason, t_wall):
        rec = {"phase": self.phase, "target": self.target, "result": result, "reason": reason,
               "start": t_wall.isoformat(timespec="seconds"), "duration_s": round(time.monotonic() - self.t_start, 1),
               "takeoff": self.safety["takeoff"] if self.flies else None, "checks": self.checks,
               "metrics": self.metrics, "notes": self.notes, "params": self.p}
        self.log_dir.mkdir(parents=True, exist_ok=True)
        path = self.log_dir / f"{t_wall:%Y%m%d_%H%M%S}_{self.phase}_{self.target}.json"
        path.write_text(json.dumps(rec, indent=2, default=float))
        self.pub_result.publish(String(data=json.dumps(rec, default=float)))
        log = self.get_logger()
        line = f"=== {self.phase} {self.target}: {result}" + (f" ({reason})" if reason else "") + " ==="
        (log.info if result == "PASS" else log.error)(line)
        log.info(f"record: {path}  ->  add a row to src/skyscan_phases/TEST_LOG.md")


def main():
    rclpy.init()
    node = PhaseRunner()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        node.run()
    except KeyboardInterrupt:
        if node.flying:
            node.v.abort("Ctrl-C")
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
