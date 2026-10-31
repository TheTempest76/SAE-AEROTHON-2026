"""Baseline end-to-end Mission 2 run - a starting point, not the final mission logic.

    lift off -> read the Target A ArUco marker (its pattern = the delivery marker to find)
    -> fly straight to the delivery zone (geofence from mission.yaml) and lawn-mower it, starting at
       the corner nearest the drone; every marker's pattern is compared with Target A's, others are
       skipped. A marker counts only after several agreeing sightings at one place (marker_match.py)
    -> lanes spaced to the camera's readable footprint; red zones seen by the camera are never flown
       over: the first time a lane runs into one, circle it at a safe distance (maps it and covers the
       strip beside it), keep mowing in front of it, and sweep the part behind it once it is beside us
    -> centre over the matching marker at 5 m (re-checking its pattern) -> lower payload, release
    -> turn round, find the exit corridor by the blue cloth at its mouth, fly it -> land

Exit corridor: the camera finds its mouth (cloth pose); inside, the obstacles are mapped live from the
range sensors (/skyscan/range/*) into an occupancy grid (corridor_nav.CorridorMap) and the drone
flies lanes through cells the sensors have seen free, sweeping its yaw when the way ahead is unknown.

Safety, as the phase runner's (mission.yaml -> safety.<target>):
  start gate   take-off auto (the mission arms; after /skyscan/mission/start unless autostart) or pilot
               (the pilot takes off in LOITER, switching to GUIDED starts the mission)
  watchdog     every 0.1 s while flying: altitude, distance from take-off, mission duration, pose age.
               Any breach -> LAND. Pilot mode: leaving GUIDED stops the mission for good (no LAND sent)
  abort        /skyscan/mission/abort (std_srvs/Trigger, the bench console's ABORT) -> LAND

    ros2 run skyscan_mission demo_mission                                    (target:=sim)
    ros2 run skyscan_mission demo_mission --ros-args -p target:=drone        (overrides.drone, safety.drone)

Known shortcut (marked TODO) that the real mission must replace:
  * "payload on ground" comes from the sim; on hardware use winch line tension/slack.
"""
import collections
import json
import math
import threading
import time
import traceback
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Range
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .corridor_nav import CorridorMap
from .marker_match import MarkerTracks, vote
from .search import DeliveryZone, RedMap, gps_to_local
from .vehicle_interface import Vehicle


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def merged(base, over):
    """base with over merged in, nested dicts key by key (mission.yaml overrides.<target>)."""
    out = dict(base)
    for k, v in (over or {}).items():
        out[k] = merged(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


class MissionAbort(Exception):
    pass


class DemoMission(Node):
    def __init__(self):
        super().__init__("skyscan_demo_mission")
        dyn = ParameterDescriptor(dynamic_typing=True)
        for name, default in (("mission_config", ""), ("target", "sim"), ("takeoff", ""), ("autostart", "")):
            self.declare_parameter(name, default, dyn)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        p = gp("mission_config")
        if not p:
            from ament_index_python.packages import get_package_share_directory

            p = Path(get_package_share_directory("skyscan_mission")) / "config" / "mission.yaml"
        raw = yaml.safe_load(open(p))
        self.platform = gp("target")  # sim | drone (self.target is the Target A pattern)
        self.cfg = merged(raw, (raw.get("overrides") or {}).get(self.platform))
        self.safety = dict(self.cfg["safety"][self.platform])
        if gp("takeoff"):
            self.safety["takeoff"] = gp("takeoff")
        a = gp("autostart")
        if a not in ("", None):
            self.safety["autostart"] = a if isinstance(a, bool) else str(a).lower() in ("true", "1")
        self.v = Vehicle(self, backend=self.cfg["backend"])
        self.home, self.ground_z, self.max_radius = np.zeros(3), 0.0, None
        self.flying = False
        self.abort_reason = None
        self.started = threading.Event()
        self.t_start = time.monotonic()
        self.pose_rx = 0.0
        self.zone = DeliveryZone.from_config(self.cfg["delivery_zone"])
        # points in the delivery_zone frame: a wrong frame or a missing value fails here, on the ground
        for key, p in (("scan.target_A", self.cfg["scan"]["target_A"]),
                       ("exit_corridor.expected", self.cfg["exit_corridor"]["expected"])):
            if p is None or np.min(np.linalg.norm(self.zone.corners - self._xy(p), axis=1)) > 100.0:
                raise ValueError(f"{key} = {p}: set it in the delivery_zone frame "
                                 f"({self.cfg['delivery_zone'].get('frame')}), near the zone")
        self.red = RedMap(self.zone, self.cfg["red_zone"]["buffer"])
        self._preload_no_fly()
        self.frame = self.zone.lanes(0, 0.0, 1.0)[0]  # lane frame for path planning; the search resets it
        self._red_q = collections.deque()  # outlines from the callback, merged into self.red by the mission thread
        self._red_blobs = 0
        mk = self.cfg["markers"]
        self.markers = []   # recent marker detections (2 s)
        self._mk_q = collections.deque()  # detections not yet seen by the search
        self.tracks = MarkerTracks(mk["confirm"], mk["radius"], mk["min_agreement"])
        self.cloths = {"blue": []}  # recent blobs of the exit-corridor cloth
        self.banners = []  # recent blue blobs above the horizon (the banner over the exit corridor)
        self.rejected = set()
        self.target = None  # pattern key of Target A, e.g. "4X4_50:23"
        self._deadline = None
        self.cmap = None      # CorridorMap of the corridor being flown; range readings go into it
        self._cmap_lock = threading.Lock()
        self.cam = None       # (fx, width) from camera_info, for the lane spacing
        self.circled = []     # a red cell of every red zone already circled
        self.create_subscription(CameraInfo, "/skyscan/camera/camera_info",
                                 lambda m: setattr(self, "cam", (m.k[0], m.width)), 10)
        self.create_subscription(String, "/skyscan/perception/markers", self._on_markers, 10)
        self.create_subscription(String, "/skyscan/perception/zones", self._on_zones, 10)
        for rs in self.cfg["range_sensors"]:
            rs = {**rs, "pos": np.array(rs["pos"], float), "dir": np.array(rs["dir"], float) / np.linalg.norm(rs["dir"])}
            self.create_subscription(Range, rs["topic"], lambda m, rs=rs: self._on_range(rs, m), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose",
                                 lambda m: setattr(self, "pose_rx", time.monotonic()), 10)
        self.create_service(Trigger, "/skyscan/mission/start", self._srv_start)
        self.create_service(Trigger, "/skyscan/mission/abort", self._srv_abort)
        threading.Thread(target=self._watchdog, daemon=True).start()

    def _preload_no_fly(self):
        """Measured no-fly zones (mission.yaml no_fly) go into the red map before take-off, grown so the
        total clearance is no_fly_margin; red seen by the camera is added to the same map in flight."""
        grow = max(0.0, self.cfg.get("no_fly_margin", 0.0) - self.cfg["red_zone"]["buffer"])
        for z in self.cfg.get("no_fly") or []:
            c, (w, h), a = np.array(z["center"][:2], float), z["size"], math.radians(z.get("yaw", 0.0))
            R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
            hw, hh = w / 2 + grow, h / 2 + grow
            self.red.add_polygon([c + R @ np.array(p) for p in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))])
            self.get_logger().info(f"no-fly zone '{z.get('name', '?')}' at {np.round(c, 1)} loaded into the red map")

    def _on_markers(self, m):
        now = time.monotonic()
        self.markers = [d for d in self.markers if now - d["rx"] < 2.0]
        for d in json.loads(m.data):
            d["rx"] = now
            self.markers.append(d)
            self._mk_q.append(d)

    def _on_zones(self, m):
        now = time.monotonic()
        for k in self.cloths:
            self.cloths[k] = [d for d in self.cloths[k] if now - d["rx"] < 1.0]
        self.banners = [d for d in self.banners if now - d["rx"] < 1.0]
        for d in json.loads(m.data):
            if d["world"] is None:  # above the horizon: only the banner is of use
                if d["color"] == "blue" and not d["edge"]:
                    d["rx"] = now
                    self.banners.append(d)
            elif d["color"] == "red":
                self._red_q.append(d["world"])
            elif d["color"] in self.cloths:
                d["rx"] = now
                self.cloths[d["color"]].append(d)

    def _on_range(self, rs, m):
        """A range reading into the map of the corridor being flown (sensor mount rotated by the yaw;
        roll and pitch are small at corridor speed). Below min_range is no reading, inf is no echo."""
        cmap, v = self.cmap, self.v
        if cmap is None or v.pos is None or m.range < m.min_range:
            return
        c, s = math.cos(v.yaw), math.sin(v.yaw)
        R = np.array([[c, -s], [s, c]])
        with self._cmap_lock:
            cmap.add_ray(v.pos[:2] + R @ rs["pos"], R @ rs["dir"], m.range, m.max_range)

    def _read_target_a(self, sc):
        """Hover over Target A and read its pattern: the key most reads agree on once `confirm` reads
        are in (only markers seen near target_A count). None if it cannot be read reliably."""
        mk, keys, t0 = self.cfg["markers"], [], time.monotonic()
        self.markers.clear()
        ta = self._xy(sc["target_A"])
        while time.monotonic() - t0 < sc["timeout"]:
            self._check()
            now = time.monotonic()
            for d in [d for d in self.markers if d.get("_used") is None]:
                d["_used"] = True
                if d["world"] is None or np.linalg.norm(np.subtract(d["world"], ta)) < sc["radius"]:
                    keys.append(d["key"])
            key, share, ok = vote(keys, mk["min_agreement"])
            if len(keys) >= 3 * mk["confirm"] and ok or now - t0 > sc["timeout"] / 2 and len(keys) >= mk["confirm"] and ok:
                self.get_logger().info(f"   Target A pattern {key}: {share:.0%} of {len(keys)} reads agree")
                return key
            time.sleep(0.05)
        key, share, _ = vote(keys, mk["min_agreement"])
        self.get_logger().error(f"   Target A not read reliably ({len(keys)} reads, best {key} at {share:.0%})")
        return None

    # ------------------------------------------------------------------ safety
    def _srv_start(self, req, res):
        self.started.set()
        res.success, res.message = True, "starting the mission"
        return res

    def _srv_abort(self, req, res):
        self.abort("abort requested on /skyscan/mission/abort")
        res.success, res.message = True, "aborting: LAND" if self.flying else "aborted before take-off"
        return res

    def abort(self, reason, land=True):
        if self.abort_reason is not None:
            return
        self.abort_reason = reason
        self.get_logger().error(f"ABORT: {reason}")
        if land and self.flying:
            threading.Thread(target=self.v.abort, args=(reason,), daemon=True).start()
        else:
            self.v.abort(reason, land=False)

    def _check(self):
        """Raise MissionAbort once the mission is aborted (call it between steps and in waiting loops)."""
        if self.abort_reason is not None or self.v.aborted:
            raise MissionAbort(self.abort_reason or "aborted")
        if not self.context.ok():
            raise MissionAbort("ROS is shutting down")

    def _watchdog(self):
        pilot_mode = self.safety["takeoff"] == "pilot" or self.platform == "drone"
        while rclpy.ok():
            time.sleep(0.1)
            if not self.flying or self.abort_reason is not None or self.v.pos is None:
                continue
            s, pos = self.safety, self.v.pos.copy()
            alt = pos[2] - self.ground_z
            radius = float(np.linalg.norm(pos[:2] - self.home[:2]))
            mode = self.v.fc_state.get("mode", "")
            if pilot_mode and mode and mode != "GUIDED":
                self.abort(f"pilot took over (mode {mode})", land=False)
            elif alt > s["max_alt"]:
                self.abort(f"altitude {alt:.1f} m > max_alt {s['max_alt']} m")
            elif radius > self.max_radius:
                self.abort(f"{radius:.1f} m from take-off > max_radius {self.max_radius:.1f} m")
            elif time.monotonic() - self.t_start > s["mission_timeout"]:
                self.abort(f"mission took longer than mission_timeout {s['mission_timeout']} s")
            elif time.monotonic() - self.pose_rx > 1.0:
                self.abort("no pose for 1 s")

    def _start_gate(self):
        v, s, log = self.v, self.safety, self.get_logger()
        v.wait_ready()
        if s["takeoff"] == "pilot":
            log.warn("PILOT: arm and take off in LOITER, climb above 1 m, then switch to GUIDED to start the mission. "
                     "Switch back to LOITER at any time to take over.")
            while not (v.fc_state.get("armed") and v.fc_state.get("mode") == "GUIDED" and v.fc_state.get("agl", 0.0) > 1.0):
                self._check()
                time.sleep(0.05)
            self.ground_z = v.pos[2] - v.fc_state["agl"]
            self.flying = True
        else:
            if not s["autostart"]:
                log.warn("ready: ros2 service call /skyscan/mission/start std_srvs/srv/Trigger (bench console: Start)")
                while not self.started.wait(0.1):
                    self._check()
            self.ground_z = v.pos[2]
        self.home = v.pos.copy()
        self.max_radius = s["max_radius"] or float(
            np.max(np.linalg.norm(self.zone.corners - self.home[:2], axis=1)) + s["radius_margin"])
        self.t_start = time.monotonic()
        log.info(f"=== mission on {self.platform}: take-off {s['takeoff']}, watchdog max_alt {s['max_alt']} m, "
                 f"max_radius {self.max_radius:.1f} m, timeout {s['mission_timeout']:.0f} s ===")
        if self.flying:
            v.set_position(v.pos, v.yaw)

    def _wait_landed(self, timeout=90.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout and rclpy.ok():
            if not self.v.fc_state.get("armed", True) or self.safety["takeoff"] == "pilot":
                return
            time.sleep(0.1)

    def _xy(self, p):
        """A point given in the delivery_zone frame (local or gps) -> map xy."""
        dz = self.cfg["delivery_zone"]
        return np.array(gps_to_local(p, dz["origin_gps"]) if dz.get("frame") == "gps" else p[:2], float)

    # ------------------------------------------------------------------------------
    def run(self):
        log = self.get_logger()
        try:
            self._start_gate()
            self._mission()
        except Exception as e:  # MissionAbort, or a bug: either way get the drone down
            reason = str(e) or type(e).__name__
            if not isinstance(e, MissionAbort):
                log.error(traceback.format_exc())
            if self.flying:
                self.abort(reason)
                self._wait_landed()
            log.error(f"=== mission stopped: {reason} ===")
        self.flying = False

    def _mission(self):
        c, v, log = self.cfg, self.v, self.get_logger()
        log.info("1/6 lift off")
        v.gimbal(-90.0)
        if self.safety["takeoff"] == "pilot":  # already airborne in GUIDED
            v.goto([v.pos[0], v.pos[1], c["takeoff_alt"]], yaw=v.yaw, tol=0.3)
        else:
            if not v.arm():
                raise MissionAbort("arming failed")
            self.flying = True
            v.takeoff(c["takeoff_alt"])
        self._check()

        log.info("2/6 read Target A")
        sc = c["scan"]
        ta = self._xy(sc["target_A"])
        v.goto([ta[0], ta[1], sc["alt"]], yaw=0.0, tol=0.3)
        self.target = self._read_target_a(sc)
        if self.target is None:
            self.target = sc["fallback_key"]
        log.info(f"   target pattern = {self.target}")

        log.info("3/6 search the delivery zone")
        s = c["search"]
        v.goto([ta[0], ta[1], s["alt"]], yaw=v.yaw, tol=0.5)
        hit = self._search(s)
        self._check()
        if hit is None:
            log.error("target not found - returning")
        else:
            log.info(f"4/6 deliver to {self.target} at {np.round(hit, 2)}")
            self._transit(hit, s["alt"])
            self._deliver(hit)
        self._check()

        log.info("5/6 exit corridor")
        self._exit()
        self._check()

        log.info("6/6 land")
        v.goto([0.0, 0.0, c["takeoff_alt"]], yaw=0.0, tol=0.3)
        self._check()
        self.flying = False  # watchdog off: LAND is not a breach (nor a pilot takeover)
        v.land()
        for e in v.events:
            log.info(f"sim event: {e}")
        log.info("mission complete")

    # ------------------------------------------------------------------ perception helpers
    def _scan_marker(self):
        """Feed new sightings inside the zone into the tracks. World xy of the target once a place is
        decided as Target A's pattern; every other decided marker is logged once."""
        now = time.monotonic()
        while self._mk_q:
            d = self._mk_q.popleft()
            if d["world"] and self.zone.contains(d["world"], -1.0):
                self.tracks.add(d["key"], d["world"], now)
        for p in self.tracks.places:
            dec = self.tracks.decided(p)
            if dec is None:
                continue
            key, xy = dec
            if key == self.target:
                self.get_logger().info(f"   spotted {key} near {np.round(xy, 2)} - matches Target A "
                                       f"({p['keys'].count(key)} of {len(p['keys'])} sightings)")
                return np.array(xy)
            tag = (key, tuple(np.round(xy)))
            if tag not in self.rejected:
                self.rejected.add(tag)
                self.get_logger().info(f"   marker {key} near {np.round(xy, 2)} is not {self.target} - moving on")
        return None

    def _update_red(self):
        while self._red_q:
            self.red.add_polygon(self._red_q.popleft())
        blobs = self.red.blobs() if not self.red.empty else []
        if len(blobs) > self._red_blobs:
            for ctr, size in blobs[self._red_blobs:]:
                self.get_logger().warn(f"   red zone seen around {np.round(ctr, 1)} (~{size[0]:.1f} x {size[1]:.1f} m so far)")
            self._red_blobs = len(blobs)

    def _cloth(self, d, width):
        """(centre, unit axis into the corridor) of a blob if it looks like an entrance cloth, else None."""
        if d["edge"] or self.zone.contains(d["center"], 1.0):
            return None
        (cx, cy), (w, h), ang = cv2.minAreaRect(np.array(d["world"], np.float32))
        long_, short = max(w, h), min(w, h)
        if not (0.6 * width <= long_ <= 1.5 * width) or short > 0.6 * long_:
            return None
        a = math.radians(ang if w >= h else ang + 90.0)        # direction of the long side
        axis = np.array([-math.sin(a), math.cos(a)])           # across the cloth = along the corridor
        ctr = np.array([cx, cy])
        if axis @ (ctr - self.v.pos[:2]) < 0:
            axis = -axis                                       # point away from the drone: into the corridor
        return ctr, axis

    def _scan_cloth(self, color, width):
        for d in list(self.cloths[color]):
            r = self._cloth(d, width)
            if r is not None:
                return r
        return None

    # ------------------------------------------------------------------ flight helpers
    def _turn(self, yaw, timeout=8.0):
        v = self.v
        hold = v.pos.copy()
        v.set_position(hold, yaw)
        t0 = time.monotonic()
        while abs(wrap(v.yaw - yaw)) > 0.15 and time.monotonic() - t0 < timeout and not v.aborted:
            time.sleep(0.05)

    def _fly(self, b, check=None, watch_red=True, timeout=120.0, turn=True):
        """Straight line to b (xyz) at cruise speed, facing the way we go so the camera looks ahead;
        slows to marker_slow_speed while a marker in view is not decided yet (needs more sightings).

        Returns ("done", None) | ("found", check()) | ("red", None) after backing off from a red
        zone ahead | ("timeout", None) | ("abort", None).
        """
        v, s, rz = self.v, self.cfg["search"], self.cfg["red_zone"]
        b = np.asarray(b, float)
        a = v.pos.copy()
        seg = b - a
        L, Lh = float(np.linalg.norm(seg)), float(np.linalg.norm(seg[:2]))
        if L < 0.1:
            return "done", None
        d2 = seg[:2] / Lh if Lh > 1e-6 else np.array([math.cos(v.yaw), math.sin(v.yaw)])
        yaw = math.atan2(d2[1], d2[0]) if Lh > 0.5 else v.yaw
        if turn:  # face the way we go before moving; without it the drone turns while flying
            self._turn(yaw)
        t0, t_prev, k, slow_until = time.monotonic(), v.ros_time(), 0.0, 0.0
        while True:
            if v.aborted or not self.context.ok():
                return "abort", None
            if self._deadline and time.monotonic() > self._deadline or time.monotonic() - t0 > timeout:
                return "timeout", None
            if check:
                x = check()
                if x is not None:
                    v.set_position(v.pos, yaw)
                    return "found", x
            if watch_red:
                self._update_red()
                ahead = min(rz["lookahead"], float(np.linalg.norm(b[:2] - v.pos[:2])))
                dblk = self.red.first_block(v.pos[:2], v.pos[:2] + d2 * ahead)
                if dblk is not None:
                    self._back_off(d2, yaw, dblk)
                    return "red", None
            now = v.ros_time()
            if check is not None and self.tracks.undecided_recent(time.monotonic()):
                slow_until = now + s["marker_slow_hold"]
            speed = s["marker_slow_speed"] if now < slow_until else s["speed"]
            # carrot: advance at `speed`, but never more than max_lead ahead of the drone, so a
            # slow-down or a stop takes effect at once instead of after the drone catches up
            along = float((v.pos - a) @ seg) / L
            k = min(L, k + speed * (now - t_prev), max(along, 0.0) + s["max_lead"])
            t_prev = now
            v.set_position(a + seg * (k / L), yaw)
            if k >= L and np.linalg.norm(v.pos - b) < 0.5:
                return "done", None
            time.sleep(0.05)

    def _back_off(self, d2, yaw, dblk):
        """Red zone ahead: stop `backoff` m short of its buffered edge, reversing if already past that."""
        v, rz = self.v, self.cfg["red_zone"]
        p = v.pos[:2] + d2 * (dblk - rz["backoff"])
        for _ in range(60):  # seen late or beside us: keep reversing until out of the buffer
            if not self.red.blocked(p):
                break
            p = p - d2 * 0.25
        self.get_logger().warn(f"   red zone {dblk:.1f} m ahead - "
                               f"{'reversing' if dblk < rz['backoff'] else 'stopping'} at {np.round(p, 1)}")
        v.goto([p[0], p[1], v.pos[2]], yaw=yaw, tol=0.3, settle=0.5, speed_tol=0.3, timeout=20)
        self._update_red()

    def _plan(self, a, b):
        """Red-free polyline from a to b (xy) inside the zone: direct, an L in the lane frame,
        or round the inset geofence corners. None if nothing known is clear."""
        a, b = np.asarray(a[:2], float), np.asarray(b[:2], float)
        self._update_red()
        if self.red.clear(a, b):
            return [b]
        c0, u, n = self.frame
        sa, ta, sb, tb = (a - c0) @ u, (a - c0) @ n, (b - c0) @ u, (b - c0) @ n
        Q = self.zone.inset(1.0)
        cands = [[c0 + u * sa + n * tb], [c0 + u * sb + n * ta]] + [[q] for q in Q] + \
                [[Q[i], Q[(i + k) % 4]] for i in range(4) for k in (1, 3)]
        best = None
        for vias in cands:
            pts = [a] + vias + [b]
            if not all(self.zone.contains(p, 0.0) for p in vias):
                continue
            if not all(self.red.clear(p, q) for p, q in zip(pts, pts[1:])):
                continue
            length = sum(np.linalg.norm(q - p) for p, q in zip(pts, pts[1:]))
            if best is None or length < best[0]:
                best = (length, vias + [b])
        return best and best[1]

    def _transit(self, b, alt, check=None, tries=5):
        """Fly to b (xy) at alt around every red zone known so far, replanning when a new one shows up."""
        for _ in range(tries):
            path = self._plan(self.v.pos, b)
            if path is None:
                self.get_logger().warn(f"   no red-free path to {np.round(b, 1)}")
                return "blocked", None
            for wp in path:
                r = self._fly([wp[0], wp[1], alt], check)
                if r[0] == "red":
                    break
                if r[0] != "done":
                    return r
            else:
                return "done", None
        return "blocked", None

    # ------------------------------------------------------------------ search
    def _readable_halfwidth(self, s):
        """Half-width (m) of the ground strip, across the lane, in which a marker can be read: the middle
        `readable_fraction` of the image width, at the image centre, from search alt and camera pitch."""
        if self.cam is None:
            return None
        fx, w = self.cam
        slant = s["alt"] / math.sin(math.radians(abs(s["camera_pitch"])))
        return slant * (w * s["readable_fraction"] / 2) / fx

    def _circle_red(self):
        """First time a lane meets a red zone: fly round it at buffer + ring_offset, facing the way we
        go, so the camera maps all of it and covers the strip beside it that the cut lanes miss. Where
        the ring would leave the geofence the drone turns back and goes round the other way."""
        v, s, rz, log = self.v, self.cfg["search"], self.cfg["red_zone"], self.get_logger()
        self._update_red()
        ref = self.red.nearest_red(v.pos)
        if ref is None or any(self.red.same_blob(ref, q) for q in self.circled):
            return "done", None
        self.circled.append(ref)
        log.info(f"   circling the red zone near {np.round(ref, 1)} to map it and cover the strip beside it")
        direction, reversed_once, turned, prev, steps = 1, False, 0.0, None, 0
        while steps < 200:
            steps += 1
            self._update_red()
            ring, ctr = self.red.ring(v.pos, rz["ring_offset"])
            if ring is None:
                break
            N = len(ring)
            i = int(np.argmin(np.linalg.norm(ring - v.pos[:2], axis=1)))
            # farthest point up to ring_step ahead along the ring that we can fly to in a straight line
            # without cutting into the buffer (the ring itself is ring_offset outside it)
            j, acc, tgt = i, 0.0, None
            while acc < rz["ring_step"]:
                nj = (j + direction) % N
                acc += float(np.linalg.norm(ring[nj] - ring[j]))
                j = nj
                if j == i:
                    break
                if self.red.clear(v.pos[:2], ring[j], extra=rz["ring_offset"] / 2):
                    tgt = ring[j]
                elif tgt is not None:
                    break
            if tgt is None:
                tgt = ring[(i + direction * 5) % N]
            if not self.zone.contains(tgt, rz["ring_fence_margin"]):
                if reversed_once:
                    break
                log.info("   ring meets the geofence - going round the other way")
                direction, reversed_once = -direction, True
                continue
            r = self._fly(np.r_[tgt, s["alt"]], self._scan_marker, turn=False)
            if r[0] in ("found", "timeout", "abort"):
                return r
            ang = math.atan2(v.pos[1] - ctr[1], v.pos[0] - ctr[0])
            if prev is not None:
                turned += wrap(ang - prev)
            prev = ang
            if abs(turned) >= 2 * math.pi - 0.2:
                break
        log.info(f"   red zone circled ({math.degrees(abs(turned)):.0f} deg)")
        return "done", None

    def _search(self, s):
        v, log = self.v, self.get_logger()
        k = self.zone.closest_corner(v.pos)
        spacing, margin, hw = s["lane_spacing"], s["margin"], self._readable_halfwidth(s)
        if hw is not None:  # lanes no wider apart than the readable strip allows, edge lanes reach the fence
            spacing = min(spacing, 2 * hw * (1 - s["lane_overlap"]))
            margin = min(margin, hw)
        else:
            log.warn("   no camera_info yet - using lane_spacing / margin from the config")
        self.frame, lanes = self.zone.lanes(k, margin, spacing)
        c0, u, n = self.frame
        P = lambda sv, t: c0 + u * sv + n * t  # noqa: E731
        log.info(f"   lawn-mower from corner {np.round(c0, 1)}: {len(lanes)} lanes along {np.round(u, 2)}, "
                 f"{lanes[1][0] - lanes[0][0] if len(lanes) > 1 else 0:.1f} m apart, {margin:.1f} m from the fence"
                 + (f" (readable strip {2 * hw:.1f} m)" if hw else ""))
        v.gimbal(s["camera_pitch"])
        self._deadline = time.monotonic() + s["timeout"]
        r = ("done", None)
        behind = []  # (t, s0, s1) lane pieces on the far side of a red zone, swept once it is beside / behind us

        def sweep(t, lo, hi):
            """Fly one lane piece from its nearer end; a red zone ahead cuts it and queues the rest."""
            a_s, b_s = (lo, hi) if np.linalg.norm(v.pos[:2] - P(lo, t)) <= np.linalg.norm(v.pos[:2] - P(hi, t)) else (hi, lo)
            r = self._transit(P(a_s, t), s["alt"], self._scan_marker)
            if r[0] != "done":
                return r
            r = self._fly(np.r_[P(b_s, t), s["alt"]], self._scan_marker)
            d2 = np.sign(b_s - a_s) * u
            if r[0] == "red" or (r[0] == "done" and not self.red.clear(v.pos[:2], v.pos[:2] + d2 * 3.0)):
                # the lane runs into a red zone (now, or at its planned end): circle it once
                rc = self._circle_red()
                if rc[0] != "done":
                    return rc
            if r[0] == "red":
                here = (v.pos[:2] - c0) @ u
                rest = self.red.free_intervals(self.frame, t, min(here, b_s), max(here, b_s))
                rest = [p for p in rest if not (p[0] - 1.0 <= here <= p[1] + 1.0)]  # the piece we are in is done
                behind.extend((t, *p) for p in rest)
                if rest:
                    log.info(f"   lane t={t:.1f}: {len(rest)} piece(s) behind the red zone, swept later")
            return r

        def sweep_behind():
            tries = collections.Counter()
            while behind:
                behind.sort(key=lambda p: min(np.linalg.norm(v.pos[:2] - P(p[1], p[0])),
                                              np.linalg.norm(v.pos[:2] - P(p[2], p[0]))))
                t, lo, hi = behind.pop(0)
                for p in self.red.free_intervals(self.frame, t, lo, hi):
                    log.info(f"   behind the red zone: lane t={t:.1f} s={p[0]:.1f}..{p[1]:.1f}")
                    r = sweep(t, *p)
                    if r[0] in ("found", "timeout", "abort"):
                        return r
                    if r[0] == "blocked":
                        tries[(t, p)] += 1
                        if tries[(t, p)] < 2:
                            behind.append((t, *p))
            return "done", None

        try:
            for t, lo, hi in lanes:
                self._update_red()
                pieces = self.red.free_intervals(self.frame, t, lo, hi)
                if not pieces:
                    continue
                pieces.sort(key=lambda p: min(np.linalg.norm(v.pos[:2] - P(p[0], t)), np.linalg.norm(v.pos[:2] - P(p[1], t))))
                behind.extend((t, *p) for p in pieces[1:])
                r = sweep(t, *pieces[0])
                if r[0] == "found":
                    return r[1]
                if r[0] in ("timeout", "abort"):
                    break
                if r[0] == "blocked":  # no way round yet: retry once more of the red zone is known
                    behind.append((t, *pieces[0]))
                # a whole lane flown past the red zone: it is beside us now, go round behind it
                if behind and r[0] == "done" and len(pieces) == 1:
                    r = sweep_behind()
                    if r[0] == "found":
                        return r[1]
                    if r[0] in ("timeout", "abort"):
                        break
            else:
                r = sweep_behind()
                if r[0] == "found":
                    return r[1]
            if r[0] == "timeout":
                log.error("   search timed out")
            return None
        finally:
            self._deadline = None

    # ------------------------------------------------------------------ delivery
    def _deliver(self, xy):
        v, dl = self.v, self.cfg["delivery"]
        if self.red.blocked(xy):
            self.get_logger().error(f"   target {np.round(xy, 2)} is inside a red / no-fly zone (+buffer) - not delivering")
            return
        pitch = self.cfg["search"]["camera_pitch"] if dl.get("refine_pitch") is None else dl["refine_pitch"]
        v.gimbal(pitch)
        back_max = self.cfg["search"]["alt"] / math.tan(math.radians(abs(pitch))) if abs(pitch) < 89.0 else 0.0
        # look at the code from behind it along our heading, or from another side if that is in a red buffer
        h = np.array([math.cos(v.yaw), math.sin(v.yaw)])
        for fwd in (h, -h, np.array([-h[1], h[0]]), np.array([h[1], -h[0]])):
            if not self.red.blocked(xy - fwd * back_max) and not self.red.blocked(xy - fwd * back_max / 2):
                break
        yaw = math.atan2(fwd[1], fwd[0])
        # Locate the code: hover so it sits in the image centre, average fresh detections, repeat; climb
        # if it is not in view. With a tilted camera that is alt / tan(tilt) behind the code (facing it);
        # with a straight-down camera (refine_pitch -90) right above it.
        seen = 0
        for alt in (dl["drop_alt"], dl["drop_alt"], self.cfg["search"]["alt"], dl["drop_alt"]):
            back = alt / math.tan(math.radians(abs(pitch))) if abs(pitch) < 89.0 else 0.0
            look = xy - fwd * back
            v.goto([look[0], look[1], alt], yaw=yaw, tol=0.2, settle=1.0, speed_tol=0.2, timeout=30)
            self.markers.clear()
            v.sleep(dl["refine_time"])
            near = [d for d in list(self.markers) if d["world"] and np.linalg.norm(np.array(d["world"]) - xy) < 3.0]
            key, share, ok = vote([d["key"] for d in near], self.cfg["markers"]["min_agreement"])
            pts = [d["world"] for d in near if d["key"] == self.target]
            if near and key != self.target:
                self.get_logger().error(f"   refine @ {alt} m: the marker here reads {key} ({share:.0%}), "
                                        f"not {self.target} - not delivering")
                return
            if pts and ok:
                xy = np.median(pts, axis=0)
                seen += 1
            self.get_logger().info(f"   refine @ {alt} m: {len(pts)} of {len(near)} reads are {self.target} "
                                   f"-> {np.round(xy, 2)}")
            if seen >= 2 and alt == dl["drop_alt"]:
                break
        if self.red.blocked(xy):
            self.get_logger().error(f"   refined target {np.round(xy, 2)} is in a red / no-fly zone - not delivering")
            return
        v.goto([xy[0], xy[1], dl["drop_alt"]], yaw=yaw, tol=0.15, settle=1.0, speed_tol=0.15, timeout=30)
        self.get_logger().info(f"   lowering payload over {np.round(xy, 2)}")
        v.winch_length(dl["line_length"])
        t0 = v.ros_time()  # sim time in the sim, so a slower-than-real-time sim does not time out early
        while not v.winch.get("payload_on_ground"):  # TODO(hardware): line tension / slack sensing
            self._check()
            if v.ros_time() - t0 > dl["timeout"]:
                self.get_logger().error("   payload never touched down - reeling in")
                v.winch_length(0.0)
                return
            time.sleep(0.05)
        v.sleep(0.5)
        v.release_payload()
        v.winch_length(0.0)
        v.sleep(1.0)

    # ------------------------------------------------------------------ corridors
    def _find_cloth(self, color, e, lookout, face, tan, alt):
        """Look for the `color` entrance cloth from lookout (then the `sweep` offsets along tan), facing
        `face`; hover in front of it and average its pose. Returns (mouth xy, unit axis into the corridor)."""
        scan = lambda: self._scan_cloth(color, e["width"])  # noqa: E731
        found = None
        for off in [0.0] + list(e["sweep"]):
            r = self._transit(lookout + tan * off, alt, scan)
            if r[0] == "found":
                found = r[1]
                break
            if r[0] == "abort":
                return None
            self._turn(face)
            t0 = time.monotonic()
            while found is None and time.monotonic() - t0 < 1.5:
                found = scan()
                time.sleep(0.05)
            if found is not None:
                break
        if found is None:
            return None
        ctr, axis = found
        self._transit(ctr - axis * (e["standoff"] + e["cloth_depth"] / 2), alt)
        self._turn(math.atan2(axis[1], axis[0]))
        ctrs, axes, t0 = [], [], time.monotonic()
        while time.monotonic() - t0 < e["refine_time"]:
            r = scan()
            if r is not None:
                ctrs.append(r[0])
                axes.append(r[1])
            time.sleep(0.05)
        if ctrs:
            ctr = np.median(ctrs, axis=0)
            axis = np.mean(axes, axis=0)
            axis /= np.linalg.norm(axis)
        self.get_logger().info(f"   {color} cloth at {np.round(ctr, 2)} ({len(ctrs)} sightings)")
        return ctr - axis * e["cloth_depth"] / 2, axis

    def _fly_corridor(self, e, found, alt):
        """Fly the corridor in from the mouth found by its cloth (or the configured mouth if the cloth was
        not found), mapping it with the range sensors on the way. Returns the exit point (xy)."""
        c, n, v, log = self.cfg, self.cfg["corridor_nav"], self.v, self.get_logger()
        if found is None:
            h = math.radians(e["approach_heading"])
            found = self._xy(e["expected"]), np.array([math.cos(h), math.sin(h)])
            log.error(f"   cloth not found - using the configured mouth of {e['name']}")
        mouth, axis = found
        heading = math.atan2(axis[1], axis[0])
        log.info(f"   {e['name']} mouth at {np.round(mouth, 2)}, heading {math.degrees(heading):.1f} deg")
        low = e.get("banner", {}).get("enabled", False)  # the banner look leaves us low in front of the mouth
        if low:
            mouth = self._line_up_on_banner(e, mouth, axis, alt)
        cmap = CorridorMap(mouth, axis, e["width"], e["length"], n["cell"])
        radius, z = n["drone_radius"] + n["clearance"], c["corridor_alt"]
        a_end = e["length"] + c["corridor_margin"]
        start = cmap.to_world(-c["corridor_margin"], 0.0)
        if not low:
            self._transit(start, alt)
        v.goto([*start, z], yaw=heading, tol=0.3, settle=0.5, speed_tol=0.3)
        cmap.mark_body(v.pos[:2], radius)  # came down here in the open: nothing within the clearance
        self.cmap = cmap
        t0, swept, fails, sweeps = time.monotonic(), False, 0, 0
        try:
            while not v.aborted:
                a, l = cmap.to_local(v.pos)
                if a >= a_end - 0.3:
                    break
                with self._cmap_lock:
                    cmap.mark_body(v.pos[:2], n["drone_radius"])
                    p = cmap.plan(a, l, radius, n["step"], a_end)
                if (p is None or p[1] < min(a + n["step"], a_end) - 0.05) and not swept:
                    self._sweep(heading, n)  # way ahead not fully known: look around first
                    swept, sweeps = True, sweeps + 1
                    continue
                if p is None:
                    fails += 1
                    swept = False
                    if fails >= n["max_tries"] or time.monotonic() - t0 > n["timeout"]:
                        return self._climb_over(cmap, a_end, heading)
                    continue
                lane, a_to = p
                log.info(f"   lane {lane:+.1f} m to {a_to:.1f} m along (at {a:.1f}, {l:+.1f})")
                if self._corridor_move(cmap, a, lane, radius, heading):
                    self._corridor_move(cmap, a_to, lane, radius, heading)
                swept = False
                if time.monotonic() - t0 > n["timeout"]:
                    return self._climb_over(cmap, a_end, heading)
        finally:
            self.cmap = None
        occ = cmap.occupied_points()
        inner = occ[np.abs(occ[:, 1]) < e["width"] / 2 - 0.3] if len(occ) else occ
        log.info(f"   corridor flown in {time.monotonic() - t0:.0f} s, {sweeps} sweeps, "
                 f"{len(inner)} obstacle cells mapped inside the walls")
        return cmap.to_world(a_end, 0.0)

    def _line_up_on_banner(self, e, mouth, axis, alt):
        """While entering: come down `look_dist` m in front of the mouth, look level at the blue banner
        hung across it, and take the mouth from the banner: its left and right edges, seen as directions
        from the camera, and its known width give the distance to it and where its middle is across
        the axis. Keeps the cloth's estimate if the banner is not seen (e.g. a fixed down camera)."""
        b, v, log = e["banner"], self.v, self.get_logger()
        heading = math.atan2(axis[1], axis[0])
        look = mouth - axis * b["look_dist"]
        self._transit(look, alt)
        v.goto([look[0], look[1], self.cfg["corridor_alt"]], yaw=heading, tol=0.3, settle=0.5, speed_tol=0.3)
        v.gimbal(b["camera_pitch"])
        self._turn(heading)
        self.banners.clear()
        v.sleep(b["look_time"])
        est = []
        for d in list(self.banners):
            aL, aR = (math.radians(a) - heading for a in d["az_deg"][::-1])  # left edge = larger azimuth
            tl, tr = math.tan(wrap(aL)), math.tan(wrap(aR))
            if tl - tr < 1e-3:
                continue
            D = b["width"] / (tl - tr)                 # distance from the camera to the banner, along the axis
            lat = D * (tl + tr) / 2                    # its middle, left of the axis through the camera
            cam = np.array(d["cam"][:2])
            est.append(cam + axis * D + np.array([-axis[1], axis[0]]) * lat)
        v.gimbal(self.cfg["search"]["camera_pitch"])
        if len(est) < b["min_sightings"]:
            log.warn(f"   blue banner not seen ({len(est)} sightings) - entering by the cloth estimate")
            return mouth
        new = np.median(est, axis=0)
        log.info(f"   blue banner over the mouth at {np.round(new, 2)} ({len(est)} sightings; "
                 f"cloth said {np.round(mouth, 2)}, {np.linalg.norm(new - mouth):.2f} m apart)")
        return new

    def _sweep(self, heading, n):
        """Hover and swing the yaw +-sweep about the axis: the front sensor fans out ahead and the side
        sensors behind, so the map around the drone gets filled in."""
        v = self.v
        hold = [v.pos[0], v.pos[1], self.cfg["corridor_alt"]]
        w, rate = math.radians(n["sweep"]), math.radians(n["sweep_rate"])
        for y0, y1 in ((0.0, -w), (-w, w), (w, 0.0)):
            dur, t0 = abs(y1 - y0) / rate, v.ros_time()
            while (t := v.ros_time() - t0) < dur and not v.aborted:
                v.set_position(hold, heading + y0 + (y1 - y0) * t / dur)
                time.sleep(0.05)
        self._turn(heading)

    def _corridor_move(self, cmap, a1, l1, radius, heading):
        """Carrot at corridor_speed straight to (a1, l1) in the corridor frame. Stops and returns False as
        soon as the map closes the rest of the way (something new seen ahead)."""
        v, speed, z = self.v, self.cfg["corridor_speed"], self.cfg["corridor_alt"]
        a0, l0 = cmap.to_local(v.pos)
        n = math.hypot(a1 - a0, l1 - l0)
        if n < 0.05:
            return True
        t0 = v.ros_time()
        while not v.aborted and v.ros_time() - t0 < n / speed + 10.0:
            f = min(1.0, speed * (v.ros_time() - t0) / n)
            ca, cl = a0 + (a1 - a0) * f, l0 + (l1 - l0) * f
            with self._cmap_lock:
                cmap.mark_body(v.pos[:2], self.cfg["corridor_nav"]["drone_radius"])
                ok = cmap.segment_ok(ca, cl, a1, l1, radius)
            if not ok:
                v.set_position([v.pos[0], v.pos[1], z], heading)
                self.get_logger().info(f"   way closed at {cmap.to_local(v.pos)[0]:.1f} m along - replanning")
                return False
            v.set_position([*cmap.to_world(ca, cl), z], heading)
            if f >= 1.0 and np.linalg.norm(v.pos[:2] - cmap.to_world(a1, l1)) < 0.15:
                return True
            time.sleep(0.05)
        return False

    def _climb_over(self, cmap, a_end, heading):
        """Last resort when the map shows no way through: climb above the walls and fly to the far end."""
        v, n = self.v, self.cfg["corridor_nav"]
        self.get_logger().error("   no way through the corridor found - climbing over it")
        v.goto([v.pos[0], v.pos[1], n["climb_alt"]], yaw=heading, tol=0.3)
        out = cmap.to_world(a_end, 0.0)
        v.goto([out[0], out[1], n["climb_alt"]], yaw=heading, tol=0.4)
        return out

    def _exit(self):
        """Turn round, find the blue cloth at the exit corridor's mouth, fly the corridor from there."""
        e, s, v, log = self.cfg["exit_corridor"], self.cfg["search"], self.v, self.get_logger()
        v.gimbal(s["camera_pitch"])
        exp = self._xy(e["expected"])
        # inward normal of the geofence edge nearest the expected mouth: the lookout is in front of it
        Q = self.zone.corners
        edges = [(Q[i], Q[(i + 1) % 4]) for i in range(4)]
        dist = [np.linalg.norm(exp - (a + np.clip((exp - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1) * (b - a)))
                for a, b in edges]
        a, b = edges[int(np.argmin(dist))]
        tan = (b - a) / np.linalg.norm(b - a)
        n_in = np.array([-tan[1], tan[0]])  # corners are counter-clockwise: left normal points inwards
        lookout = exp + n_in * e["standoff"]

        v.goto([v.pos[0], v.pos[1], s["alt"]], yaw=v.yaw, tol=0.3, timeout=30)
        log.info(f"   turning round to face the exit (expected near {np.round(exp, 1)})")
        to_exit = lookout - v.pos[:2]
        self._turn(math.atan2(to_exit[1], to_exit[0]))
        found = self._find_cloth("blue", e, lookout, math.atan2(-n_in[1], -n_in[0]), tan, s["alt"])
        self._fly_corridor(e, found, s["alt"])


def main():
    rclpy.init()
    node = DemoMission()
    ex = MultiThreadedExecutor(num_threads=3)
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
