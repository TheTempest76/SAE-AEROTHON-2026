"""Baseline end-to-end Mission 2 run - a starting point, not the final mission logic.

    lift off -> read Target A -> forward corridor -> lawn-mower search of the field
    -> centre over the matching QR at 5 m -> lower payload, release on touchdown
    -> return corridor (slalom through the obstacles) -> land on the pad

Known shortcuts (marked TODO) that the real mission must replace:
  * corridor and obstacle geometry come from /skyscan/sim/arena (ground truth)
    instead of on-board perception;
  * "payload on ground" comes from the sim; on hardware use winch line tension/slack.
"""
import json
import math
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .no_fly import NoFly
from .vehicle_interface import Vehicle


def corridor_frame(c):
    h = math.radians(c.get("heading", 0.0))
    u = np.array([math.cos(h), math.sin(h)])
    return np.array(c["start"][:2], float), u, np.array([-u[1], u[0]])


def corridor_path(c, alt, reverse, margin, clearance):
    """Waypoints through a corridor, threading the free gap beside each obstacle."""
    p0, u, v = corridor_frame(c)
    w, L = c["width"], c["length"]
    pts = []  # (along, lateral)
    for ob in c.get("obstacles", []) or []:
        d, half_t = ob["depth"], ob.get("thickness", 0.4) / 2
        if ob["side"] == "left":   # obstacle covers [w/2-d, w/2]; gap is [-w/2, w/2-d]
            lat = (-w / 2 + (w / 2 - d)) / 2
        else:                      # obstacle covers [-w/2, -w/2+d]; gap is [-w/2+d, w/2]
            lat = ((-w / 2 + d) + w / 2) / 2
        for a in (ob["along"] - half_t - clearance, ob["along"], ob["along"] + half_t + clearance):
            pts.append((a, lat))
    pts.sort(reverse=reverse)
    ends = [(-margin, 0.0), (L + margin, 0.0)]
    if reverse:
        ends = ends[::-1]
    pts = [ends[0]] + pts + [ends[1]]
    return [np.r_[p0 + u * a + v * lat, alt] for a, lat in pts]


def lawnmower(center, size, margin, spacing, alt, start_xy):
    xs = (center[0] - size[0] / 2 + margin, center[0] + size[0] / 2 - margin)
    ys = np.arange(center[1] - size[1] / 2 + margin, center[1] + size[1] / 2 - margin + 1e-6, spacing)
    if abs(ys[-1] - start_xy[1]) < abs(ys[0] - start_xy[1]):
        ys = ys[::-1]
    path = []
    for i, y in enumerate(ys):
        a, b = (xs if i % 2 == 0 else xs[::-1])
        path += [[a, y, alt], [b, y, alt]]
    return path


def search_path(center, size, margin, spacing, alt, start_xy, nofly):
    """Lawn-mower waypoints with every lane cut where it meets a no-fly zone; the gaps are joined by
    detours along the zone's (grown) edges, so the edge of the zone is still swept."""
    pieces = []
    lm = lawnmower(center, size, margin, spacing, alt, start_xy)
    for a, b in zip(lm[0::2], lm[1::2]):
        pieces += nofly.clip(a, b)
    pts = [nofly.escape(start_xy)]
    for p, q in pieces:
        pts += nofly.route(pts[-1], p) + [q]
    return [np.r_[p, alt] for p in pts[1:]]


class DemoMission(Node):
    def __init__(self):
        super().__init__("skyscan_demo_mission")
        self.declare_parameter("mission_config", "")
        p = self.get_parameter("mission_config").value
        if not p:
            from ament_index_python.packages import get_package_share_directory

            p = Path(get_package_share_directory("skyscan_mission")) / "config" / "mission.yaml"
        self.cfg = yaml.safe_load(open(p))
        self.v = Vehicle(self, backend=self.cfg["backend"])
        s = self.cfg["search"]
        fx, fy = s["field_center"]
        bounds = (fx - s["field_size"][0] / 2, fx + s["field_size"][0] / 2,
                  fy - s["field_size"][1] / 2, fy + s["field_size"][1] / 2)
        self.nofly = NoFly(self.cfg.get("no_fly", []), self.cfg.get("no_fly_margin", 2.0), bounds)
        self.qr = []      # recent detections
        self.arena = None
        self.create_subscription(String, "/skyscan/perception/qr", self._on_qr, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/skyscan/sim/arena", self._on_arena, latched)

    def _on_qr(self, m):
        now = time.monotonic()
        self.qr = [d for d in self.qr if now - d["rx"] < 2.0]
        for d in json.loads(m.data):
            d["rx"] = now
            self.qr.append(d)

    def _on_arena(self, m):
        self.arena = json.loads(m.data)["arena"]

    def corridor(self, name):
        for o in self.arena["objects"]:
            if o.get("name") == name:
                return o
        raise KeyError(name)

    def _goto(self, xyz, **kw):
        """v.goto, detouring around the no-fly zones (detour corners are reached with tol 0.5)."""
        xyz = np.asarray(xyz, float)
        for p in self.nofly.route(self.v.pos[:2], xyz[:2])[:-1]:
            if not self.v.goto(np.r_[p, xyz[2]], yaw=kw.get("yaw", "auto"), tol=0.5,
                               timeout=kw.get("timeout", 60.0)):
                return False
        return self.v.goto(xyz, **kw)

    def wait_qr(self, pred, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            for d in list(self.qr):
                if pred(d):
                    return d
            time.sleep(0.05)
        return None

    # ------------------------------------------------------------------------------
    def run(self):
        c, v, log = self.cfg, self.v, self.get_logger()
        v.wait_ready()
        while self.arena is None:  # TODO(real mission): replace with perception
            time.sleep(0.1)
        log.info("1/7 lift off")
        v.gimbal(-90.0)
        v.arm()
        v.takeoff(c["takeoff_alt"])

        log.info("2/7 read Target A")
        ta = c["scan"]["target_A"]
        self._goto([ta[0], ta[1], c["scan"]["alt"]], yaw=0.0, tol=0.3)
        d = self.wait_qr(lambda d: "TARGET:" in d["data"], c["scan"]["timeout"])
        target = d["data"].split("TARGET:")[1].strip() if d else c["scan"]["fallback_target"]
        self.target = target
        log.info(f"   target = {target} ({'read' if d else 'FALLBACK'})")

        log.info("3/7 forward corridor")
        fwd = corridor_path(self.corridor(c["corridor_forward"]), c["corridor_alt"], False,
                            c["corridor_margin"], c["obstacle_clearance"])
        self._goto(fwd[0], yaw=0.0, tol=0.3)
        v.follow_path(fwd[1:], tol=0.4, yaw=0.0, speed=c["corridor_speed"])

        log.info("4/7 search the field")
        s = c["search"]
        self._goto([fwd[-1][0], fwd[-1][1], s["alt"]], yaw=0.0, tol=0.5)
        hit = self._search(target, s)
        if hit is None:
            log.error("target not found - returning")
        else:
            log.info(f"5/7 deliver to {target} at {np.round(hit, 2)}")
            self._deliver(hit)

        log.info("6/7 return corridor")
        ret = corridor_path(self.corridor(c["corridor_return"]), c["corridor_alt"], True,
                            c["corridor_margin"], c["obstacle_clearance"])
        self._goto([ret[0][0], ret[0][1], s["alt"]], yaw=math.pi, tol=0.5)
        v.goto(ret[0], yaw=math.pi, tol=0.3)
        v.follow_path(ret[1:], tol=0.4, yaw=math.pi, speed=c["corridor_speed"])

        log.info("7/7 land")
        self._goto([0.0, 0.0, c["takeoff_alt"]], yaw=0.0, tol=0.3)
        v.land()
        for e in v.events:
            log.info(f"sim event: {e}")
        log.info("mission complete")

    def _is_target(self, target):
        return lambda d: "TARGET:" not in d["data"] and d["data"].split()[-1] == target and d["world"]

    def _search(self, target, s):
        v = self.v
        path = search_path(s["field_center"], s["field_size"], s["margin"], s["lane_spacing"], s["alt"],
                           v.pos[:2], self.nofly)
        t0 = time.monotonic()
        is_t = self._is_target(target)
        for wp in path:
            v.set_position(wp, yaw=0.0)
            while np.linalg.norm(v.pos - wp) > 0.6:
                d = next((d for d in list(self.qr) if is_t(d)), None)
                if d:
                    self.get_logger().info(f"   spotted {d['data']} near {np.round(d['world'], 2)}")
                    return np.array(d["world"])
                if time.monotonic() - t0 > s["timeout"]:
                    return None
                time.sleep(0.05)
        return None

    def _deliver(self, xy):
        v, dl = self.v, self.cfg["delivery"]
        is_t = self._is_target(self.target)
        if self.nofly.blocked(xy):
            self.get_logger().error(f"   target {np.round(xy, 2)} is inside a no-fly zone (+margin) - not delivering")
            return
        # centre over the code: hover, average fresh detections, repeat; climb if it is not in view
        seen = 0
        for alt in (dl["drop_alt"], dl["drop_alt"], self.cfg["search"]["alt"], dl["drop_alt"]):
            self._goto([xy[0], xy[1], alt], yaw=0.0, tol=0.2, settle=1.0, speed_tol=0.2, timeout=30)
            self.qr.clear()
            v.sleep(dl["refine_time"])
            pts = [d["world"] for d in list(self.qr) if is_t(d) and np.linalg.norm(np.array(d["world"]) - xy) < 5.0]
            if pts:
                xy = np.median(pts, axis=0)
                seen += 1
                if seen >= 2 and alt == dl["drop_alt"]:
                    break
            self.get_logger().info(f"   refine @ {alt} m: {len(pts)} sightings -> {np.round(xy, 2)}")
        if self.nofly.blocked(xy):
            self.get_logger().error(f"   refined target {np.round(xy, 2)} is in a no-fly zone - not delivering")
            return
        self._goto([xy[0], xy[1], dl["drop_alt"]], yaw=0.0, tol=0.15, settle=1.0, speed_tol=0.15, timeout=30)
        self.get_logger().info(f"   lowering payload over {np.round(xy, 2)}")
        v.winch_length(dl["line_length"])
        t0 = time.monotonic()
        while not v.winch.get("payload_on_ground"):  # TODO(hardware): line tension / slack sensing
            if time.monotonic() - t0 > dl["timeout"]:
                self.get_logger().error("   payload never touched down - reeling in")
                v.winch_length(0.0)
                return
            time.sleep(0.05)
        v.sleep(0.5)
        v.release_payload()
        v.winch_length(0.0)
        v.sleep(1.0)


def main():
    rclpy.init()
    node = DemoMission()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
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
