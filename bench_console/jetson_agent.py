#!/usr/bin/env python3
"""Bench console agent: runs on the Jetson, serves the UI and bridges it to ROS 2.

    # Jetson, in a sourced workspace with the bring-up launch running
    source /opt/ros/humble/setup.bash && source ~/skyscan_ws/install/setup.bash
    python3 bench_console/jetson_agent.py                  # --port 8765 --bind 0.0.0.0
    # laptop: open http://<jetson-ip>:8765 in a browser

Standard library + rclpy only (no pip installs), so it runs on a stock Jetson image. Snapshots also
need OpenCV (python3-opencv, part of the Jetson setup) to write JPEGs.

HTTP API (everything the UI does goes through here, so it can be scripted with curl too):
    GET  /                        the UI (index.html next to this file)
    GET  /events                  Server-Sent Events: telemetry (5 Hz), rosout, console, proc, result,
                                  marker (pattern a phase read, /skyscan/phase/marker)
    GET  /api/info                phases, their merged drone/sim parameters, safety blocks
    GET  /api/results             phase result records in log_dir, newest first
    GET  /api/results/<file>      one record
    GET  /api/snapshots           pictures in log_dir/snapshots, oldest first: name, size, t, meta
    GET  /api/snapshots/<file>    one picture (.jpg) or its metadata (.json); ?offset=&length= gives
                                  that byte range only, so a slow or dropping link fetches it in pieces
    POST /api/cmd                 {"cmd": ..., ...} -> {"ok": bool, "message": str}

Commands:
    phase_launch {phase, target, takeoff, backend, record, with_detector, autostart, params}
                 ros2 launch skyscan_phases phase.launch.py ... ; `params` are written to a
                 copy of phases.yaml as overrides.<target>.<phase> (recorded in the result JSON)
    phase_stop   SIGINT the running launch (SIGTERM after 10 s)
    phase_start  /skyscan/phase/start   (std_srvs/Trigger)
    phase_abort  /skyscan/phase/abort   (std_srvs/Trigger -> LAND)
    mission_start / mission_abort       /skyscan/mission/start, /skyscan/mission/abort (demo_mission)
    abort        both aborts: whichever of a phase and the mission is running lands
    snapshot     the next /skyscan/camera/image_raw frame -> log_dir/snapshots/snap_<time>.jpg (+ .json
                 with pose and FC state); the browser then fetches it at the rate the link allows
    gimbal       {pitch, yaw}           /skyscan/gimbal/cmd
    winch_length {length}               /skyscan/winch/cmd_length
    winch_release                       /skyscan/winch/release
    bag_start / bag_stop                ros2 bag record of the same topics phase.launch.py records

There is deliberately no arm / take-off command: those only happen through a phase.
No authentication: run it on the bench network only (or --bind the Jetson's link address).
"""
import argparse
import collections
import datetime
import json
import math
import os
import queue
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, Vector3
from rcl_interfaces.msg import Log
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, Range
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

HERE = Path(__file__).resolve().parent
# keep in sync with BAG_TOPICS in src/skyscan_phases/launch/phase.launch.py
BAG_TOPICS = r"/mavros/.*|/skyscan/(fc|perception|range|winch|phase|sim|payload)/.*|/skyscan/camera/(pose|camera_info)|/tf|/rosout"
LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}


def phases_yaml():
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("skyscan_phases")) / "config" / "phases.yaml"
        if p.exists():
            return p
    except Exception:
        pass
    return HERE.parent / "src" / "skyscan_phases" / "config" / "phases.yaml"


def phase_flags():
    """phase -> flies (from skyscan_phases.phases if importable, else assume it flies unless p0)."""
    try:
        from skyscan_phases.phases import PHASES
        return {k: bool(v[1]) for k, v in PHASES.items()}
    except Exception:
        return None


class Hub:
    """Fan-out of events to every connected SSE client, with a replay buffer for late joiners."""

    def __init__(self, history=800):
        self.lock = threading.Lock()
        self.clients = []
        self.history = collections.deque(maxlen=history)

    def subscribe(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            self.clients.append(q)
            backlog = list(self.history)
        return q, backlog

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def emit(self, kind, data, keep=True):
        ev = (kind, json.dumps(data, default=float))
        with self.lock:
            if keep:
                self.history.append(ev)
            for q in self.clients:
                try:
                    q.put_nowait(ev)
                except queue.Full:  # a stalled client: drop, it will catch up from telemetry
                    pass


class Proc:
    """One managed child process (the phase launch or a bag), its output streamed to the hub."""

    def __init__(self, hub, name):
        self.hub, self.name = hub, name
        self.p, self.cmd, self.t0, self.meta = None, None, None, {}

    @property
    def running(self):
        return self.p is not None and self.p.poll() is None

    def start(self, cmd, meta=None):
        if self.running:
            raise RuntimeError(f"{self.name} already running (pid {self.p.pid})")
        env = dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_COLORIZED_OUTPUT="0")
        self.p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                  bufsize=1, env=env, start_new_session=True)
        self.cmd, self.t0, self.meta = cmd, time.time(), meta or {}
        self.hub.emit("console", {"src": self.name, "line": "$ " + " ".join(cmd), "t": time.time()})
        self.hub.emit("proc", self.status())
        threading.Thread(target=self._pump, args=(self.p,), daemon=True).start()

    def _pump(self, p):
        for line in p.stdout:
            self.hub.emit("console", {"src": self.name, "line": line.rstrip("\n"), "t": time.time()})
        code = p.wait()
        self.hub.emit("console", {"src": self.name, "line": f"[{self.name} exited with code {code}]", "t": time.time()})
        self.hub.emit("proc", self.status())

    def stop(self, grace=10.0):
        if not self.running:
            return False
        p = self.p
        os.killpg(p.pid, signal.SIGINT)

        def escalate():
            try:
                p.wait(grace)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGTERM)
        threading.Thread(target=escalate, daemon=True).start()
        return True

    def status(self):
        return {"name": self.name, "running": self.running, "pid": self.p.pid if self.p else None,
                "since": self.t0, "exit": None if self.p is None or self.running else self.p.returncode,
                "meta": self.meta}


class Agent(Node):
    def __init__(self, hub, log_dir):
        super().__init__("skyscan_bench_console")
        self.hub, self.log_dir = hub, log_dir
        self.lock = threading.Lock()
        self.pose, self.pose_rx = None, 0.0
        self.fc, self.fc_rx = {}, 0.0
        self.winch, self.winch_rx = {}, 0.0
        self.cam_times = collections.deque(maxlen=400)
        self.markers, self.markers_rx = None, 0.0
        self.zones, self.zones_rx = None, 0.0
        self.ranges = {}  # topic -> (range, min, max, rx)
        self.result = None
        self.phase = Proc(hub, "phase")
        self.bag = Proc(hub, "bag")

        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)  # matches reliable publishers too
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_pose, be)
        self.create_subscription(String, "/skyscan/fc/state", self._on_fc, be)
        self.create_subscription(String, "/skyscan/winch/state", self._on_winch, be)
        self.create_subscription(CameraInfo, "/skyscan/camera/camera_info", self._on_cam, be)
        self.create_subscription(String, "/skyscan/perception/markers", self._on_markers, be)
        self.create_subscription(String, "/skyscan/perception/zones", self._on_zones, be)
        self.create_subscription(String, "/skyscan/phase/result", self._on_result, latched)
        self.create_subscription(String, "/skyscan/phase/marker", self._on_phase_marker, latched)
        self.create_subscription(Log, "/rosout", self._on_rosout, QoSProfile(depth=200))
        self.range_subs = {}
        self.pub_gimbal = self.create_publisher(Vector3, "/skyscan/gimbal/cmd", 10)
        self.pub_winch = self.create_publisher(Float32, "/skyscan/winch/cmd_length", 10)
        self.triggers = {n: self.create_client(Trigger, n) for n in
                         ("/skyscan/phase/start", "/skyscan/phase/abort", "/skyscan/mission/start",
                          "/skyscan/mission/abort", "/skyscan/winch/release")}
        self.snap_dir = log_dir / "snapshots"
        self.snap_lock = threading.Lock()
        self.create_timer(2.0, self._discover_ranges)
        self.create_timer(0.2, self._telemetry)

    # ------------------------------------------------------------------ subscriptions
    def _on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose, self.pose_rx = [p.x, p.y, p.z, math.degrees(yaw)], time.time()

    def _on_fc(self, m):
        self.fc, self.fc_rx = json.loads(m.data), time.time()

    def _on_winch(self, m):
        self.winch, self.winch_rx = json.loads(m.data), time.time()

    def _on_cam(self, m):
        self.cam_times.append(time.time())

    def _on_markers(self, m):
        dets = json.loads(m.data)
        if dets:  # corners are not needed by the UI
            self.markers = [{k: d.get(k) for k in ("key", "world", "px_per_cell")} for d in dets]
            self.markers_rx = time.time()
            self.hub.emit("markers", {"t": self.markers_rx, "dets": self.markers}, keep=False)

    def _on_zones(self, m):
        dets = json.loads(m.data)
        if dets:  # outlines are long; the UI only needs colour, size and centre
            self.zones = [{k: d.get(k) for k in ("color", "area_m2", "center", "edge")} for d in dets if d.get("world")]
            self.zones_rx = time.time()

    def _on_phase_marker(self, m):  # pattern a phase read (p3b_marker_fetch), kept for late joiners
        self.hub.emit("phase_marker", {"t": time.time(), "text": m.data})

    def _on_result(self, m):
        self.result = json.loads(m.data)
        self.hub.emit("result", self.result)

    def _on_rosout(self, m):
        if m.name == self.get_name():
            return
        self.hub.emit("rosout", {"t": m.stamp.sec + m.stamp.nanosec * 1e-9, "level": LEVELS.get(m.level, str(m.level)),
                                 "name": m.name, "msg": m.msg})

    def _discover_ranges(self):
        for topic, types in self.get_topic_names_and_types():
            if topic.startswith("/skyscan/range/") and "sensor_msgs/msg/Range" in types and topic not in self.range_subs:
                be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
                self.range_subs[topic] = self.create_subscription(
                    Range, topic, lambda m, t=topic: self.ranges.__setitem__(
                        t, (m.range, m.min_range, m.max_range, time.time())), be)

    def _telemetry(self):
        now = time.time()
        age = lambda t: None if not t else round(now - t, 2)  # noqa: E731
        cams = [t for t in self.cam_times if now - t < 2.0]
        self.hub.emit("telemetry", {
            "t": now,
            "pose": self.pose, "pose_age": age(self.pose_rx),
            "fc": self.fc, "fc_age": age(self.fc_rx),
            "winch": self.winch, "winch_age": age(self.winch_rx),
            "cam_fps": round(len(cams) / 2.0, 1), "cam_age": age(self.cam_times[-1] if self.cam_times else 0),
            "markers": self.markers, "markers_age": age(self.markers_rx),
            "zones": self.zones, "zones_age": age(self.zones_rx),
            "ranges": {k: {"range": v[0], "min": v[1], "max": v[2], "age": age(v[3])} for k, v in self.ranges.items()},
            "phase": self.phase.status(), "bag": self.bag.status(),
        }, keep=False)

    # ------------------------------------------------------------------ commands
    def trigger(self, name, timeout=5.0):
        cli = self.triggers[name]
        if not cli.wait_for_service(timeout_sec=1.0):
            return False, f"{name} not available (is the node running?)"
        done = threading.Event()
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return False, f"{name} timed out"
        r = fut.result()
        return r.success, r.message

    def snapshot(self, timeout=3.0):
        """Save the next camera frame as a JPEG with its pose. Subscribes only for that one frame: a
        standing subscription would copy every HD frame into this process."""
        import cv2
        import numpy as np
        with self.snap_lock:
            got, ev = [], threading.Event()

            def cb(m):
                if not got:
                    got.append(m)
                    ev.set()
            sub = self.create_subscription(Image, "/skyscan/camera/image_raw", cb,
                                           QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            try:
                if not ev.wait(timeout):
                    return False, f"no image on /skyscan/camera/image_raw in {timeout:.0f} s (is the camera running?)"
            finally:
                self.destroy_subscription(sub)
            m, t = got[0], time.time()
            ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(m.encoding)
            if ch is None:
                return False, f"unsupported image encoding {m.encoding}"
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * ch].reshape(m.height, m.width, ch)
            conv = {"rgb8": cv2.COLOR_RGB2BGR, "rgba8": cv2.COLOR_RGBA2BGR, "bgra8": cv2.COLOR_BGRA2BGR}.get(m.encoding)
            ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(img, conv) if conv else img, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not ok:
                return False, "JPEG encoding failed"
            self.snap_dir.mkdir(parents=True, exist_ok=True)
            name = f"snap_{datetime.datetime.fromtimestamp(t):%Y%m%d_%H%M%S_%f}"[:-3]
            meta = {"t": t, "stamp": m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, "width": m.width,
                    "height": m.height, "pose": self.pose, "pose_age": round(t - self.pose_rx, 2) if self.pose_rx else None,
                    "fc": self.fc}
            (self.snap_dir / f"{name}.json").write_text(json.dumps(meta, default=float))
            part = self.snap_dir / f"{name}.jpg.part"
            part.write_bytes(jpg.tobytes())
            part.rename(self.snap_dir / f"{name}.jpg")  # listed only once complete
        entry = self._snap_entry(self.snap_dir / f"{name}.jpg")
        self.hub.emit("snapshot", entry, keep=False)
        return True, f"saved {name}.jpg ({entry['size'] / 1e3:.0f} kB, {m.width}x{m.height})"

    def _snap_entry(self, f):
        meta = f.with_suffix(".json")
        try:
            meta = json.loads(meta.read_text()) if meta.exists() else {}
        except ValueError:
            meta = {}
        return {"name": f.name, "size": f.stat().st_size, "t": meta.get("t", f.stat().st_mtime), "meta": meta}

    def snapshots(self):
        return [self._snap_entry(f) for f in sorted(self.snap_dir.glob("snap_*.jpg"))] if self.snap_dir.exists() else []

    def launch_phase(self, a):
        phase, target = a["phase"], a.get("target", "drone")
        cmd = ["ros2", "launch", "skyscan_phases", "phase.launch.py", f"phase:={phase}", f"target:={target}",
               f"backend:={a.get('backend', 'sim')}", f"record:={'true' if a.get('record') else 'false'}",
               f"with_detector:={a.get('with_detector', 'auto')}", f"log_dir:={self.log_dir}"]
        for k in ("takeoff", "autostart"):
            if a.get(k) not in (None, ""):
                cmd.append(f"{k}:={str(a[k]).lower()}")
        if a.get("params"):
            cfg = yaml.safe_load(phases_yaml().read_text())
            ov = cfg["overrides"] = cfg.get("overrides") or {}
            tgt = ov[target] = ov.get(target) or {}
            tgt[phase] = {**(tgt.get(phase) or {}), **a["params"]}
            self.log_dir.mkdir(parents=True, exist_ok=True)
            path = self.log_dir / f".bench_{datetime.datetime.now():%Y%m%d_%H%M%S}_{phase}.yaml"
            path.write_text(yaml.safe_dump(cfg, sort_keys=False))
            cmd.append(f"config:={path}")
        self.phase.start(cmd, meta={"phase": phase, "target": target, "params": a.get("params") or {}})
        return True, f"launched {phase} on {target}"

    def command(self, a):
        c = a.get("cmd")
        if c == "phase_launch":
            return self.launch_phase(a)
        if c == "phase_stop":
            return (True, "sent SIGINT") if self.phase.stop() else (False, "no phase running")
        if c == "phase_start":
            return self.trigger("/skyscan/phase/start")
        if c == "phase_abort":
            return self.trigger("/skyscan/phase/abort")
        if c == "mission_start":
            return self.trigger("/skyscan/mission/start")
        if c == "mission_abort":
            return self.trigger("/skyscan/mission/abort")
        if c == "abort":  # the header button: land whatever is flying
            res = [(n, *self.trigger(f"/skyscan/{n}/abort", timeout=3.0)) for n in ("phase", "mission")]
            hit = [f"{n}: {msg}" for n, ok, msg in res if ok]
            return (True, "; ".join(hit)) if hit else (False, "nothing to abort (no phase or mission running)")
        if c == "snapshot":
            return self.snapshot()
        if c == "gimbal":
            self.pub_gimbal.publish(Vector3(x=0.0, y=float(a.get("pitch", 0.0)), z=float(a.get("yaw", 0.0))))
            return True, f"gimbal pitch {a.get('pitch', 0)} yaw {a.get('yaw', 0)}"
        if c == "winch_length":
            self.pub_winch.publish(Float32(data=float(a["length"])))
            return True, f"winch length {a['length']} m"
        if c == "winch_release":
            return self.trigger("/skyscan/winch/release")
        if c == "bag_start":
            self.log_dir.mkdir(parents=True, exist_ok=True)
            out = self.log_dir / f"bag_{datetime.datetime.now():%Y%m%d_%H%M%S}_bench"
            self.bag.start(["ros2", "bag", "record", "-e", BAG_TOPICS, "-o", str(out)], meta={"out": str(out)})
            return True, f"recording to {out}"
        if c == "bag_stop":
            return (True, "bag stopped") if self.bag.stop() else (False, "no bag recording")
        return False, f"unknown command {c!r}"

    # ------------------------------------------------------------------ info / results
    def info(self):
        cfg = yaml.safe_load(phases_yaml().read_text())
        flags = phase_flags()
        out = {"config": str(phases_yaml()), "log_dir": str(self.log_dir), "safety": cfg.get("safety", {}), "phases": {}}
        for name, p in (cfg.get("phases") or {}).items():
            merged = {t: {**(p or {}), **(((cfg.get("overrides") or {}).get(t) or {}).get(name) or {})}
                      for t in ("sim", "drone")}
            flies = flags.get(name, True) if flags else not name.startswith("p0")
            out["phases"][name] = {"flies": flies, "params": merged}
        return out

    def results(self, limit=200):
        files = sorted(self.log_dir.glob("*.json"), key=lambda f: f.stat().st_mtime, reverse=True)[:limit]
        rows = []
        for f in files:
            try:
                r = json.loads(f.read_text())
                rows.append({"file": f.name, "phase": r.get("phase"), "target": r.get("target"), "result": r.get("result"),
                             "reason": r.get("reason"), "start": r.get("start"), "duration_s": r.get("duration_s")})
            except Exception:
                continue
        return rows


def make_handler(agent, hub):
    index = HERE / "index.html"

    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _cors(self):
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Expose-Headers", "X-Total-Size")

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body, default=float).encode()
            self.send_response(code)
            self._cors()
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_OPTIONS(self):
            self.send_response(204)
            self._cors()
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_GET(self):
            path = urlparse(self.path).path
            try:
                if path in ("/", "/index.html"):
                    return self._send(200, index.read_bytes(), "text/html; charset=utf-8")
                if path == "/events":
                    return self._events()
                if path == "/api/info":
                    return self._send(200, agent.info())
                if path == "/api/results":
                    return self._send(200, agent.results())
                if path.startswith("/api/results/"):
                    name = Path(unquote(path.rsplit("/", 1)[1])).name
                    f = agent.log_dir / name
                    if f.suffix == ".json" and f.exists():
                        return self._send(200, f.read_bytes())
                    return self._send(404, {"error": "no such record"})
                if path == "/api/snapshots":
                    return self._send(200, agent.snapshots())
                if path.startswith("/api/snapshots/"):
                    return self._snapshot_file(Path(unquote(path.rsplit("/", 1)[1])).name)
                self._send(404, {"error": "not found"})
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as e:
                self._send(500, {"error": str(e)})

        def do_POST(self):
            if urlparse(self.path).path != "/api/cmd":
                return self._send(404, {"error": "not found"})
            try:
                a = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                ok, msg = agent.command(a)
            except Exception as e:
                ok, msg, a = False, f"{type(e).__name__}: {e}", locals().get("a", {})
            hub.emit("ack", {"t": time.time(), "cmd": a.get("cmd") if isinstance(a, dict) else None, "ok": ok, "message": msg})
            self._send(200, {"ok": ok, "message": msg})

        def _snapshot_file(self, name):
            f = agent.snap_dir / name
            if f.suffix not in (".jpg", ".json") or not f.exists():
                return self._send(404, {"error": "no such snapshot"})
            data = f.read_bytes()
            q = parse_qs(urlparse(self.path).query)
            if "offset" in q:
                off = max(0, int(q["offset"][0]))
                data = data[off:off + int(q.get("length", [len(data)])[0])]
            self.send_response(200)
            self._cors()
            self.send_header("Content-Type", "image/jpeg" if f.suffix == ".jpg" else "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("X-Total-Size", str(f.stat().st_size))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _events(self):
            self.send_response(200)
            self._cors()
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            q, backlog = hub.subscribe()
            try:
                for kind, data in backlog:
                    self.wfile.write(f"event: {kind}\ndata: {data}\n\n".encode())
                self.wfile.flush()
                while True:
                    try:
                        kind, data = q.get(timeout=10.0)
                        self.wfile.write(f"event: {kind}\ndata: {data}\n\n".encode())
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                hub.unsubscribe(q)
                self.close_connection = True

    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--log-dir", default="~/skyscan_test_logs")
    args = ap.parse_args()

    rclpy.init()
    hub = Hub()
    agent = Agent(hub, Path(os.path.expanduser(args.log_dir)))
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(agent)
    threading.Thread(target=ex.spin, daemon=True).start()

    srv = ThreadingHTTPServer((args.bind, args.port), make_handler(agent, hub))
    srv.daemon_threads = True
    print(f"bench console: http://{args.bind}:{args.port}  (phases.yaml: {phases_yaml()}, logs: {agent.log_dir})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for p in (agent.phase, agent.bag):
            p.stop(grace=5.0)
        srv.server_close()
        ex.shutdown()
        agent.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
