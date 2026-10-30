"""ROS-independent SkyScan simulator: physics, stand-in autopilot, winch, gimbal, camera.

The ROS node (sim_node.py) is a thin wrapper around this class, so this file can be
used directly from Python for tests, tuning, RL, etc.
"""
import math

import mujoco
import numpy as np

from . import drone_model
from .config import load_configs
from .flight_controller import FlightController, Mode, yaw_from_R
from .world_builder import build_world


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class SkyScanSim:
    def __init__(self, config_dir=None, drone_cfg=None, arena_cfg=None, sim_cfg=None, out_dir=None, seed=0):
        d, a, s = load_configs(config_dir)
        self.drone_cfg = drone_cfg or d
        self.arena_cfg = arena_cfg or a
        self.sim_cfg = sim_cfg or s
        self.xml_path, self.info = build_world(self.drone_cfg, self.arena_cfg, self.sim_cfg, out_dir)
        self.model = mujoco.MjModel.from_xml_path(str(self.xml_path))
        self.data = mujoco.MjData(self.model)
        self.rng = np.random.default_rng(seed)
        m = self.model

        self.dt = m.opt.timestep
        self.decimation = int(self.sim_cfg["physics"].get("control_decimation", 2))
        self.body = m.body("base_link").id
        self.payload_body = m.body("payload").id
        self.rope = m.tendon("winch_rope").id
        self.stow_eq = m.equality("payload_stow").id
        self.motor_act = [m.actuator(mm["name"]).id for mm in self.drone_cfg["motors"]]
        self.gimbal_act = [m.actuator(f"gimbal_{j}").id for j in ("yaw", "roll", "pitch")]
        self.cam_id = m.camera("gimbal_cam").id
        self.range_names = [r["name"] for r in self.drone_cfg["sensors"].get("range_sensors") or []]
        self._sens = {n: (m.sensor(n).adr[0], m.sensor(n).dim[0])
                      for n in ("imu_acc", "imu_gyro", "gt_pos", "gt_quat", "gt_linvel", "rangefinder",
                                *self.range_names)}
        self._drone_bodies = {self.body} | {m.body(n).id for n in ("gimbal_yaw", "gimbal_roll", "gimbal_pitch")}
        self._ground_geom = m.geom("ground").id
        self._gear_geoms = {i for i in range(m.ngeom) if (m.geom(i).name or "").startswith("gear_")}
        self._renderer = None
        self.external_fc = False   # True when ArduPilot SITL drives the motors via set_motor_pwm()

        # nominal parameters handed to the autopilot (what you would tune in ArduPilot)
        mujoco.mj_forward(m, self.data)
        mass = m.body_subtreemass[self.body] + self.drone_cfg["winch"]["payload"]["mass"]
        M = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, M, self.data.qM)
        dof = m.jnt_dofadr[m.joint("root").id]
        inertia = M[dof + 3:dof + 6, dof + 3:dof + 6]
        pr = self.drone_cfg["propulsion"]
        self.fc = FlightController(mass, inertia, drone_model.allocation_matrix(self.drone_cfg),
                                   pr["max_thrust"], pr["idle_thrust"], self.sim_cfg["flight_controller"])
        self.reset()

    # ------------------------------------------------------------------ setup
    def reset(self):
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        d.eq_active[self.stow_eq] = 1
        mujoco.mj_forward(m, d)
        self.stow_length = float(d.ten_length[self.rope])
        m.tendon_range[self.rope] = [0.0, self.stow_length + 0.003]
        m.tendon_rgba[self.rope][3] = 1.0
        self.winch_length = self.stow_length
        self.winch_target = self.stow_length
        self.payload_released = False
        self.payload_attached = True
        self.delivery = None
        self.gimbal_cmd = np.array([0.0, 0.0])      # pitch, yaw (deg, SIYI convention)
        self.gimbal_lock_yaw = False
        self.fc.reset()
        self.step_count = 0
        self.collisions = []
        self._in_contact = set()
        self.red_incursions = []
        self._in_red = set()
        self._gust = np.zeros(3)
        self._range0 = None
        self._range0 = self._raw_range()
        self.state = self.get_state()

    def teleport(self, pos, yaw=0.0):
        """Place the drone (and its stowed payload) at pos with zero velocity. For tests / partial runs."""
        m, d = self.model, self.data
        quat = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        root = m.jnt_qposadr[m.joint("root").id]
        d.qpos[root:root + 3] = pos
        d.qpos[root + 3:root + 7] = quat
        off = _rot_z(yaw) @ drone_model.payload_offset(self.drone_cfg)
        proot = m.jnt_qposadr[m.joint("payload_root").id]
        d.qpos[proot:proot + 3] = np.array(pos) + off
        d.qpos[proot + 3:proot + 7] = quat
        d.qvel[:] = 0
        d.eq_active[self.stow_eq] = 1
        self.winch_length = self.winch_target = self.stow_length
        m.tendon_range[self.rope] = [0.0, self.stow_length + 0.003]
        mujoco.mj_forward(m, d)
        self.state = self.get_state()
        if self.fc.mode != Mode.DISARMED:
            self.fc.set_position(self.state["pos"], yaw)

    @property
    def time(self):
        return self.data.time

    # ------------------------------------------------------------------ state
    def _s(self, name):
        adr, dim = self._sens[name]
        return self.data.sensordata[adr:adr + dim].copy()

    def _raw_range(self):
        return float(self._s("rangefinder")[0])

    def range_sensors(self):
        """Distance (m) seen by each obstacle sensor in drone.yaml, -1 if nothing within its max range."""
        return {n: float(self._s(n)[0]) for n in self.range_names}

    def get_state(self):
        d = self.data
        R = d.xmat[self.body].reshape(3, 3).copy()
        pos = self._s("gt_pos")
        rng = self._raw_range()
        if rng >= 0 and self._range0 is not None:
            agl = rng * R[2, 2] - self._range0
        else:
            agl = pos[2] - drone_model.spawn_height(self.drone_cfg)
        return {
            "t": d.time,
            "pos": pos,
            "quat": self._s("gt_quat"),           # w, x, y, z  (body -> world)
            "R": R,
            "vel": self._s("gt_linvel"),          # world ENU
            "omega": self._s("imu_gyro"),         # body FLU
            "acc": self._s("imu_acc"),            # body FLU, specific force
            "range": rng,                         # -1 if nothing within range
            "agl": agl,                           # skids above ground
            "on_ground": agl < 0.04,
            "mode": self.fc.mode,
            "armed": self.fc.mode != Mode.DISARMED,
        }

    # ------------------------------------------------------------------ commands
    def arm(self):
        return self.fc.arm(self.state)

    def disarm(self):
        return self.fc.disarm()

    def set_position(self, pos, yaw=None):
        return self.fc.set_position(pos, yaw)

    def set_velocity(self, vel, yaw_rate=None):
        return self.fc.set_velocity(vel, yaw_rate, self.data.time)

    def land(self):
        return self.fc.land(self.state)

    def set_motor_pwm(self, pwm):
        """Motor commands from ArduPilot SITL (PWM, motor order = ArduPilot QUAD-X numbering)."""
        sc = self.sim_cfg["sitl"]
        pr = self.drone_cfg["propulsion"]
        u = (np.array(pwm[:4], float) - sc["pwm_min"]) / (sc["pwm_max"] - sc["pwm_min"])
        x = np.clip((u - sc["spin_deadband"]) / (1 - sc["spin_deadband"]), 0, 1)
        e = sc["thrust_expo"]
        self.data.ctrl[self.motor_act] = pr["max_thrust"] * ((1 - e) * x + e * x * x)

    def set_gimbal(self, pitch_deg, yaw_deg, lock_yaw=False):
        """SIYI convention: pitch -90 = straight down. yaw is relative to the nose unless lock_yaw."""
        g = self.drone_cfg["gimbal"]
        self.gimbal_cmd = np.array([np.clip(pitch_deg, *g["pitch_range"]), np.clip(yaw_deg, -180, 180)])
        self.gimbal_lock_yaw = lock_yaw

    def set_winch_length(self, length):
        """Commanded line length below the spool (m). <= stow length reels the payload back in."""
        self.winch_target = float(np.clip(length, self.stow_length, self.drone_cfg["winch"]["max_length"]))

    def release_payload(self):
        if self.payload_released:
            return False, "already released"
        self.payload_released = True
        self.payload_attached = False
        self.data.eq_active[self.stow_eq] = 0
        self.model.tendon_range[self.rope] = [0.0, 1e3]
        self.model.tendon_rgba[self.rope][3] = 0.0
        self.delivery = self._evaluate_delivery()
        return True, self.delivery["summary"]

    def payload_state(self):
        d = self.data
        p = d.xpos[self.payload_body].copy()
        half = self.drone_cfg["winch"]["payload"]["size"][2] / 2
        v = d.cvel[self.payload_body][3:]
        return {"pos": p, "on_ground": bool(p[2] - half < 0.02 and np.linalg.norm(v) < 0.3),
                "attached": self.payload_attached, "released": self.payload_released,
                "winch_length": self.winch_length, "winch_target": self.winch_target,
                "stowed": bool(self.data.eq_active[self.stow_eq])}

    def _evaluate_delivery(self):
        p = self.data.xpos[self.payload_body][:2]
        best = None
        for mk in self.info["markers"]:
            if mk["type"] not in ("qr", "aruco"):
                continue
            dist = float(np.linalg.norm(p - np.array(mk["center"])))
            if best is None or dist < best[1]:
                best = (mk["name"], dist)
        in_red = False
        for mk in self.info["markers"]:
            if mk["type"] == "zone" and mk["name"] == "red_zone":
                c, s = np.array(mk["center"]), np.array(mk["size"])
                in_red = bool(np.all(np.abs(p - c) <= s / 2))
        on_ground = self.payload_state()["on_ground"]
        summary = (f"payload released at ({p[0]:.2f}, {p[1]:.2f}), {'on ground' if on_ground else 'IN THE AIR'}, "
                   f"nearest marker {best[0]} at {best[1]:.2f} m" + (", INSIDE RED ZONE" if in_red else ""))
        return {"pos": p.tolist(), "nearest": best[0], "distance": best[1], "on_ground": bool(on_ground),
                "in_red_zone": in_red, "summary": summary, "t": self.data.time}

    # ------------------------------------------------------------------ stepping
    def _gimbal_targets(self, R_body):
        """Joint angles (yaw, roll, pitch) that keep the camera at the commanded earth-frame attitude."""
        pitch_cmd, yaw_cmd = np.radians(self.gimbal_cmd)
        psi = yaw_cmd if self.gimbal_lock_yaw else yaw_from_R(R_body) + yaw_cmd
        R_des = _rot_z(psi) @ _rot_y(-pitch_cmd)      # joint pitch is positive-down
        M = R_body.T @ R_des                           # = Rz(a) Rx(b) Ry(c)
        b = math.asin(np.clip(M[2, 1], -1, 1))
        a = math.atan2(-M[0, 1], M[1, 1])
        c = math.atan2(-M[2, 0], M[2, 2])
        return a, b, c

    def _aero(self):
        ph = self.sim_cfg["physics"]
        ae = self.drone_cfg["aero"]
        gust = ph.get("wind_gust", 0.0)
        if gust > 0:
            self._gust += (-self._gust * self.dt + gust * math.sqrt(2 * self.dt) * self.rng.standard_normal(3))
        wind = np.array(ph.get("wind", [0, 0, 0])) + self._gust
        R = self.data.xmat[self.body].reshape(3, 3)
        v_rel_b = R.T @ (self.state["vel"] - wind)
        k = np.array([ae["drag_xy"], ae["drag_xy"], ae["drag_z"]])
        f_b = -k * v_rel_b * np.abs(v_rel_b)
        self.data.xfrc_applied[self.body, :3] = R @ f_b

    def _winch(self):
        w = self.drone_cfg["winch"]
        step = w["speed"] * self.dt
        self.winch_length += np.clip(self.winch_target - self.winch_length, -step, step)
        if self.payload_released:
            return  # empty line: nothing attached any more
        stowed = self.data.eq_active[self.stow_eq]
        if stowed and self.winch_target > self.stow_length + 1e-3:
            self.data.eq_active[self.stow_eq] = 0           # unlatch, start paying out
        elif not stowed and self.winch_length <= self.stow_length + 1e-3 \
                and self.data.ten_length[self.rope] < self.stow_length + 0.01:
            self.data.eq_active[self.stow_eq] = 1           # reeled fully in: latch again
        self.model.tendon_range[self.rope] = [0.0, self.winch_length + 0.003]

    def _check_collisions(self):
        m, d = self.model, self.data
        now = set()
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            b1, b2 = m.geom_bodyid[g1], m.geom_bodyid[g2]
            if b1 in self._drone_bodies and b2 not in self._drone_bodies:
                dg, og = g1, g2
            elif b2 in self._drone_bodies and b1 not in self._drone_bodies:
                dg, og = g2, g1
            else:
                continue
            if og == self._ground_geom and dg in self._gear_geoms:
                continue  # normal landing gear contact
            now.add((m.geom(dg).name or f"geom{dg}", m.geom(og).name or f"geom{og}"))
        for pair in now - self._in_contact:
            self.collisions.append({"t": d.time, "drone_geom": pair[0], "hit": pair[1]})
        self._in_contact = now
        # flying over a red (no-fly) zone counts as an incursion, logged once per entry
        p = d.xpos[self.body][:2]
        inside = set()
        for mk in self.info["markers"]:
            if mk["type"] == "zone" and mk["name"].startswith("red_zone"):
                a = math.radians(mk.get("yaw", 0.0))
                rel = _rot_z(-a)[:2, :2] @ (p - np.array(mk["center"]))
                if np.all(np.abs(rel) <= np.array(mk["size"]) / 2):
                    inside.add(mk["name"])
        for name in inside - self._in_red:
            self.red_incursions.append({"t": d.time, "zone": name, "pos": p.round(2).tolist()})
        self._in_red = inside

    def step(self, n=1):
        for _ in range(n):
            if self.step_count % self.decimation == 0:
                self.state = self.get_state()
                if not self.external_fc:
                    motors = self.fc.update(self.dt * self.decimation, self.data.time, self.state)
                    self.data.ctrl[self.motor_act] = motors
                self.data.ctrl[self.gimbal_act] = self._gimbal_targets(self.state["R"])
                self._aero()
            self._winch()
            mujoco.mj_step(self.model, self.data)
            self.step_count += 1
            if self.step_count % 10 == 0:
                self._check_collisions()
        self.state = self.get_state()

    def run_for(self, seconds):
        self.step(int(round(seconds / self.dt)))

    # ------------------------------------------------------------------ camera
    def camera_intrinsics(self):
        cam = self.drone_cfg["gimbal"]["camera"]
        w, h = cam["width"], cam["height"]
        fy = (h / 2) / math.tan(math.radians(cam["fovy"]) / 2)
        return {"width": w, "height": h, "fx": fy, "fy": fy, "cx": w / 2, "cy": h / 2}

    def camera_pose(self):
        """Camera optical frame (x right, y down, z forward) pose in world: (pos, R)."""
        d = self.data
        R = d.cam_xmat[self.cam_id].reshape(3, 3)
        R_opt = np.column_stack([R[:, 0], -R[:, 1], -R[:, 2]])
        return d.cam_xpos[self.cam_id].copy(), R_opt

    def render_camera(self):
        """RGB uint8 image from the gimbal camera. Must be called from one thread consistently."""
        if self._renderer is None:
            cam = self.drone_cfg["gimbal"]["camera"]
            self._renderer = mujoco.Renderer(self.model, cam["height"], cam["width"])
            # what a real camera sees: no rangefinder rays (MuJoCo draws them as a yellow line from
            # the drone to the ground, right across a code below it in a straight-down view)
            self._scene_opt = mujoco.MjvOption()
            self._scene_opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0
        self._renderer.update_scene(self.data, camera=self.cam_id, scene_option=self._scene_opt)
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
