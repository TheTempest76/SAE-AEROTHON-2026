"""Builds the SkyScan quadcopter (bodies, actuators, sensors, winch) from drone.yaml."""
import math

import numpy as np

from .mjcf import DRONE, PAYLOAD, VISUAL, sub


def spawn_height(cfg):
    """Height of the body origin above ground when the drone rests on its skids."""
    return -cfg["landing_gear"]["bottom_z"] + cfg["landing_gear"]["radius"] + 0.002


def payload_offset(cfg):
    """Payload centre relative to base_link when stowed under the winch."""
    w = cfg["winch"]
    p = w["payload"]
    z = w["pos"][2] - w["spool_radius"] - p["gap"] - p["size"][2] / 2
    return np.array([w["pos"][0], w["pos"][1], z])


def allocation_matrix(cfg):
    """4x4 matrix A with [T, tau_x, tau_y, tau_z]^T = A @ motor_thrusts (body FLU)."""
    km = cfg["propulsion"]["yaw_moment_coeff"]
    cols = []
    for m in cfg["motors"]:
        x, y = m["pos"]
        # A CCW prop (dir=+1) pushes the body clockwise -> negative z torque.
        cols.append([1.0, y, -x, -m["dir"] * km])
    return np.array(cols).T


def add_drone(doc, cfg, spawn_xy=(0.0, 0.0), spawn_yaw=0.0):
    """Add the drone and its payload to an MjcfDoc. Returns names useful to the sim."""
    wb = doc.worldbody
    fr, pr = cfg["frame"], cfg["propulsion"]
    z0 = spawn_height(cfg)
    quat = [math.cos(spawn_yaw / 2), 0, 0, math.sin(spawn_yaw / 2)]

    base = sub(wb, "body", name="base_link", pos=[spawn_xy[0], spawn_xy[1], z0], quat=quat)
    sub(base, "freejoint", name="root")
    sub(base, "site", name="imu", pos=[0, 0, 0], size=0.005, rgba=[1, 0, 0, 0])

    # --- frame ---
    ps = np.array(fr["plate_size"])
    sub(base, "geom", name="plate", type="box", size=ps / 2,
        pos=[fr["plate_center_x"], 0, -ps[2] / 2], mass=fr["plate_mass"], rgba=fr["rgba"], **DRONE)

    motor_top = pr["motor_height"] + pr["motor_length"]
    for i, m in enumerate(cfg["motors"]):
        x, y = m["pos"]
        # arm from plate centre line to the motor
        sub(base, "geom", name=f"arm{i + 1}", type="capsule", fromto=[0, 0, -0.002, x, y, -0.002],
            size=fr["arm_radius"], mass=fr["arm_mass"], rgba=fr["rgba"], **DRONE)
        sub(base, "geom", name=f"{m['name']}_can", type="cylinder",
            pos=[x, y, pr["motor_height"] / 2 + pr["motor_length"] / 2],
            size=[pr["motor_radius"], (pr["motor_height"] + pr["motor_length"]) / 2],
            mass=pr["motor_mass"], rgba=[0.6, 0.6, 0.65, 1], **DRONE)
        prop_rgba = [0.2, 0.4, 0.9, 0.35] if m["dir"] > 0 else [0.9, 0.3, 0.2, 0.35]
        sub(base, "geom", name=f"{m['name']}_prop", type="cylinder", pos=[x, y, motor_top + 0.004],
            size=[pr["prop_diameter"] / 2, 0.003], mass=pr["prop_mass"], rgba=prop_rgba, **DRONE)
        sub(base, "site", name=f"{m['name']}_site", pos=[x, y, motor_top + 0.004], size=0.004)

    for c in cfg["components"]:
        sub(base, "geom", name=c["name"], type="box", pos=c["pos"], size=np.array(c["size"]) / 2,
            mass=c["mass"], rgba=c["rgba"], **DRONE)

    # --- landing gear: four bent legs (body -> knee -> skid) + two skids ---
    lg = cfg["landing_gear"]
    zb = lg["bottom_z"]
    part_mass = lg["mass"] / 10
    gear = dict(size=lg["radius"], mass=part_mass, rgba=lg["rgba"], friction=[1.0, 0.01, 0.001], **DRONE)
    kx, ky, kz = lg["knee"]
    for sy in (+1, -1):
        y = sy * lg["skid_y"]
        sub(base, "geom", name=f"gear_skid_{'l' if sy > 0 else 'r'}", type="capsule",
            fromto=[lg["skid_x"][0], y, zb, lg["skid_x"][1], y, zb], **gear)
        for sx in (+1, -1):
            top = [sx * lg["leg_x"], sy * lg["leg_top_y"], -0.004]
            knee = [sx * kx, sy * ky, kz]
            foot = [sx * kx * 0.9, y, zb]
            sub(base, "geom", name=f"gear_upper_{sx}{sy}", type="capsule", fromto=top + knee, **gear)
            sub(base, "geom", name=f"gear_lower_{sx}{sy}", type="capsule", fromto=knee + foot, **gear)

    # --- GPS mast + puck ---
    gm = cfg.get("gps_mast")
    if gm:
        sub(base, "geom", name="gps_mast", type="capsule", fromto=list(gm["base"]) + list(gm["top"]),
            size=gm["radius"], mass=gm["mass"] * 0.4, rgba=[0.2, 0.2, 0.22, 1], **DRONE)
        sub(base, "geom", name="gps_here4", type="cylinder", pos=gm["top"],
            size=[gm["puck_radius"], gm["puck_height"] / 2], mass=gm["mass"] * 0.6, rgba=[0.12, 0.12, 0.12, 1], **DRONE)

    # --- prop guards: rings of capsules around each prop ---
    pg = cfg.get("prop_guard", {})
    if pg.get("enabled"):
        R = pr["prop_diameter"] / 2 + pg["clearance"]
        n = pg["segments"]
        for m in cfg["motors"]:
            cx, cy = m["pos"]
            z = motor_top + 0.004
            for k in range(n):
                a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
                sub(base, "geom", name=f"guard_{m['name']}_{k}", type="capsule",
                    fromto=[cx + R * math.cos(a0), cy + R * math.sin(a0), z, cx + R * math.cos(a1), cy + R * math.sin(a1), z],
                    size=pg["radius"], mass=pg["mass"] / n, rgba=[0.1, 0.1, 0.1, 1], **DRONE)

    # --- sensors mounts ---
    sn = cfg["sensors"]
    sub(base, "site", name="rangefinder", pos=sn["rangefinder_pos"], zaxis=[0, 0, -1], size=0.006,
        rgba=[0.9, 0.1, 0.1, 1])
    for rs in sn.get("range_sensors") or []:  # obstacle sensors: the ray runs along the site's z axis
        sub(base, "site", name=rs["name"], pos=rs["pos"], zaxis=rs["dir"], size=0.006, rgba=[0.1, 0.6, 0.9, 1])
    sub(base, "camera", name="chase", mode="trackcom", pos=[-2.2, 0, 1.1],
        xyaxes=[0, -1, 0, 0.45, 0, 0.9], fovy=60)

    # --- gimbal: yaw -> roll -> pitch, camera looks along +x of the pitch link ---
    g = cfg["gimbal"]
    gs = np.array(g["size"])
    deg = math.radians
    yaw_b = sub(base, "body", name="gimbal_yaw", pos=g["mount_pos"])
    sub(yaw_b, "joint", name="gimbal_yaw", type="hinge", axis=[0, 0, 1],
        range=[deg(g["yaw_range"][0]), deg(g["yaw_range"][1])], armature=0.002, damping=0.002)
    sub(yaw_b, "geom", type="cylinder", pos=[0, 0, -0.008], size=[0.018, 0.008],
        mass=g["mass"] * 0.25, rgba=[0.1, 0.1, 0.1, 1], **VISUAL)
    roll_b = sub(yaw_b, "body", name="gimbal_roll", pos=[0, 0, -0.02])
    sub(roll_b, "joint", name="gimbal_roll", type="hinge", axis=[1, 0, 0],
        range=[deg(g["roll_range"][0]), deg(g["roll_range"][1])], armature=0.002, damping=0.002)
    sub(roll_b, "geom", type="box", pos=[0, 0, -0.008], size=[0.012, gs[1] / 2, 0.006],
        mass=g["mass"] * 0.2, rgba=[0.15, 0.15, 0.15, 1], **VISUAL)
    pitch_b = sub(roll_b, "body", name="gimbal_pitch", pos=[0, 0, -(gs[2] - 0.02) / 2 - 0.006])
    # SIYI pitch is negative-down; this joint is positive-down, so its range is mirrored.
    sub(pitch_b, "joint", name="gimbal_pitch", type="hinge", axis=[0, 1, 0],
        range=[deg(-g["pitch_range"][1]), deg(-g["pitch_range"][0])], armature=0.002, damping=0.002)
    sub(pitch_b, "geom", name="gimbal_head", type="box", size=[gs[0] / 2.4, gs[1] / 2.4, (gs[2] - 0.02) / 2.4],
        mass=g["mass"] * 0.55, rgba=[0.12, 0.12, 0.12, 1], **VISUAL)
    sub(pitch_b, "geom", type="cylinder", pos=[gs[0] / 2.4, 0, 0], zaxis=[1, 0, 0], size=[0.011, 0.004],
        rgba=[0.05, 0.05, 0.3, 1], mass=0.001, **VISUAL)
    cam = g["camera"]
    sub(pitch_b, "camera", name="gimbal_cam", pos=[gs[0] / 2.4 + 0.005, 0, 0],
        xyaxes=[0, -1, 0, 0, 0, 1], fovy=cam["fovy"], resolution=[cam["width"], cam["height"]])

    # --- winch + payload ---
    w = cfg["winch"]
    sub(base, "geom", name="winch_spool", type="cylinder", pos=w["pos"], zaxis=[0, 1, 0],
        size=[w["spool_radius"], w["spool_width"] / 2], mass=w["mass"], rgba=[0.7, 0.7, 0.7, 1], **DRONE)
    hook = np.array(w["pos"]) - [0, 0, w["spool_radius"]]
    sub(base, "site", name="winch_out", pos=hook, size=0.003)

    p = w["payload"]
    c, s = math.cos(spawn_yaw), math.sin(spawn_yaw)
    off = payload_offset(cfg)
    pw = [spawn_xy[0] + c * off[0] - s * off[1], spawn_xy[1] + s * off[0] + c * off[1], z0 + off[2]]
    pay = sub(wb, "body", name="payload", pos=pw, quat=quat)
    sub(pay, "freejoint", name="payload_root")
    sub(pay, "geom", name="payload", type="box", size=np.array(p["size"]) / 2, mass=p["mass"],
        rgba=p["rgba"], friction=[1.0, 0.01, 0.001], **PAYLOAD)
    sub(pay, "site", name="payload_hook", pos=[0, 0, p["size"][2] / 2], size=0.004)

    rope = sub(doc.tendon, "spatial", name="winch_rope", width=w["rope_width"], rgba=[0.9, 0.9, 0.9, 1],
               limited="true", range=[0, p["gap"] + 0.01], solreflimit=[0.01, 1])
    sub(rope, "site", site="winch_out")
    sub(rope, "site", site="payload_hook")
    sub(doc.equality, "weld", name="payload_stow", body1="base_link", body2="payload")

    # --- actuators ---
    for m in cfg["motors"]:
        km = pr["yaw_moment_coeff"]
        sub(doc.actuator, "general", name=m["name"], site=f"{m['name']}_site",
            gear=[0, 0, 1, 0, 0, -m["dir"] * km], ctrlrange=[0, pr["max_thrust"]],
            dyntype="filter", dynprm=[pr["time_constant"]])
    for j in ("yaw", "roll", "pitch"):
        sub(doc.actuator, "position", name=f"gimbal_{j}", joint=f"gimbal_{j}", kp=g["kp"],
            kv=0.06, inheritrange="1")

    # --- sensors ---
    se = doc.sensor
    sub(se, "accelerometer", name="imu_acc", site="imu")
    sub(se, "gyro", name="imu_gyro", site="imu")
    sub(se, "framepos", name="gt_pos", objtype="site", objname="imu")
    sub(se, "framequat", name="gt_quat", objtype="site", objname="imu")
    sub(se, "framelinvel", name="gt_linvel", objtype="site", objname="imu")
    sub(se, "rangefinder", name="rangefinder", site="rangefinder", cutoff=sn["rangefinder_max"])
    for rs in sn.get("range_sensors") or []:
        sub(se, "rangefinder", name=rs["name"], site=rs["name"], cutoff=rs["max"])

    return {"body": "base_link", "payload": "payload", "rope": "winch_rope", "stow": "payload_stow"}
