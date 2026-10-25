"""Run the sim with the MuJoCo viewer and keyboard teleop - no ROS needed.

    ros2 run skyscan_sim view            (or: python3 -m skyscan_sim.standalone)

Keys (chosen to avoid the viewer's own shortcuts):
    Home        arm + take off to 2 m
    End         land
    Arrows      move the position setpoint 1 m (world east/west/north/south)
    PgUp/PgDn   altitude +/- 0.5 m
    Insert      yaw setpoint +45 deg
    = / -       winch line +0.5 m / reel in fully
    Delete      release payload
    Backspace   reset
"""
import argparse
import math
import os
import time

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco.viewer  # noqa: E402
import numpy as np  # noqa: E402

from .sim_core import SkyScanSim  # noqa: E402

K_RIGHT, K_LEFT, K_DOWN, K_UP = 262, 263, 264, 265
K_PGUP, K_PGDN, K_HOME, K_END, K_INS, K_DEL, K_BKSP = 266, 267, 268, 269, 260, 261, 259


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config-dir", default=None)
    args = ap.parse_args()

    sim = SkyScanSim(args.config_dir)
    print(__doc__)
    print("world:", sim.xml_path)
    sp = {"pos": np.zeros(3), "yaw": 0.0}
    pending = []

    def on_key(key):
        pending.append(key)

    def handle(key):
        st = sim.state
        if key == K_HOME:
            sim.arm()
            sp["pos"] = np.array([st["pos"][0], st["pos"][1], 2.0])
            sp["yaw"] = math.atan2(st["R"][1, 0], st["R"][0, 0])
        elif key == K_END:
            sim.land()
            return
        elif key == K_BKSP:
            sim.reset()
            return
        elif key in (K_UP, K_DOWN, K_LEFT, K_RIGHT):
            sp["pos"] += {K_UP: [0, 1, 0], K_DOWN: [0, -1, 0], K_LEFT: [-1, 0, 0], K_RIGHT: [1, 0, 0]}[key]
        elif key == K_PGUP:
            sp["pos"][2] += 0.5
        elif key == K_PGDN:
            sp["pos"][2] = max(0.5, sp["pos"][2] - 0.5)
        elif key == K_INS:
            sp["yaw"] += math.radians(45)
        elif key == ord("="):
            sim.set_winch_length(sim.winch_target + 0.5)
            return
        elif key == ord("-"):
            sim.set_winch_length(0.0)
            return
        elif key == K_DEL:
            print(sim.release_payload()[1])
            return
        else:
            return
        sim.set_position(sp["pos"], sp["yaw"])
        print(f"setpoint {np.round(sp['pos'], 2)} yaw {math.degrees(sp['yaw']):.0f}")

    with mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=on_key, show_left_ui=False) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        v.cam.trackbodyid = sim.body
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 4.0, -20, 180
        wall0, sim0 = time.monotonic(), sim.time
        while v.is_running():
            while pending:
                handle(pending.pop(0))
            target = sim0 + time.monotonic() - wall0
            n = int((target - sim.time) / sim.dt)
            if n > 0:
                with v.lock():
                    sim.step(min(n, 50))
                if sim.time < sim0 or n > 50:
                    wall0, sim0 = time.monotonic(), sim.time
            v.sync()
            time.sleep(1 / 120)
            for c in sim.collisions:
                print("COLLISION", c)
            sim.collisions.clear()
    sim.close()


if __name__ == "__main__":
    main()
