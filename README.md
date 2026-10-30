# SkyScan Aerothon – Mission 2 workspace

ROS 2 Humble colcon workspace with a MuJoCo simulation of the SkyScan quadcopter
(Cube Orange+ / Jetson Orin Nano / SIYI A8 mini, 7" props) and the Mission 2 arena,
plus the mission code that will run on the Jetson.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch skyscan_mission demo.launch.py      # MuJoCo + ArduCopter SITL + ArUco marker detector + demo mission
```

ArduPilot SITL is expected in `~/ardupilot` (built with `./waf configure --board sitl && ./waf copter`).

- `src/skyscan_sim` – simulator (MuJoCo world generated from YAML; physics backend for ArduPilot SITL)
- `src/skyscan_mavlink` – pymavlink bridge (MAVROS-named topics) for SITL or the real Cube Orange+
- `src/skyscan_mission` – vehicle interface (sim / MAVROS), ArUco marker perception, mission logic
- `src/skyscan_phases` – phased flight tests (sim → SITL → bench → field), see its README
- `bench_console` – browser UI on the laptop for bench tests: live Jetson telemetry/logs, phase buttons, gimbal/winch controls

**On the drone (Jetson):** setup and the marker fetch test, see **[JETSON_SETUP.md](JETSON_SETUP.md)**.

Full explanation, assumptions, and how-to-extend: **[notes/README.md](notes/README.md)**.
