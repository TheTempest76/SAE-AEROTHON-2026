# SkyScan Aerothon – Simulation & ROS 2 Workspace Notes

These notes explain what is in this workspace, how each part works, the assumptions behind
it, and how this kind of system is normally built (so you know which parts are
"competition-grade" and which are stand-ins to replace).

![arena](img/arena_overview.png)

---

## 1. TL;DR – how to run it

On the real drone (geofence, take-off, abort, bench console): see [field_operations.md](field_operations.md).

```bash
cd ~/skyscan-aerothon
source /opt/ros/humble/setup.bash
colcon build --symlink-install          # --symlink-install: edits to YAML/Python apply without rebuilding
source install/setup.bash

# 1) MuJoCo world flown by the REAL ArduCopter firmware (SITL) + MAVLink bridge
ros2 launch skyscan_sim sitl.launch.py                     # QGroundControl: connect TCP 127.0.0.1:5762

# 2) Full demo: MuJoCo + ArduPilot SITL + ArUco marker detector + autonomous Mission 2
ros2 launch skyscan_mission demo.launch.py                 # add headless:=true for no window
ros2 launch skyscan_mission demo.launch.py show_camera:=true   # also show the gimbal camera + detections
ros2 launch skyscan_mission demo.launch.py autopilot:=internal # stand-in controller instead of SITL (fast, no ArduPilot)

# Stand-in controller only, no ArduPilot
ros2 launch skyscan_sim sim.launch.py

# 3) No ROS at all: viewer + keyboard teleop (good for checking edits to the YAML)
ros2 run skyscan_sim view

# 4) Tests (headless, ~6 s)
cd src/skyscan_sim && python3 -m pytest test/
```

ArduPilot SITL needs a one-time build in `~/ardupilot` (already done on this laptop):

```bash
git clone --depth 1 --branch Copter-4.7.2 --recurse-submodules --shallow-submodules \
    https://github.com/ArduPilot/ardupilot.git ~/ardupilot
pip install --user "empy==3.3.4" pexpect future pymavlink lxml
cd ~/ardupilot && ./waf configure --board sitl && ./waf copter      # ~4 min
```

What the demo does. The ArUco version (2026-10-30) was verified headless with the stand-in autopilot
(`autopilot:=internal`); the earlier QR version also flew in ArduCopter 4.7.2 SITL. Run it in SITL
again before trusting the timings.

| Step | What happens | Result in the last stand-in run |
|---|---|---|
| 1 Lift off | arm in GUIDED, NAV_TAKEOFF to 2 m | ✔ (EKF ready ~45 s after SITL boot) |
| 2 Read Target A | hover over the *Target A* ArUco marker and read its pattern (`4X4_50:23`): it needs agreeing reads, not one frame | all 9 reads agree |
| 3 Search | fly straight to the delivery zone (no forward corridor any more), lawn-mower it at 6 m from the corner nearest the drone; every marker's pattern is compared with Target A's, others are skipped; a marker counts only after 3 agreeing sightings at one place; red zones never overflown | the 4 other markers rejected, T4 confirmed 3 of 3 |
| 4 Deliver | centre over T4 at 5 m, re-read its pattern there (refuses to drop if it reads differently), lower the payload on the winch, release on touchdown | 38 of 38 reads at 5 m are `4X4_50:23`; payload 1 cm from the T4 centre |
| 5 Exit corridor | turn round, find the 11.5 ft exit corridor by the blue cloth at its mouth, come down in front of it and line up on the blue banner over the mouth, map its 3 obstacles with the range sensors and fly round them | no contact |
| 6 Land | back to the pad, LAND, auto-disarm | ✔ |

Keyboard teleop in `ros2 run skyscan_sim view`: **Home** arm+takeoff, **End** land, **arrows** move 1 m,
**PgUp/PgDn** altitude, **Insert** yaw +45°, **= / -** winch out / in, **Delete** release payload,
**Backspace** reset. In the MuJoCo window, `[` / `]` cycle cameras (try `chase`, `gimbal_cam`, `top_down`).

---

## 2. Workspace layout

```
skyscan-aerothon/                 <- colcon workspace root (ROS 2 Humble)
├── notes/                        <- you are here
├── src/
│   ├── skyscan_sim/              <- runs on the laptop: MuJoCo sim + ROS bridge
│   │   ├── config/
│   │   │   ├── drone.yaml        <- airframe (dimensions from the 2D sketch), motors, gimbal, winch
│   │   │   ├── arena.yaml        <- Mission 2 layout: zones, ArUco markers, exit corridor, obstacles
│   │   │   ├── sim.yaml          <- physics, wind, noise, autopilot choice, SITL settings, stand-in gains
│   │   │   └── sitl/skyscan_copter.parm <- ArduCopter params for this airframe (frame, motors, rangefinder, speeds)
│   │   ├── skyscan_sim/
│   │   │   ├── mjcf.py           <- tiny XML helpers + collision bit masks
│   │   │   ├── drone_model.py    <- drone.yaml  -> MJCF bodies/actuators/sensors, mixer matrix
│   │   │   ├── world_builder.py  <- arena.yaml  -> MJCF, marker textures; `ros2 run skyscan_sim build_world`
│   │   │   ├── flight_controller.py <- stand-in for ArduPilot GUIDED mode (cascade PID + geometric attitude)
│   │   │   ├── sim_core.py       <- ROS-free simulator class (physics, winch, gimbal, camera, events)
│   │   │   ├── sitl_json.py      <- ArduPilot SITL JSON physics backend (UDP 9002, NED/FRD conversion)
│   │   │   ├── sim_node.py       <- ROS 2 node around sim_core (wall-clock or SITL lock-step)
│   │   │   └── standalone.py     <- viewer + keyboard teleop without ROS
│   │   ├── launch/sim.launch.py  <- stand-in controller
│   │   ├── launch/sitl.launch.py <- MuJoCo + arducopter + mavlink_bridge
│   │   └── test/test_sim.py
│   ├── skyscan_mavlink/          <- pymavlink bridge: MAVROS-named topics + /skyscan/fc services (SITL or real Cube)
│   ├── skyscan_phases/           <- phased tests (p0 preflight ... p7 corridor), pass gates, TEST_LOG.md
│   └── skyscan_mission/          <- runs on the Jetson Orin Nano (and against the sim)
│       ├── config/mission.yaml   <- altitudes, speeds, search pattern, corridor names
│       ├── skyscan_mission/
│       │   ├── vehicle_interface.py <- ONE API for sim and real drone (backend: sim | mavros)
│       │   ├── marker_detector.py <- ArUco read (aruco.py) + projection to map coordinates
│       │   ├── marker_match.py   <- which marker matches Target A (agreeing sightings per place)
│       │   └── demo_mission.py   <- baseline Mission 2 state machine
│       └── launch/demo.launch.py
└── build/ install/ log/          <- colcon output (git-ignored)
```

The split into two packages is deliberate: **`skyscan_mission` must never import MuJoCo or
`skyscan_sim`**. On the Jetson you only build `skyscan_mission`; in simulation the very same
nodes talk to `skyscan_sim` instead of MAVROS.

---

## 3. How it works

### 3.1 Everything is generated from YAML

There is no hand-written MuJoCo XML. `world_builder.build_world()` reads the three YAML
files and writes `~/.cache/skyscan_sim/skyscan_world.xml` (plus marker PNGs in `assets/`) every
time the sim starts. This is what makes it easy to change:

* the organisers move an ArUco marker → edit its `center` in `arena.yaml` (`id` = its pattern);
* the frame changes → edit `drone.yaml`;
* a new kind of object (a gate, a pole, a net) → add a `_build_<type>()` function in
  `world_builder.py` and register it in `BUILDERS`.

To inspect the generated model: `ros2 run skyscan_sim build_world` prints the XML path; open
it with `python3 -m mujoco.viewer --mjcf=<path>`.

Every arena object can carry `enabled: false` to drop it without deleting it, and you can
point the launch files at a different arena file:
`ros2 launch skyscan_sim sim.launch.py arena_config:=/path/to/event_day.yaml`.

### 3.2 The drone (Figure 2.3 sketch + AT2026RC18 CAD render)

![drone](img/drone.png) ![front](img/drone_front.png) ![top](img/drone_top.png)

The visual layout follows the CAD render, approximated with simple shapes:
- Li-ion pack (2) on top, Jetson Orin Nano Super (11) under it, Cube Orange+ (12) and the 4-in-1 ESC (13) on the centre plate.
- Here 4 GPS (1) on a mast at the back.
- Ring guards around the 7" props (5) on AOS Supernova 2807 motors (10).
- Four bent legs on two skids (4).
- Under the frame, the spool (7) with its N20 motor (6), the servo latch mount (9) and the Dyneema line (8).
- SIYI A8 (3) at the front.

The 2D dimensions still come from the sketch (table below). The heights and masses in `drone.yaml` are estimates (total 1.87 kg + 0.2 kg payload).

Body frame is ROS `base_link` (FLU: x forward, y left, z up), origin at the centre of the
Jetson / top of the centre plate.

**Which end is the front?** The 150 mm / 46.5° dash-dot lines in the sketch come out of the
A8 mini, and 2 × 46.5° = 93°, the A8 mini's diagonal field of view. So the gimbal end is
the front. Order from back to front: Cube Orange+ → Jetson → 45×45 box → A8 mini.

| Item | Sketch (mm) | Used (m) | Note |
|---|---|---|---|
| Props | Ø180, “7 inch” | Ø0.1778 | |
| Motor lateral offset | Jetson ½-width 45.25 + 90.5 | ±0.1358 | |
| Motor longitudinal offset | prop spacing ≈197 (scaled off the sketch) | ±0.0985 | front/back props almost touch, as in the sketch |
| Cube Orange+ | 95 × 45 | 0.095 × 0.045 × 0.035 | |
| Jetson Orin Nano | 103 × 90.5 | 0.103 × 0.0905 × 0.030 | |
| 45 × 45 box | 45 × 45 | `power_module` | role ASSUMED |
| SIYI A8 mini | 58 × 60, FOV 93° diag | 0.060 × 0.058 × 0.070, fovy 54.6° (16:9) | 3-axis gimbal, pitch −90…+25°, yaw ±135° |

**ASSUMED (not in the sketch, so replace with real numbers):** all heights, every mass
(total 1.50 kg + 0.20 kg payload), a 6S 3000 mAh battery under the plate, skid landing gear
22.5 cm tall (so the stowed payload clears the ground), the winch under the battery, a
downward rangefinder, 14 N max thrust per motor, 35 ms motor lag, drag coefficients.
Weigh the real parts and update `drone.yaml`. The inertia is computed automatically from
the part boxes.

Physics details:

* **Motors** are MuJoCo `general` actuators on a site at each prop hub. Each one applies a
  thrust force along body z plus a reaction torque `∓k·thrust` about z (CCW props push the
  body clockwise). A first-order filter (`time_constant`) models spin-up.
* **Motor order** is ArduPilot QUAD-X (1 front-right CCW, 2 rear-left CCW, 3 front-left CW,
  4 rear-right CW), so mixer maths and logs line up with ArduPilot.
* **Aerodynamics**: quadratic body drag, optional constant wind plus random gusts (`sim.yaml`).
* **Collisions** use bit masks (`mjcf.py`): the drone hits the world, the payload hits the world,
  and the drone never hits its own payload. Any contact other than skids on the ground is
  reported as a `collision` event, which is how the demo shows it cleared the obstacles.

### 3.3 Winch / pulley payload

![winch](img/winch_lowering.png)

* While stowed, the payload is a separate free body held by a **weld constraint** under the spool.
* Paying out turns the weld off. The line is a **spatial tendon** from the spool to the
  payload hook, with an upper length limit equal to the current line length, so it behaves
  like a rope: taut when stretched, slack otherwise, and free to swing.
  The winch moves that limit at `speed` m/s.
* **Release** removes the length limit and hides the line, so the payload is free. The sim
  then reports where it landed, the nearest marker, the distance to it, and whether it is
  inside the red zone (`/skyscan/sim/events`). Flying over a `red_zone*` zone is also reported
  there as a `red_zone` event, once per entry.
* Reeling fully back in re-latches the weld.

### 3.4 Autopilot: ArduPilot SITL (default) or the stand-in controller

**ArduPilot SITL (`autopilot: sitl`, `sitl.launch.py`).** This is the real ArduCopter 4.7.2
firmware compiled for Linux, with MuJoCo as its physics engine:

```
 arducopter (SITL) ──servo PWM (binary UDP → :9002)──►  sim_node (MuJoCo)
        ▲   ◄──── JSON: time, gyro, accel, NED pos/vel, attitude, rng_1 ────┘   steps 1/1200 s per packet
        │ MAVLink tcp:5760                                   (lock-step: neither side runs ahead)
 mavlink_bridge ──► /mavros/local_position/*, /skyscan/fc/state ──► mission
                ◄── /mavros/setpoint_position/local, /skyscan/fc/arm|land ◄──┘
 QGroundControl / MAVProxy ── tcp:5762 (optional, watch the flight, change params)
```

* **MuJoCo is the physics backend.** SITL sends the 4 motor PWMs. The sim turns them into thrust
  with a curve matching ArduPilot's `MOT_THST_EXPO` model (`sim.yaml → sitl`), steps physics,
  and replies with IMU, position, velocity and attitude converted from ENU/FLU to NED/FRD.
  ArduPilot simulates GPS, compass and baro from that state, runs its EKF3, and flies the
  drone with its own attitude and position controllers, mode logic and failsafes.
* **Airframe parameters** are in `config/sitl/skyscan_copter.parm`: QUAD-X, the thrust curve,
  the downward rangefinder (`RNGFND1_TYPE 100`, fed from the sim), WPNAV speeds and no GCS
  failsafe. These are a sensible starting point for the real Cube too.
* **`-w` wipes the parameter storage at every start**, so the `.parm` files always apply.
  Change parameters in that file, or live from QGC, but live changes are lost on restart.
* **Home** (lat, lon, alt) is set in `sim.yaml → sitl.home`. It is a placeholder; set it to the
  event site.
* **Heights:** ArduPilot's local origin is on the ground under the vehicle, so it reports
  z ≈ 0 on the skids. The bridge adds `origin_offset` (the 0.23 m rest height) so `map`
  coordinates match the simulator and the arena. On the real drone set it to `[0, 0, 0]`, or to
  the surveyed position of the pad.

**MAVLink bridge (`skyscan_mavlink/bridge.py`).** MAVROS needs `sudo apt install`, and this
laptop has no passwordless sudo, so I wrote a small pymavlink node that provides exactly what
the mission uses:
* The MAVROS topic names, and the same `/skyscan/fc/arm` / `/skyscan/fc/land` services as the stand-in.
* **arm:** waits for the EKF, switches to GUIDED, arms, and retries while pre-arm checks fail.
* **take-off:** ArduCopter ignores GUIDED position targets on the ground, so the first position
  setpoint above 0.5 m is turned into `MAV_CMD_NAV_TAKEOFF`.
* **land:** switches to LAND mode.

It also works on the real Cube over serial (`connection:=/dev/ttyTHS1 baud:=921600`).
**On our drone the Cube is on USB, not a UART:** use
`connection:=/dev/serial/by-id/usb-CubePilot_CubeOrange+_2A003A000551333232393436-if00`
(`if00` is MAVLink, `if02` is the SLCAN port; baud is ignored on USB). The by-id path is
stable, `/dev/ttyACM0` may renumber.
MAVROS remains the standard option. Once installed, run it instead of the bridge and use
`backend: mavros` in `mission.yaml`.

**Stand-in controller (`autopilot: internal`, `sim.launch.py`).** This is `flight_controller.py`,
a small re-implementation of the same GUIDED-mode structure. It needs no firmware, starts
instantly and is what the pytest suite uses. It is useful for fast iteration and CI; use SITL
for anything you want to trust.

```
position error ─P→ velocity setpoint ─PID→ acceleration ─→ thrust vector (tilt-limited) + yaw
   → desired attitude (SO(3)) ─PD (Lee geometric controller)→ body torques ─mixer→ 4 motor thrusts
```

It has GUIDED-like modes (position or velocity setpoints, setpoint timeout → hold), a LAND
mode with auto-disarm, speed / tilt / acceleration limits, and a **yaw slew limit**
(ArduPilot `ATC_SLEW_YAW`). The slew limit matters: an instant 180° yaw step is singular for
the attitude controller and made the drone tumble into an obstacle during testing. Gains
are in `sim.yaml`.

### 3.5 Gimbal and camera

The gimbal is three hinge joints (yaw → roll → pitch) driven by position servos. Each control
tick, the sim computes the joint angles that keep the camera at the commanded
**earth-frame** pitch, with yaw following the nose like SIYI “follow” mode. So the image stays
steady while the drone tilts, as with the real A8 mini. The commands use SIYI's sign
convention (pitch −90° = straight down).

The camera is rendered offscreen at 1280×720, 10 Hz (`drone.yaml → gimbal.camera`) and published
with `camera_info` (exact intrinsics) and the camera pose in the map frame (optical
convention: x right, y down, z forward).

![gimbal view](img/gimbal_cam_T4_5m.png)

### 3.6 ROS 2 interface (sim ⇄ mission)

The vehicle side uses **MAVROS topic names and message types**, so on the real drone the
mission nodes connect to MAVROS instead of the sim:

| Topic / service | Type | Sim | Real drone |
|---|---|---|---|
| `/mavros/local_position/pose` | PoseStamped | published by sim | MAVROS (EKF output) |
| `/mavros/local_position/velocity_local` | TwistStamped | sim | MAVROS |
| `/mavros/local_position/odom`, `/mavros/imu/data`, `/mavros/rangefinder/rangefinder` | Odometry / Imu / Range | sim | MAVROS |
| `/mavros/setpoint_position/local` | PoseStamped | consumed by stand-in FC | MAVROS → ArduPilot GUIDED |
| `/mavros/setpoint_velocity/cmd_vel` | TwistStamped | consumed | MAVROS → ArduPilot GUIDED |
| `/skyscan/fc/arm`, `/skyscan/fc/land` | SetBool / Trigger | sim services | replaced by `/mavros/set_mode`, `/mavros/cmd/arming`, `/mavros/cmd/takeoff` (done in `vehicle_interface.py`, backend `mavros`) |
| `/skyscan/gimbal/cmd` | Vector3 (y = pitch°, z = yaw°) | sim | your SIYI driver node (SIYI SDK over UDP) |
| `/skyscan/winch/cmd_length`, `/skyscan/winch/release`, `/skyscan/winch/state` | Float32 / Trigger / String(JSON) | sim | your winch driver node (servo / GPIO / MAVLink `DO_SET_SERVO`) |
| `/skyscan/camera/image_raw`, `camera_info`, `pose` | Image / CameraInfo / PoseStamped | sim renders | A8 mini RTSP → image node; pose from vehicle pose + gimbal attitude |
| `/skyscan/perception/markers` | String (JSON list: key, id, dict, pixel, corners, px_per_cell, world) | marker_detector | same node on the Jetson |
| `/skyscan/perception/zones` | String (JSON list) | zone_detector (red zones, blue exit-corridor cloth) | same node on the Jetson |
| `/skyscan/range/<name>` | Range | sim (rays, `drone.yaml → sensors.range_sensors`) | ultrasonic / lidar driver node |
| `/skyscan/phase/result`, `/skyscan/phase/start`, `/skyscan/phase/abort` | String (JSON) / Trigger / Trigger | skyscan_phases | skyscan_phases |
| `/skyscan/mission/start`, `/skyscan/mission/abort` | Trigger / Trigger | demo_mission | demo_mission |
| `/skyscan/sim/events`, `/skyscan/sim/arena` | String (JSON, latched) | sim only (collisions, delivery score, ground-truth layout; the mission does not use the layout) | — |
| `/clock`, `/tf` (`map → base_link → gimbal_camera_optical`) | | sim | MAVROS / your TF nodes |

The world frame is `map` with ENU axes: x east (towards the field), y north, z up. The origin
is the take-off pad centre on the ground, the same as ArduPilot's local origin at arming.
The z of the pose is the height of `base_link`; it reads about 0.23 m when sitting on
the skids.

### 3.7 Mission side

* **`vehicle_interface.Vehicle`**: blocking helpers (`arm`, `takeoff`, `goto`, `follow_path`, `land`,
  `gimbal`, `winch_length`, `release_payload`). `goto(..., speed=1.5)` moves a *carrot*
  setpoint along the straight segment at that speed, so the drone tracks the line instead
  of cutting corners. ArduPilot does the same internally in AUTO; it is essential in the
  corridor.
* **`marker_detector`** (`aruco.py`): OpenCV ArUco detection on every frame (new and old OpenCV API,
  so it runs on the laptop's 5.x and the Jetson's 4.5 / 4.8). Accuracy settings (parameters):
  `dictionaries` (default `4X4_50`: fewest cells, so it reads from farthest), `error_correction`
  (0.0: only perfect bit patterns), `min_px_per_cell` (3), `valid_ids` (only the ids on the field).
  `tools/aruco_bench` measured how far each dictionary / size reads and that none of these settings
  gives wrong patterns. Then it casts a ray through the marker centre pixel and intersects it with
  the ground to get map x, y. Image
  and camera pose are paired by timestamp with `message_filters.ApproximateTimeSynchronizer`,
  and decoding runs in a worker thread on the newest pair. Both matter: without them the
  estimate was 3.8 m off at 4 m/s.
* **Matching** (`marker_match.py`, `mission.yaml → markers`): a pattern is a key `"<dictionary>:<id>"`.
  Target A's pattern is the key most reads agree on (at least `min_agreement`, 80 %). In the field,
  sightings are grouped by place (`radius` 1.5 m): a place counts once it has `confirm` (3) sightings
  and 80 % of them agree, so a single misread frame never decides anything. Before the drop the
  pattern is read again at 5 m, and the drone does not drop if it reads differently.
* **`zone_detector`**: HSV thresholds for red (no-fly zones) and blue (exit-corridor cloth), a
  morphological opening to drop marker cells and specks, then each blob outline is projected to the
  ground like the marker centres. Tune the thresholds (`colors_json` parameter) on real footage.
* **`search.py`** (no ROS): `DeliveryZone` (geofence from 4 corners, `frame: local` metres or
  `frame: gps` lat/lon + `origin_gps`), lawn-mower lanes from a chosen corner parallel to its
  longer edge, and `RedMap`, an occupancy grid of the red seen so far, inflated by `red_zone.buffer`.
* **Search speed**: cruise `search.speed` (4 m/s, the ArduPilot `WPNAV_SPEED` cap), slowing to
  `marker_slow_speed` while a marker seen in the last 0.5 s is not decided yet (fewer than `confirm`
  agreeing sightings), so it gets more frames. Decided markers never slow it down again. The carrot runs at most `max_lead` ahead of the drone, so slow-downs and
  stops take effect at once.
* **Lane spacing** (`search.readable_fraction`, `lane_overlap`): from camera_info, search altitude and
  camera pitch, the strip across the lane in which a marker can be read. Lanes are spaced to it with
  overlap, and the edge lanes sit half a strip inside the fence. Measure `readable_fraction` on the
  real GoPro.
* **Search with red zones** (`mission.yaml → delivery_zone, search, red_zone`): lanes are flown
  facing the direction of travel with the camera tilted forward (`camera_pitch`). If buffered red
  shows up within `lookahead` ahead, the drone stops (reversing if it is already too close). The
  first time a lane meets a red zone, the drone **circles it** at `buffer + ring_offset`, turning back
  where the ring would leave the geofence. That maps the whole zone and covers the strip beside it
  that cut lanes would miss. Lanes then stop at the zone, the parts beyond it are queued and swept
  once a full lane has passed it, and moves between lanes go round known red (direct, an L, or via
  the geofence corners). Coverage can be measured with `tools/coverage/` (see its README); further
  planned improvements are in [coverage_plans.md](coverage_plans.md).
* **Locating the target before the drop** (`delivery.refine_pitch`, default = the search tilt):
  the drone hovers `alt / tan(tilt)` behind the marker, facing it, so the marker is at the image centre,
  re-reads its pattern and averages the projected positions, and only then moves straight over it to
  lower (with a straight-down camera the hover point is right above the marker). If the hover point would be in a
  red buffer it looks from another side. The touchdown timeout runs on ROS time, so a slow sim does
  not cut it short. (The sim's camera images no longer show MuJoCo's rangefinder ray: drawn from the
  drone to the ground, it crossed any marker right below a straight-down camera and stopped it reading.)
* **Detector CPU**: both detectors call `cv2.setNumThreads(cv_threads)` (default 1). OpenCV's thread
  pool gives no speed-up at 1280×720 / 10 Hz but kept every core busy (about 200 % per detector)
  and starved the sim; on the Jetson it would starve the flight stack.
* **No forward corridor** (removed 2026-10-30): after Target A the drone climbs to the search
  height and flies straight to the delivery zone. The QR + entry-corridor version is commit `c84efaa`;
  [restore_qr_version.md](restore_qr_version.md) has a prompt to bring it back.
* **Exit corridor** (`mission.yaml → exit_corridor`): after the drop the drone climbs, turns
  towards `expected`, and looks from `standoff` m inside the field (then `sweep` offsets along the
  edge) for a blue blob whose long side matches the corridor width. Its pose gives the mouth and
  heading.
* **Blue banner while entering** (`exit_corridor.banner`): a blue banner hangs across the mouth with
  its top at the wall top. The drone comes down to `corridor_alt` `look_dist` (4 m) in front of the
  mouth, looks level, and `zone_detector` reports the banner as directions from the camera (it is above
  the horizon, so it cannot be put on the ground). Its left and right edges and its known width give the
  distance to it and where its middle is across the axis, so the mouth is placed from the banner. If it
  is not seen (fewer than `min_sightings`), the cloth's estimate is used. It needs a camera that can look
  level: the sim's gimbal can, but the real drone's fixed down camera cannot (set `enabled: false`
  there, or fit a forward camera).
* **Inside a corridor** (`corridor_nav.py`, `mission.yaml → corridor_nav, range_sensors`): no
  ground truth. Width and length come from the rules (`exit_corridor → width, length`),
  everything else from the three range sensors (`/skyscan/range/us_front|left|right`). Every
  reading is ray-cast into an occupancy grid (0.1 m cells, log-odds) in the corridor frame. A cell is
  free only once a ray has passed through it, so unseen space counts as blocked. The planner picks a
  lane (sidestep, then straight on, at most `step` m) whose leading half-disc of `drone_radius +
  clearance` stays in free cells, preferring progress, then distance from anything mapped. When the
  way ahead is not fully known the drone hovers and swings its yaw ±`sweep`°: the front ray fans out
  ahead and the side rays cover the sides and behind. Moves stop the moment a new reading closes the
  way, then it replans. If it finds no way through after `max_tries` sweeps (or `timeout`), it climbs
  to `climb_alt` and flies over the corridor as a last resort. Roll and pitch are ignored and so is
  the ~15° ultrasonic cone (a reading is treated as one ray), so give `clearance` some margin on the
  real drone.
* **`demo_mission`**: the 6-step script in the table in §1. Read it as a *baseline*: it is linear,
  with timeouts, and has no recovery behaviours.

---

## 4. How this is normally done (and where this workspace sits)

### 4.1 Typical architecture for an ArduPilot drone with a companion computer

```
          ┌──────────────── Jetson Orin Nano (Ubuntu 22.04 / JetPack 6, ROS 2 Humble) ─────────────┐
camera ──►│ image node ─► perception (markers, obstacles) ─► mission state machine ─► MAVROS ──serial/UDP──┼─► Cube Orange+ (ArduPilot)
gimbal ◄──│ SIYI driver ◄─────────────────────────────┘                    ▲                        │      EKF3, GUIDED mode,
winch  ◄──│ winch driver ◄─────────────────────────────────────────────────┘                        │      attitude/position control
          └─────────────────────────────────────────────────────────────────────────────────────────┘
```

* The **autopilot owns stability and safety**: state estimation, attitude and position
  loops, failsafes, geofence. The companion computer only sends high-level setpoints in
  **GUIDED** mode. Never put the inner loops on the Jetson.
* **MAVROS** (or `mavlink-router` + `pymavlink`/MAVSDK) bridges MAVLink to ROS. The Cube's
  TELEM2 connects to the Jetson UART (e.g. `/dev/ttyTHS1`) at 921600 baud
  (`SERIAL2_PROTOCOL=2`, `SERIAL2_BAUD=921`).
* Mission logic is normally a **state machine** (`smach`, `py_trees`/behaviour trees, or a
  hand-written one like the demo) with a timeout and a failsafe action for every state.

### 4.2 Typical simulation setups

| Approach | What runs | Pros | Cons |
|---|---|---|---|
| **ArduPilot SITL + Gazebo** (most common) | the real ArduPilot firmware compiled for Linux, Gazebo for physics/sensors | exact autopilot behaviour, parameters, modes, failsafes | heavier, slower to iterate, Gazebo setup |
| **ArduPilot SITL + any physics via the JSON backend** | real firmware ↔ UDP JSON ↔ your simulator (here: MuJoCo) | real firmware *and* this MuJoCo world | needs a small bridge (see §6) |
| **Stand-in controller in the sim** (this workspace now) | simplified GUIDED-mode controller inside the sim | fast, simple, no firmware build, faster than real time possible | tuning and corner cases differ from ArduPilot |
| HITL | real Cube in the loop, sim provides sensors | catches hardware/IO issues | needs the hardware on the bench |

This workspace uses the second row: **ArduPilot SITL with MuJoCo through the JSON backend**.
That gives the real firmware plus a fast, scriptable physics world with the exact arena.
The stand-in controller remains as a fast fallback. Mission code is the same for both, and
also for the real drone.

### 4.3 Usual sim-to-real practice

1. Develop mission and perception against the sim. Use `ros2 bag record` for every run and
   replay bags to debug (the bugs in §7 were all found this way).
2. Run the same nodes against **ArduPilot SITL** to catch autopilot-behaviour differences.
3. **Bench test** on the Jetson with props off: MAVROS connected, arming checks, gimbal and
   winch drivers.
4. **Tethered or low-altitude field tests**, one mission phase at a time, with a pilot on RC
   who can take over (mode switch to LOITER/STABILIZE).
5. Turn on sensor noise in `sim.yaml → noise`, and wind/gusts in `physics`, to check the
   mission still works when it is not perfect.

---

### 4.4 Phased testing (`src/skyscan_phases`)

Field testing goes one capability at a time: preflight, hover, box, marker read, marker locate,
obstacle stop, winch, corridor, then the full mission. Each phase climbs the same ladder
(sim → SITL → bench → field with pilot take-off → field with auto take-off) and has a numeric
pass gate. Fixes for failures go into the main packages, not the phase code. See
[src/skyscan_phases/README.md](../src/skyscan_phases/README.md).
`Vehicle.abort(reason, land=True)` is the shared abort path: it stops all setpoints, makes `goto()`
return False and lands. With `land=False` it only stops the setpoints, for when the pilot has taken over.
The full mission has the same safety as the phase runner (`mission.yaml → safety.<target>`): a start
gate (auto take-off after `/skyscan/mission/start` unless `autostart`, or pilot take-off + GUIDED),
a watchdog (altitude, distance from take-off, duration, pose age → LAND; leaving GUIDED in pilot mode
stops it) and `/skyscan/mission/abort`. `demo_mission target:=drone` also merges
`mission.yaml → overrides.drone` (fixed straight-down camera, no banner look).

---

## 5. Editing / extending

| I want to… | Edit |
|---|---|
| Move a marker, change its pattern (`id`, `dictionary`) or size, resize the red zone | `src/skyscan_sim/config/arena.yaml` |
| Delivery-zone geofence corners (map metres or GPS), search lanes, red-zone buffer, exit search | `src/skyscan_mission/config/mission.yaml` (keep `delivery_zone` matching the `field` zone in the sim) |
| Change corridor size, add or move obstacles | the `corridor` objects in `arena.yaml` (`obstacles: along / side / depth / thickness / height`, `arch: end / height`) |
| Add poles, boxes, extra zones | add `type: box / cylinder / zone / aruco` entries to `arena.yaml` |
| Add a new object *type* | write `_build_<type>()` in `world_builder.py` and add it to `BUILDERS` |
| Change frame dimensions, masses, motors, props | `src/skyscan_sim/config/drone.yaml` |
| Payload mass / size, line length, winch speed | `drone.yaml → winch` |
| Camera resolution / FOV / rate | `drone.yaml → gimbal.camera` |
| Wind, noise, physics rate, controller gains & speed limits | `src/skyscan_sim/config/sim.yaml` |
| Mission altitudes, speeds, search pattern | `src/skyscan_mission/config/mission.yaml` |

With `--symlink-install`, YAML and Python edits apply on the next launch with no rebuild. Rebuild only after
adding new files.

After changes, run the tests: `cd src/skyscan_sim && python3 -m pytest test/`.

---

## 6. Next steps (recommended order)

1. **Weigh and measure the real parts** and update `drone.yaml` (mass, battery, heights, thrust
   from the motor datasheet / thrust stand).
2. **Hardware driver nodes** on the Jetson implementing the same topics:
   * `siyi_gimbal_driver`: subscribes to `/skyscan/gimbal/cmd` and talks to the A8 mini over the SIYI SDK (UDP,
     default camera IP 192.168.144.25, port 37260). Also publishes the gimbal attitude.
     Check the details against the SIYI manual.
   * `camera node`: reads the A8 mini RTSP stream (`rtsp://192.168.144.25:8554/main.264`)
     with GStreamer and hardware decode (`nvv4l2decoder`), and publishes `/skyscan/camera/image_raw`.
     Calibrate it (`ros2 run camera_calibration cameracalibrator`) and publish real `camera_info`.
   * `camera pose node`: vehicle pose ⊕ mount offset ⊕ gimbal attitude → `/skyscan/camera/pose`.
   * `winch_driver`: `/skyscan/winch/cmd_length` → servo or motor (encoder for length); detect
     touchdown from line slack or motor current instead of the sim's `payload_on_ground`.
3. **Install MAVROS** (`sudo apt install ros-humble-mavros ros-humble-mavros-extras` +
   `install_geographiclib_datasets.sh`) if you prefer it to `skyscan_mavlink`. Point it at SITL
   (`fcu_url:=tcp://127.0.0.1:5760`) or the Cube, and run the mission with `backend: mavros`.
4. **Tune with SITL, then on the real airframe**: copy `skyscan_copter.parm` to the Cube, run
   AUTOTUNE, and copy the tuned `ATC_*` gains back into the `.parm` file so SITL flies like the real drone.
   Once the real drone is weighed and thrust-tested, update `drone.yaml`'s `max_thrust` and masses.
5. **Corridor sensing on the real drone**: the corridor is mapped from the three range sensors
   (see §3.7). Check them against the white walls and the sponsor boards with props spinning, and
   consider a wider-cone or multi-zone sensor (or a forward depth camera) if single rays miss edges.
6. **Mission robustness**: a behaviour tree or state machine with retries (target not found → widen
   the search or lower the altitude), red-zone avoidance in the search path if it turns out
   to be a no-fly zone, a battery and time budget, and RC-override handling.
7. **CI**: run `pytest` plus a headless `demo.launch.py` and check the delivery and collision events.

---

## 7. Gotchas found while building this (worth knowing)

* **rclpy `Image.data` is extremely slow if you assign `bytes` or a list.** It validates every element
  in Python, about 2 s per 720p frame. Assign `array.array('B', img.tobytes())`. This took the
  sim from 0.19× to 1.0× real time.
* **Time-sync images with poses.** Pairing an image with the *latest* pose instead of the pose
  *at the image timestamp* gave a 3.8 m position error at 4 m/s. On the real drone, timestamp
  the frames as early as possible and use the same sync approach.
* **Yaw steps:** command large yaw changes gradually (ArduPilot does this for you with
  `ATC_SLEW_YAW`, but your own setpoints should not jump 180° either).
* **Corridor flying:** use speed-limited line following (`goto(..., speed=...)`), not waypoint
  jumps with a loose arrival tolerance, or the drone cuts corners into obstacles.
* **Rendering on this laptop** runs on the Intel iGPU (Mesa EGL, about 20 ms per 1280×720 frame). The
  NVIDIA EGL device is not available here, which is fine at 10 Hz. Lower the camera resolution in
  `drone.yaml` if needed.
* The **Wayland GLFW warning** (“platform does not provide the window position”) is harmless.
* **XML comments may not contain `--`.** A `package.xml` comment with `pip install --user`
  made colcon silently treat the package as plain Python, so `ros2` could not find it.
* **Stale processes.** If a launch is killed uncleanly, `sim_node` can keep UDP 9002 and
  `arducopter` can keep TCP 5760. The next launch then fails or talks to the old instance.
  Check with `pgrep -af "arducopter|sim_node|mavlink_bridge"` and kill leftovers.
* **Real Cube pre-arm (2026-10-26, USB, props on, no battery):** `MAV_CMD_RUN_PREARM_CHECKS`
  reports only `PreArm: RC not found`. Also seen: no GPS data (`GPS_RAW_INT.fix_type=0`), no
  compass in `SYS_STATUS` (the Cube Orange+ has no internal mag, so it comes from the GPS module),
  battery 0.00 V, EKF in constant-position mode. GUIDED needs a GPS position, so the bridge's
  arm service will wait until the GPS/compass module is detected and has a fix.
  Props cannot be removed, so no motor tests on the bench.
* **QR on the real camera (2026-10-29, before the switch to ArUco).** The Osmo Action 4 is a UVC webcam on `/dev/video0`
  (1920x1080 MJPG, ~25 fps). `ros2 run skyscan_mission uvc_camera` publishes it to
  `/skyscan/camera/image_raw` (no camera_info until it is calibrated). `qr_detector` now takes
  `decoder:=zbar|opencv` (default zbar: `pip install --user pyzbar`, needs `libzbar0`) and
  `use_pose:=false` to decode without `/skyscan/camera/pose` (nothing publishes that on the drone yet;
  with the default `use_pose:=true` it decodes nothing). On the Jetson, zbar takes ~100 ms per
  1080p frame and OpenCV's QRCodeDetector ~230 ms. Bench: both read a flat code (~17 px/module).
  Neither reads a creased, sagging paper print, so mount test codes flat on board.
* **Red zone / no-fly zones (2026-10-29).** `mission.yaml → no_fly` (rectangles: center, size, yaw)
  grown by `no_fly_margin` (2 m). `skyscan_mission/no_fly.py` cuts every search lane at the grown
  zone and joins the pieces along its edges; every other move in the mission goes through
  `DemoMission._goto`, which detours the same way. A target inside the grown zone is not delivered to.
  `test/test_no_fly.py` checks ≥ 2 m clearance for 40×30 and 40×40 fields, 4/5/8 m lanes and all
  target → exit transits. The sim's zone is copied from arena.yaml; on the field, measure it.
  ArduPilot can also enforce it: upload it as an exclusion fence polygon (`FENCE_TYPE` with polygon).
* **Straight-down camera pose.** `ros2 run skyscan_mission camera_pose` turns
  `/mavros/local_position/pose` into `/skyscan/camera/pose` (params `offset`, `image_top_yaw_deg`;
  default: image top = drone nose). marker_detector undistorts with camera_info (plumb_bob or
  equidistant). `uvc_camera calibration_file:=...` publishes camera_info; without a calibration,
  markers are read but get no ground position and the search cannot match them.
  With a straight-down camera, 8 m lane spacing leaves T1/T2 ~6 m from the nearest lane: use ~5 m.
* **SITL start-up takes ~45 s** before arming is possible: EKF alignment, GPS lock, then
  "EKF3 IMU0 is using GPS". The bridge's arm service waits for it (up to 120 s).
* The **yellow line** under the drone in the viewer is the rangefinder ray (MuJoCo visualisation).
  The white line is the winch rope.

---

## 8. Assumptions about the arena (Figure 3) – check on event day

Given by the organisers: ArUco markers (Target A, and a different pattern on each delivery marker);
one corridor, the exit corridor: 22 ft (6.71 m) long, 11.5 ft (3.505 m) between walls, 8 ft
(2.44 m) walls with an open top, a 1.5 ft (0.46 m) arch board across its mouth (assumed hung
at the wall top: 6.5 ft / 1.98 m clear below it); 3 exit-corridor obstacles, standing boards
3.5 × 6 ft (1.07 × 1.83 m); red zone 10 × 10 ft (3.05 m), #FF0000 with a 1-inch white border;
field 40 × 30 m; payload lowered from 5 m. **Everything else was scaled off the picture or assumed:**

| Object | Centre (x, y) m | Size |
|---|---|---|
| Take-off/landing zone | (0, 0) | 3 × 8 m |
| Target A ArUco marker | (3.2, 0) | 1.0 m black square (ASSUMED), `4X4_50` id 23 (= T4) |
| Exit corridor (return) | x 8.79 → 15.5, y = −2.5 | 6.71 × 3.505 × 2.44 m, solid white walls, open top, no coloured floor, blue cloth 1 m deep and the blue banner (arch board) across its east (field-side) mouth, 3 boards (1.07 m across, 1.83 m tall, 5 cm thick) against alternate walls at 1.5 m (south), 3.35 m (north), 5.2 m (south) from the west end (placement assumed) |
| Field | (35.5, 0) | 40 × 30 m |
| Red zone | (42.9, 2.4) | 3.048 × 3.048 m (10 ft), 1-inch white border |
| ArUco markers T1…T5 | (22.2, 10.6), (48.8, 11.0), (23.0, −3.2), (32.6, −11.1), (43.4, −7.9) | 1.0 m (ASSUMED), `4X4_50` ids 3, 11, 17, 23, 42 |

Marker size, dictionary and ids are placeholders until the organisers publish them. Change them in
`arena.yaml` (`defaults.aruco_size / aruco_dictionary`, per-marker `id`), in `marker_detector`'s
parameters (`dictionaries`, `valid_ids`) and in `mission.yaml → scan.fallback_key`. Re-run
`tools/aruco_bench` for the real size.
