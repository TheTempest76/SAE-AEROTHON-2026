# skyscan_phases – phased testing

Build up to the full Mission 2 one capability at a time. Each phase is a small test with a
safety envelope and a **numeric pass gate**. It runs unchanged against the stand-in sim,
ArduPilot SITL and the real drone.

```bash
# laptop: vehicle side first (sim.launch.py = stand-in, sitl.launch.py = real ArduCopter firmware)
ros2 launch skyscan_sim sitl.launch.py headless:=true
ros2 launch skyscan_phases phase.launch.py phase:=p1_hover                 # target:=sim

# Jetson: bring-up running (ros2 launch skyscan_mission drone.launch.py, see JETSON_SETUP.md), then
ros2 launch skyscan_phases phase.launch.py phase:=p1_hover target:=drone record:=true
```

Each run prints `[ok]` or `[FAILED]` per check and a final `PASS` / `FAIL` / `ABORT`, and writes
`~/skyscan_test_logs/<time>_<phase>_<target>.json` (plus a bag with `record:=true`).
Add a row to [TEST_LOG.md](TEST_LOG.md) for every real-drone run.

---

## 1. The rule: fixes go into the main workspace

Phase code is deliberately thin. It only sequences `Vehicle` calls and measures. When a phase fails:

1. **Record it** in TEST_LOG.md: the result JSON, the bag, what you saw, wind, battery.
2. **Find the cause** by replaying the bag (`ros2 bag play`, plus `rviz2` / `plotjuggler`).
3. **Fix it where it lives**, never with a workaround in `skyscan_phases`:

   | Cause | Fix in |
   |---|---|
   | Flight helpers, goto, abort, setpoint handling | `skyscan_mission/vehicle_interface.py` |
   | Marker read or projection | `skyscan_mission/marker_detector.py`, `aruco.py` (settings: `tools/aruco_bench`) |
   | Mission logic or parameters (altitudes, speeds) | `skyscan_mission/demo_mission.py`, `config/mission.yaml` |
   | MAVLink, modes, take-off, frames | `skyscan_mavlink/bridge.py` |
   | Tuning, failsafes, sensors on the Cube | `skyscan_sim/config/sitl/skyscan_copter.parm` (and the real Cube) |
   | Camera, gimbal, winch, range sensors | `skyscan_drivers/` |
   | Real masses, thrust, sensor positions (so the sim matches the drone) | `skyscan_sim/config/drone.yaml` |

4. **Reproduce it in the sim** if possible, and add a regression test (`skyscan_sim/test/`).
5. **Re-run** the failed phase in the sim, then all earlier phases in the sim (a fix can break
   something else), and only then on the drone.
6. Update `notes/README.md` if behaviour changed. Commit with the phase name and the log row,
   e.g. `fix(bridge): yaw sign in velocity setpoints (p5_obstacle_stop, log #7)`.

Thresholds in `config/phases.yaml` may be tightened freely. Loosen one only with a written reason
in TEST_LOG.md.

---

## 2. The ladder: every phase climbs it

```
 SIM (stand-in)  →  SITL  →  BENCH (props off)  →  FIELD, pilot take-off  →  FIELD, auto take-off
 seconds, CI        real ArduPilot    real Jetson/Cube/     pilot flies up, flips     the Jetson arms
                    behaviour         drivers, no thrust    to GUIDED, test runs      and takes off
```

* **Pass gate:** 3 consecutive PASSes on a rung before moving up. On the drone, also before
  starting the next phase.
* **A failure on a higher rung sends the fix down the ladder** (sim first), then back up.
* **`takeoff: pilot`** is the default on the drone. The pilot takes off in LOITER, climbs above
  1 m and switches to GUIDED, which starts the test. Switching out of GUIDED stops the test
  and leaves the pilot in control (no LAND command is sent). Move to `takeoff:=auto` only
  once p1 passes in pilot mode.
* The watchdog lands the drone on an altitude, radius or time breach, or a pose dropout
  (`safety:` in phases.yaml). Use ArduPilot's own geofence as well (see stage 0).

---

## 3. The phases

Positions in phases.yaml are relative to the take-off point and heading (x forward, y left). On the
field, point the drone at the test area and measure distances with a tape.

| # | Phase | What it proves | Pass gate (default) | Before flying it |
|---|---|---|---|---|
| 0 | *(manual, no code)* | The airframe is RTF | see stage 0 below | – |
| p0 | `p0_preflight` | Pose, FC state, EKF, camera and range sensors alive; gimbal moves | all topics alive | props off, every power-up |
| p1 | `p1_hover` | GUIDED position hold from the Jetson | drift ≤ 0.5 m, alt error ≤ 0.3 m over 20 s | pilot mode first, then `takeoff:=auto` |
| p2 | `p2_box` | Line following with the carrot (what the corridor needs) | cross-track ≤ 0.4 m | – |
| p3 | `p3_marker_read` | ArUco **understanding**: read the marker, and read it right | read in ≥ 50 % of frames; with `expect_key` set, **no wrong-pattern reads** | bench first: `fly:=false` in phases.yaml, hand-held over a printed marker; then raise `alt` towards the 6 m search height |
| p3b | `p3b_marker_fetch` | Hover, fly straight ahead until a marker is read, send its pattern to the laptop (`/skyscan/phase/marker`, bench console pop-up), fly back | a marker is read | marker flat on the ground 3–6 m ahead of take-off; see JETSON_SETUP.md |
| p4 | `p4_marker_locate` | ArUco **locating**: map position of the marker | ≤ 0.5 m from the taped position, seen from all 4 viewpoints | needs camera calibration + camera pose node |
| p5 | `p5_obstacle_stop` | Range sensors see an obstacle and the drone stops in time | stops on the sensor, never closer than 1.0 m | walk the drone at a wall by hand, watch `/skyscan/range/*` |
| p6 | `p6_winch` | Lower, detect touchdown, release, reel in | all steps happen | bench first (`fly: false`, drone on a stand) |
| p7 | `p7_corridor` | Low, slow flight through a corridor with obstacles | cross-track ≤ 0.5 m, (sim) no contact | build a mock corridor with poles + tape |
| p8 | full mission (`demo_mission`) | Everything chained | mission completes | only after p1–p7 pass on the drone |

Why this order (it differs slightly from "take-off → locate → understand → obstacles"):

* **Read (p3) before locate (p4).** Locating needs decoding plus an accurate camera pose
  (calibration, gimbal angle, timing). Testing decode alone first tells you which part failed.
* **p2 before anything else that moves.** The corridor and the search both depend on accurate
  line tracking. A tuning problem shows up here cheaply, at 2 m in open space.
* **The winch (p6) can be bench-tested at any time**, in parallel with the flight phases.
* **Obstacles (p5) are a sensor problem first.** See the notes on ultrasonic sensors below.

### Stage 0 – manual RTF checklist (before p1, with QGroundControl)

Accel, compass and radio calibration · ESC calibration · motor order and direction test (QGC
motor test) · STABILIZE → ALT_HOLD → LOITER hovers · check vibration in the logs (VIBE < 30) ·
AUTOTUNE, then copy the `ATC_*` gains into `skyscan_copter.parm` · failsafes: RC loss
(`FS_THR_ENABLE`), battery (`BATT_FS_*`), EKF · **geofence** (`FENCE_ENABLE=1`, `FENCE_ALT_MAX`,
`FENCE_RADIUS` just above the phases.yaml limits) · a flight-mode switch on the RC with
LOITER and GUIDED, and the pilot practising the switch.

### Notes on ultrasonic obstacle sensing (p5)

* Ultrasonic sensors (HC-SR04 class) have a ~15° cone and about 4 m of range. Prop wash and
  motor noise cause false readings. The corridor walls are solid white boards and the obstacles
  standing sponsor boards, so both should echo. Test each sensor with props spinning
  (drone tied down) before trusting it.
* A 1D lidar (TF-Luna / TFmini-S, VL53L1X for short range) is usually more reliable for this.
  The topic contract is the same either way: `sensor_msgs/Range` on `/skyscan/range/<name>`.
* **Safety net in ArduPilot:** connect the sensors to the Cube as rangefinders with orientations
  (`RNGFNDx_TYPE`, `RNGFNDx_ORIENT`), set `PRX1_TYPE=4` (rangefinder proximity) and `AVOID_ENABLE`.
  ArduPilot then brakes before obstacles even if the Jetson crashes, and also when the pilot is
  flying LOITER. Check which modes simple avoidance covers in Copter 4.7. The Jetson still reads
  the distances (DISTANCE_SENSOR over MAVLink) for planning.
* The sim models these as single rays (`drone.yaml → sensors.range_sensors`): a geometry check
  only, with no cone or noise. Set `sim.yaml → noise.range` for a rough noise test.

---

## 4. Adding a phase

1. Write `def pN_name(r, p)` in `skyscan_phases/phases.py`, using `r.takeoff`, `r.goto(dx, dy, alt)`,
   `r.hold`, `r.sleep`, `r.wait`, `r.range(topic)`, `r.markers_since(t)` and `r.trail_since(t)`.
   Decide the result only through `r.expect(name, ok, value)`.
2. Register it in `PHASES` with whether it flies.
3. Add its parameters (including the pass thresholds) to `config/phases.yaml`, with drone overrides.
4. Add a row to the table above. Run it in the sim until it passes 3 times.
