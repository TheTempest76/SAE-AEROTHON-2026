# Jetson setup, flying it, and the marker fetch test

How to get this workspace onto the Jetson Orin Nano and wire and set up the drone (Cube Orange+ on USB,
DJI Osmo Pro fixed, looking straight down) so it can fly from the Jetson. Then fly the phase tests in order,
starting with `p3b_marker_fetch`: take off, hover, fly straight ahead to an ArUco marker, read its
pattern, send it to the laptop, fly back.

The laptop and the Jetson must be on the same network. ROS 2 topics then reach the laptop
directly, and the bench console (a web page served by the Jetson) shows everything in a browser.
How the whole thing works on the field (map frame, geofence, every way to abort) is in
[notes/field_operations.md](notes/field_operations.md). Read it before the first flight.

**Contents:** 1 Jetson software · 2 Wiring and power · 3 Cube (ArduPilot) set-up · 4 Camera
calibration · 5 Network · 6 Before every flight · 7 The marker fetch test · 8 Flying the phases in
order · 9 Not on the real drone yet · 10 Try it in the simulator · 11 Troubleshooting ·
**12 mission.yaml for the real-life test** · 13 Taking pictures from the console

---

## 1. One-time software setup on the Jetson

Assumes JetPack 6 (Ubuntu 22.04) with ROS 2 Humble installed in `/opt/ros/humble`.

```bash
# system packages (skip any that are already installed)
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-opencv python3-numpy python3-yaml \
                    python3-pip v4l-utils git ros-humble-camera-calibration
pip install --user pymavlink

# serial port and camera access for your user (log out and back in afterwards)
sudo usermod -aG dialout,video $USER

# the code
git clone -b main https://github.com/TheTempest76/SAE-AEROTHON-2026.git ~/skyscan_ws
cd ~/skyscan_ws
source /opt/ros/humble/setup.bash
# the simulator (MuJoCo) is not needed on the drone: build only these three
colcon build --symlink-install --packages-select skyscan_mavlink skyscan_mission skyscan_phases
echo 'source /opt/ros/humble/setup.bash && source ~/skyscan_ws/install/setup.bash' >> ~/.bashrc
```

If `~/skyscan_ws` already exists from an earlier clone, update it instead (a rebuild is needed when
new Python files or executables appear, e.g. `marker_detector`):

```bash
cd ~/skyscan_ws && git fetch origin && git checkout main && git pull
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select skyscan_mavlink skyscan_mission skyscan_phases
```

Check OpenCV has ArUco (the marker detector needs it; JetPack 6's OpenCV 4.8 and Ubuntu's
python3-opencv 4.5 both do, through different APIs, and the code handles both):

```bash
python3 -c "import cv2; print(cv2.__version__, hasattr(cv2, 'aruco'))"     # must print True
```

If it prints `False`, install the contrib build for your user only, so the system OpenCV stays as it is:
`pip install --user opencv-contrib-python-headless`.

Optional but recommended for the field: set the Jetson to its maximum power mode, so the detectors
keep up, and check it is not throttling:

```bash
sudo nvpmodel -q                 # current mode; `sudo nvpmodel -m 0` = maximum on the Orin Nano
sudo jetson_clocks               # pin clocks for this boot
tegrastats                       # CPU/GPU load and temperature while the bring-up runs (Ctrl-C)
```

---

## 2. Wiring and power

| Link | How | Notes |
|---|---|---|
| Cube ↔ Jetson (MAVLink) | **USB** (Cube's micro-USB / USB-C to a Jetson USB port) | Simplest. Shows up as `/dev/serial/by-id/usb-CubePilot_CubeOrange+_...-if00`. The default in `drone.launch.py` |
| *or* Cube TELEM2 ↔ Jetson UART | TX→RX, RX→TX, GND (3.3 V logic on both) | `connection:=/dev/ttyTHS1 baud:=921600`, plus the `SERIAL2_*` params in section 3 |
| Camera → Jetson | DJI Osmo Pro in **webcam (UVC) mode** on USB | `/dev/video0` usually (`v4l2-ctl --list-devices`) |
| Jetson power | Its own regulator from the flight battery | Never from the Cube's servo rail. The dev kit runs from the 19 V adapter it ships with; check your carrier board's input range, and size the regulator for ~25 W |
| RC receiver → Cube | RCIN | The pilot's link, needed for the mode switch and emergency stop (section 3) |
| GPS/compass → Cube | GPS1 port | The Cube Orange+ has **no internal compass**: without the GPS module there is no heading, no GUIDED, no arming |

Mount the camera rigidly, pointing straight down, image top towards the nose (otherwise set
`image_top_yaw` in `drone.launch.py`, see section 4). Measure where the lens sits from the drone's
centre (forward, left, up, in metres) for `camera_offset`. Keep USB cables away from the GPS mast: USB 3
noise degrades GPS reception.

---

## 3. Cube (ArduPilot) set-up for flying from the Jetson

Do the usual ArduCopter commissioning in **QGroundControl** first: frame, accelerometer, compass,
radio and ESC calibration, motor order and direction test, then manual hovers in STABILIZE → ALT_HOLD →
LOITER, then AUTOTUNE. That is "Stage 0" in `src/skyscan_phases/README.md`. Then set these.

**Start from the SITL file.** `src/skyscan_sim/config/sitl/skyscan_copter.parm` has the frame, motor
and navigation values the sim flies with (load it in QGC → Parameters → Tools → Load from file, then
re-tune). The ones the Jetson code depends on:

| Parameter | Value | Why |
|---|---|---|
| `WPNAV_SPEED` / `_UP` / `_DN` / `WPNAV_ACCEL` | 400 / 200 / 120 / 250 | GUIDED position targets are flown at these limits. The search's 4 m/s needs `WPNAV_SPEED 400` |
| `SERIAL2_PROTOCOL`, `SERIAL2_BAUD` | 2 (MAVLink 2), 921 | only if the Jetson is on TELEM2 instead of USB |
| `FS_GCS_ENABLE` | 0 | the Jetson bridge is not a GCS. Turn it on only if you fly with a reliable QGC telemetry link and want link-loss failsafe |

**Flight modes on the RC** (`FLTMODE_CH`, usually channel 5, and `FLTMODE1..6`): at least
**LOITER (5)**, **GUIDED (4)** and **LAND (9)** reachable on one switch. LOITER is how the pilot takes
over, and GUIDED is how they hand control to the Jetson. Practise the flip before flying a test.

**Safety parameters** (the Cube does these even if the Jetson hangs):

| Parameter | Suggested | What it does |
|---|---|---|
| `FS_THR_ENABLE` | 1 (RTL) or 3 (LAND) | RC signal lost |
| `BATT_MONITOR`, `BATT_LOW_VOLT`, `BATT_CRT_VOLT` | your power module, e.g. 3.5 / 3.3 V per cell | battery failsafe thresholds |
| `BATT_FS_LOW_ACT`, `BATT_FS_CRT_ACT` | 2 (RTL), 1 (LAND) | battery failsafe actions |
| `FS_EKF_ACTION` | 1 (LAND) | position estimate goes bad |
| `FENCE_ENABLE`, `FENCE_TYPE` | 1, 7 (max alt + circle + polygon) | the Cube's own fence |
| `FENCE_ALT_MAX`, `FENCE_RADIUS` | e.g. 10 m, just above the phase limits | for phases: just above `phases.yaml → safety.drone` (6 m, 15 m) |
| `FENCE_ACTION` | 1 (RTL, or LAND if it can't) | what a fence breach does |
| `RCx_OPTION` | 31 on a spare switch | **motor emergency stop**: the drone falls, so it's for "about to hit someone" only |
| `ARMING_CHECK` | 1 (all) | leave the pre-arm checks on |

For the full mission, also draw a polygon fence around the whole arena in QGC → Plan → GeoFence
(see `notes/field_operations.md` §3).

**Downward rangefinder (if fitted, e.g. TFmini on a serial port):** `SERIALx_PROTOCOL 9`,
`RNGFND1_TYPE` for the sensor (20 = Benewake serial), `RNGFND1_ORIENT 25` (down), `RNGFND1_MIN` /
`_MAX`. The bridge republishes it on `/mavros/rangefinder/rangefinder`.

**The map origin.** ArduPilot's local frame starts where the EKF got its origin, normally where the
drone first had a GPS fix. Power the drone up **on the take-off pad** and don't carry it around
afterwards. Phase tests don't mind (they work relative to the take-off point), but the full mission
does.

---

## 4. Camera calibration

Without `camera_info`, markers are read but get no ground position: fine for `p3` / `p3b`, required
for `p4`, the search and the full mission.

1. Print a chessboard (e.g. 9 × 7 squares = 8 × 6 inner corners), glue it flat on a board, and measure
   one square.
2. Run the camera alone and the calibrator (with a screen on the Jetson, or over `ssh -X`):

   ```bash
   ros2 run skyscan_mission uvc_camera                     # terminal 1
   ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
       --ros-args -r image:=/skyscan/camera/image_raw -p camera:=/skyscan/camera   # terminal 2 (square in m)
   ```

3. Move the board around the whole image: near and far, tilted, in the corners. When **CALIBRATE**
   lights up, press it, then **SAVE**. That writes `/tmp/calibrationdata.tar.gz`. Extract `ost.yaml`
   from it to e.g. `~/osmo.yaml`.
4. Use it: `ros2 launch skyscan_mission drone.launch.py camera_calibration:=$HOME/osmo.yaml`.

Use the same camera resolution and lens mode for calibration as in flight (1920×1080 by default). The
detectors undistort with the model in the file (`plumb_bob`, or `equidistant` for a fisheye
calibration). If the camera has a "linear" lens mode, it makes calibration easier.

`image_top_yaw` (in `drone.launch.py`): 0 if the top of the image points at the drone's nose, 90 if at
its left side. Check it with `p4_marker_locate`: a wrong value makes the located position swing
around the marker as the drone turns.

`camera_offset` (in `drone.launch.py`, default `[0.0, 0.0, -0.05]`): the lens position from the
drone's centre, `[forward, left, up]` in metres, e.g.
`camera_offset:="[0.08, 0.0, -0.06]"` if the Osmo hangs 8 cm ahead of the centre and 6 cm below it.

The Osmo's lens is very wide. Calibrate in the lens mode you fly with. If the image is strongly
curved at the edges, either use the camera's distortion-correction (linear) mode, or calibrate
with the fisheye model (`equidistant`).

---

## 5. Network

* Jetson and laptop on the same Wi-Fi/LAN. At the field use your own router or the laptop's hotspot,
  not the venue Wi-Fi.
* Same `ROS_DOMAIN_ID` on both (default 0; pick another number if other teams run ROS 2 on that
  network: `export ROS_DOMAIN_ID=42` in both `~/.bashrc`s).
* Test discovery: `ros2 multicast receive` on one machine and `ros2 multicast send` on the other.
  If it fails, the network blocks multicast: use the bench console page, which only needs HTTP.
* The bench console has no password: keep it on your own network.

---

## 6. Before every flight

1. Battery charged, props tight, payload on and latched, camera lens clean.
2. Drone on the pad, nose towards the test area. **Power on there** (section 3, map origin).
3. Jetson: `ros2 launch skyscan_mission drone.launch.py camera_calibration:=$HOME/osmo.yaml`. Wait for
   `heartbeat from system 1`.
4. Jetson: `python3 ~/skyscan_ws/bench_console/jetson_agent.py`. Laptop: open `http://<jetson-ip>:8765`.
5. Run **`p0_preflight`** (no arming): every dot green, `ekf_ok`, a GPS fix, camera ~25 Hz, range bars
   reacting (once sensors are fitted).
6. In QGC (or the console): mode LOITER, no pre-arm errors, fence enabled.
7. Pilot ready, the mode switch in reach, spotters clear of the area.

---

## 7. The marker fetch test (`p3b_marker_fetch`)

**Print a marker.** The detector expects the `4X4_50` dictionary by default (change it with the
`dictionaries` parameter of `marker_detector` if the organisers use another). This writes marker
id 23 with its white quiet zone, ready to print. Print it as large as you can (A3 is fine) and
glue it flat on a board, because a creased or curled print reads badly:

```bash
python3 -c "import cv2; from skyscan_mission.aruco import marker_image; cv2.imwrite('marker_23.png', marker_image('4X4_50', 23, px_per_cell=100))"
```

**Field setup.** Lay the marker flat on the ground 3–6 m straight ahead of the take-off spot. Point
the drone's nose at it before take-off. The test flies along the take-off heading for at most
`max_distance` (8 m), 3 m up, at 1 m/s.

**Jetson, terminal 1 (bring-up: bridge to the Cube, camera, camera pose):**

```bash
ros2 launch skyscan_mission drone.launch.py
# options: connection:=/dev/ttyACM0  camera_device:=/dev/video2  camera_calibration:=$HOME/osmo.yaml
```

Wait for `heartbeat from system 1` from the bridge.

**Jetson, terminal 2 (bench console agent, so the laptop browser can watch and launch):**

```bash
python3 ~/skyscan_ws/bench_console/jetson_agent.py
```

**Laptop:** open `http://<jetson-ip>:8765` (find it with `hostname -I` on the Jetson). In **Phase
test** pick `p3b_marker_fetch`, target `drone`, tick record if you want a bag, and press **Launch**.
To launch from a terminal instead (Jetson, terminal 3):

```bash
ros2 launch skyscan_phases phase.launch.py phase:=p3b_marker_fetch target:=drone record:=true
```

**Flying it.** On the drone, phases start in **pilot** take-off mode (see `phases.yaml → safety.drone`):

1. The console log says `PILOT: arm and take off in LOITER ...`.
2. The pilot arms and takes off in **LOITER**, climbs above 1 m, then switches to **GUIDED**. The
   test starts at that moment.
3. The drone climbs to 3 m, hovers 3 s, and flies straight ahead. It stops as soon as it reads a
   marker, hovers 2 s to confirm, **sends the pattern** (e.g. `4X4_50:23`), and flies back to where
   GUIDED was engaged.
4. It then holds position. The pilot switches to **LOITER** and lands.
   Switching out of GUIDED at any time stops the test and leaves the pilot in control.
   **ABORT** in the console (or the watchdog: above 6 m, more than 15 m away, or over time) lands it.

**Where the pattern shows up on the laptop:**

* the bench console: a pop-up `Marker read by the drone: ...`, and **phase marker** in the Camera card.
  The **Results** table keeps it in the run's record (`pattern`).
* any ROS 2 terminal on the laptop (same network, same `ROS_DOMAIN_ID`):
  `ros2 topic echo /skyscan/phase/marker`
* the record file on the Jetson: `~/skyscan_test_logs/<time>_p3b_marker_fetch_drone.json`

Change the numbers (height, speed, distance, `expect_key` to accept only one pattern) in
`src/skyscan_phases/config/phases.yaml → p3b_marker_fetch`, or in the console's Parameters box before
launching. To check read **accuracy** (no wrong patterns) from higher up, use `p3_marker_read` with
`expect_key` set and `alt` raised step by step towards the 6 m search height.

---

## 8. Flying the phases in order

Each phase is launched the same way as in section 7 (console: pick it, target `drone`, **Launch**;
or `ros2 launch skyscan_phases phase.launch.py phase:=<name> target:=drone record:=true`). Pass each
three times before moving on, and log every run in `src/skyscan_phases/TEST_LOG.md` (console →
Results → **Copy TEST_LOG.md row**). The pass gates and reasons are in `src/skyscan_phases/README.md`.

| Phase | Set up on the field | Watch for |
|---|---|---|
| `p0_preflight` | nothing (props can stay on, it does not arm) | all topics alive, EKF ok |
| `p1_hover` | open space | drift ≤ 0.5 m over 20 s. First in pilot mode, later `takeoff: auto` |
| `p2_box` | 3 × 3 m clear (drone override) | cross-track ≤ 0.4 m: the corridor depends on this |
| `p3_marker_read` | marker at `marker_offset` (3.2 m ahead); bench first with `fly: false` | read rate ≥ 50 %, **wrong reads 0** with `expect_key` set |
| `p3b_marker_fetch` | marker 3–6 m ahead (section 7) | pattern sent to the laptop |
| `p4_marker_locate` | marker at a taped position; needs calibration (section 4) | ≤ 0.5 m error from every viewpoint |
| `p5_obstacle_stop` | a board 5 m ahead | stops on the range sensor, never closer than 1 m. **Needs a range-sensor driver** (section 9) |
| `p6_winch` | bench first (`fly: false`, drone on a stand) | lower, touchdown, release, reel in. **Needs a winch driver** (section 9) |
| `p7_corridor` | a mock corridor (poles + tape), dimensions in `phases.yaml → overrides.drone` | cross-track ≤ 0.5 m |

Only then the full mission: set up `mission.yaml` as in section 12 and start it with
`target:=drone` (`notes/field_operations.md` §4b). It has the same start gate (pilot take-off,
GUIDED starts it), watchdog and console ABORT as the phases.

---

## 9. Not on the real drone yet

The mission and phases talk to these topics. In the sim, the simulator provides them; on the drone,
**nothing in this repo does yet**:

| Needed | Topic contract | Used by |
|---|---|---|
| Range-sensor driver (ultrasonic / 1D lidar) | `sensor_msgs/Range` on `/skyscan/range/us_front`, `us_left`, `us_right`; `inf` for no echo; mounts must match `mission.yaml → range_sensors` | exit-corridor flight, `p5`, `p0` (`range_topics`) |
| Winch driver | `/skyscan/winch/cmd_length` (Float32, m of line), `/skyscan/winch/release` (std_srvs/Trigger), `/skyscan/winch/state` (String JSON with `payload_on_ground`) | delivery, `p6` |
| Forward view for the exit banner | a camera that can look level (gimbal or second camera) | `exit_corridor.banner`. Off with the fixed down camera (`overrides.drone`, section 12) |

---

## 10. Try it in the simulator first (laptop)

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch skyscan_sim sim.launch.py                                           # terminal 1 (stand-in autopilot)
ros2 launch skyscan_phases phase.launch.py phase:=p3b_marker_fetch target:=sim  # terminal 2
ros2 topic echo /skyscan/phase/marker                                           # terminal 3: the pattern
```

Or `bench_console/run_local.sh` and open `http://localhost:8765` to launch it from the browser.
In the sim the drone takes off by itself, flies to the Target A marker 3.2 m ahead, reads
`4X4_50:23`, comes back and lands.

---

## 11. Troubleshooting

| Symptom | Check |
|---|---|
| Bridge never prints `heartbeat` | Cube powered and on USB; `ls /dev/serial/by-id/`; user in `dialout`; on TELEM2: `SERIAL2_*` params and TX/RX crossed |
| Arming refused / never reaches GUIDED | QGC's pre-arm messages: GPS fix, compass calibrated, `RC not found`, battery monitor. The bridge's arm waits up to 120 s for the EKF |
| `cannot open /dev/video0` | Osmo in webcam (UVC) mode; `v4l2-ctl --list-devices`; user in `video` |
| **Take picture** says no image | the bring-up's camera is running (`ros2 topic hz /skyscan/camera/image_raw`) |
| No marker read | `ros2 topic hz /skyscan/camera/image_raw` and `/skyscan/camera/pose` both running (the detector pairs every image with a pose); marker flat, with its white border, in focus; the detector's start-up line shows the right `dictionaries`; `px_per_cell` in the bench console at least 3 (closer or bigger marker); `python3 -c "import cv2; cv2.aruco"` works |
| Markers read but no world position | no `camera_info`: calibrate (section 4) and pass `camera_calibration:=` |
| Located position wrong or swinging | `image_top_yaw`, the camera `offset` in `camera_pose`, calibration done at the flight resolution |
| Test never starts | It waits for GUIDED above 1 m with the drone armed (pilot mode) |
| Watchdog aborts at once | `max_alt` / `max_radius` measured from where GUIDED was engaged; pose dropouts = USB link or CPU load (`tegrastats`) |
| Laptop sees no topics | Same Wi-Fi/LAN, same `ROS_DOMAIN_ID`, `ros2 multicast receive/send`; or just use the bench console page |

---

## 12. `mission.yaml` for the real-life test

File: `~/skyscan_ws/src/skyscan_mission/config/mission.yaml`. Edits take effect on the next start
(no rebuild). Start the mission with `-p target:=drone` (`notes/field_operations.md` §4b). Coordinates
are metres **east (x) / north (y) of the take-off pad**, and the drone must be powered on at the pad
(section 3, map origin). Headings are degrees counter-clockwise from east: `heading = 90 − compass bearing`.

### Already set for this drone (by `target:=drone`)

`overrides.drone` and `safety.drone` at the bottom of the file. Change them only if the camera or the
rules change.

| Key | Drone value | Why |
|---|---|---|
| `search.camera_pitch` | `-90.0` (sim −75) | the DJI Osmo is fixed, looking straight down. Lane spacing and the drop hover follow from it |
| `exit_corridor.banner.enabled` | `false` | a down-looking camera can't see the banner across the mouth. The drone enters by the blue cloth |
| `delivery.refine_pitch` | `null` = follows −90 | hovers right above the code to re-read it before the drop |
| `safety.drone.takeoff` / `autostart` | `pilot` / `false` | pilot takes off in LOITER, GUIDED starts the mission |
| `safety.drone.max_alt` | `8.0` m | keep below the Cube's `FENCE_ALT_MAX` (search 6 m, climb over a corridor 4 m) |
| `safety.drone.max_radius` | `null` = farthest geofence corner + `radius_margin` (5 m) | or a number in metres. Keep it inside the Cube's own fence |

### Measure and set at every venue

| Key | What | How |
|---|---|---|
| `delivery_zone.frame` | `gps` (set in `overrides.drone`) or `local` | `gps` when you read the corners in QGC |
| `delivery_zone.origin_gps` | `[lat, lon]` of the take-off pad | drone on the pad with a GPS fix, read it in QGC. `null` in `overrides.drone`: the mission refuses to start until it's set |
| `delivery_zone.corners` | the 4 corners of the delivery area (search geofence) | already in `overrides.drone` from the "Geo fence aero" Google map (about 24 × 22 m). Check them by carrying the drone to each corner and reading lat/lon (§3 of the field guide). Any order |
| `scan.target_A` | where the Target A marker is | same format as the corners. Within ~3 m (`scan.radius`). `null` in `overrides.drone`: the mission refuses to start until it's set |
| `scan.fallback_key` | the pattern to search for if Target A can't be read | `"4X4_50:<id>"` if you know the target's id. Otherwise leave it |
| `exit_corridor.expected` | rough field-side mouth of the exit corridor | same format as the corners. A few metres off is fine, the camera finds the blue cloth. `null` in `overrides.drone`: the mission refuses to start until it's set |
| `exit_corridor.approach_heading` | direction into the corridor from the field | degrees from east. Used only if the cloth isn't found |
| `no_fly` | known red zones: `center`, `size`, `yaw` | **always metres** from the pad, even with `frame: gps`. `overrides.drone` sets `[]` (the camera avoids red it sees) |
| `safety.drone.mission_timeout` | seconds before the watchdog lands it | the round's time limit |

### Measure once on this drone

| Key | What | How |
|---|---|---|
| `range_sensors` | each obstacle sensor's topic, mount `pos` [forward, left] m, and `dir` | tape measure on the frame. Must match the range-sensor driver's topics |
| `search.readable_fraction` | middle share of the image width where a marker reads at search speed | `p3_marker_read` at 6 m, then a pass over a printed marker at 4 m/s. The Osmo's wide lens blurs the edges, so expect less than 0.5 |
| `search.speed`, `search.max_lead` | cruise speed and how far the carrot leads | `speed` ≤ `WPNAV_SPEED`; `max_lead` ≥ speed² / (2 × `WPNAV_ACCEL`) |
| `corridor_nav.drone_radius` | centre to the prop-guard edge, m | tape measure |
| `delivery.line_length` | line the winch pays out | more than `drop_alt` (5 m), no more than the spool holds |

Not in `mission.yaml`, but needed for the same flight: `drone.launch.py` `camera_calibration`,
`image_top_yaw` and `camera_offset` (section 4), and `marker_detector`'s `dictionaries` / `valid_ids`
(the organisers' markers, field guide §3).

### Check against the rules on the day (leave them if they match)

`exit_corridor.width` / `length` (11.5 × 22 ft), `corridor_alt` (1.2 m, under the 1.98 m arch),
`delivery.drop_alt` (5 m), `search.alt` (6 m), `corridor_nav.climb_alt` (above the walls).

### Leave alone

`backend: sim` (it means the skyscan_mavlink bridge, which is what runs on the Jetson). The margins
(`search.margin`, `no_fly_margin`, `red_zone.*`, `corridor_nav.clearance`): they absorb GPS error,
so don't shrink them on the field. The tuning in `markers`, `corridor_nav` and the timeouts.

### Check before flying

```bash
source /opt/ros/humble/setup.bash && source ~/skyscan_ws/install/setup.bash
python3 -c "
import yaml; from skyscan_mission.demo_mission import merged; from skyscan_mission.search import DeliveryZone
raw = yaml.safe_load(open('$HOME/skyscan_ws/src/skyscan_mission/config/mission.yaml'))
c = merged(raw, raw['overrides']['drone'])
print('corners (m E/N of the pad):', DeliveryZone.from_config(c['delivery_zone']).corners.round(1).tolist())
print('camera_pitch', c['search']['camera_pitch'], '| banner', c['exit_corridor']['banner']['enabled'])
print('safety', c['safety']['drone'])"
```

The corners should match what you see on the field, `camera_pitch` should be −90 and the banner off.

---

## 13. Taking pictures from the console

**Snapshots** card → **Take picture**: the Jetson saves the next camera frame as
`~/skyscan_test_logs/snapshots/snap_<time>.jpg`, with a `.json` beside it (pose, FC mode, AGL). The
laptop then fetches every picture it doesn't have yet, a piece at a time:

* **Send at** caps the rate (200 kB/s by default) so pictures don't crowd out telemetry during a flight.
* If the Wi-Fi drops (e.g. the drone flies out of range), the transfer pauses, retries at 1, 2, 4 … 30 s,
  and carries on from where it stopped once the link is back. Pictures taken meanwhile wait on the Jetson.
* On the laptop, the pictures go to the folder picked with **Choose folder…** (Chrome or Edge, with
  the page opened from `localhost` or as a file), otherwise to Downloads. The browser also keeps them
  (thumbnails in the card), so a reload doesn't fetch them again.

From a terminal instead: `curl -X POST <jetson-ip>:8765/api/cmd -d '{"cmd":"snapshot"}'`, and
`rsync -av --bwlimit=200 <user>@<jetson-ip>:~/skyscan_test_logs/snapshots/ ./snapshots/` to copy them.
