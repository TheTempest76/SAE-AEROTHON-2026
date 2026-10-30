# Running SkyScan on the real drone: geofence, take-off, abort, bench console

This is the field guide: what runs where, how to enter the geofence, how a flight is started, and
every way to stop one. It describes the code **as it is now**, including what is missing for the
full mission (section 7). Read that section before flying the whole mission.

---

## 1. What runs where

```
 Laptop ── Wi-Fi/LAN ──  Jetson Orin Nano ── USB ──  Cube Orange+ (ArduPilot)  ── RC receiver ── your RC
 browser: bench console   mavlink_bridge                GUIDED: follows the Jetson          (pilot, always wins)
 (QGroundControl, opt.)   uvc_camera, camera_pose       LOITER/LAND/RTL: ignores it
                          marker_detector, zone_detector failsafes, fence
                          a phase (runner) or demo_mission
                          jetson_agent.py (serves the console)
```

* **The Cube (ArduPilot) does the flying.** The Jetson only sends position targets, and ArduPilot
  follows them **only in GUIDED mode**. In any other mode (LOITER, LAND, RTL, ...) it ignores the Jetson
  completely. That is why the RC mode switch is the most reliable abort (section 5).
* **The Jetson** runs the bring-up (`drone.launch.py`: the MAVLink bridge, the camera, and the camera pose)
  plus either one **phase test** or the **full mission** (`demo_mission`).
* **The laptop** only needs a browser to show the bench console, which `jetson_agent.py` serves
  from the Jetson. QGroundControl is useful too, for the GPS position, parameters and the ArduPilot fence.

`mission.yaml` says `backend: sim`. On the real drone that is still correct: `sim` means "talk to the
`skyscan_mavlink` bridge", which is what runs on the Jetson. `mavros` is only for a real MAVROS install.

---

## 2. Coordinates: the one thing to get right

Everything in `mission.yaml` is in the **map frame**:

* **origin** = the EKF origin = where the Cube was when it first got a GPS fix. **Power the drone
  on at the take-off spot and do not carry it anywhere after that.** Otherwise the map origin is not the
  take-off pad, and every position below is offset.
* **axes** = ENU: **x = metres east, y = metres north, z = up.** These are *not* relative to the
  drone's nose. (Phase tests are different: `phases.yaml` positions are relative to the drone's
  heading. Don't mix the two.)
* **headings** (`approach_heading`) are in degrees counter-clockwise from east: 0 = east, 90 = north,
  180 = west. From a compass bearing: `heading = 90 − bearing`.

### Positions the mission needs

| `mission.yaml` key | What | How to get it on the field |
|---|---|---|
| `delivery_zone` | the 4 corners of the search geofence | GPS (section 3), or metres E/N |
| `scan.target_A` | the Target A ArUco marker | **same frame as `delivery_zone`**: `[lat, lon]` with `frame: gps`, metres E/N with `frame: local`. Within ~`scan.radius` (3 m) is enough |
| `scan.fallback_key` | pattern to search for if Target A can't be read reliably | e.g. `"4X4_50:23"`: only if you know it |
| `exit_corridor.expected`, `approach_heading` | rough field-side mouth of the exit corridor, direction into it from the field | `expected` in the same frame as `delivery_zone`; within a few metres is enough, the camera finds the blue cloth |
| `exit_corridor.width, length` | corridor size (rules: 11.5 ft × 22 ft) | from the rules. Board positions are **not** needed: the range sensors map them in flight |
| `exit_corridor.banner` | the blue banner over the mouth, looked at level while entering | `width` = banner width. Off on the real drone (`overrides.drone`, applied by `target:=drone`): the fixed down-looking camera cannot see it, so the drone enters by the cloth alone |
| `no_fly` | measured red zones (optional) | centre + size, **always metres**, or leave `[]`: the camera avoids red it sees |
| (landing) | the mission lands at map `[0, 0]` | that is the take-off pad by definition |

---

## 3. Entering the geofence

The search never leaves the polygon in `delivery_zone`. It only covers the **search**: the drone
flies outside it on purpose to reach it (start area, corridors). You can give the corners as GPS or as metres.

**GPS corners (usual on the field):**

1. Put the drone (powered, GPS fix) on the take-off pad. Read its lat/lon in QGroundControl and
   write it down. That is `origin_gps`.
2. Read each corner of the delivery area the same way (carry the drone or a phone to it; the drone's GPS is
   better, ~1–2 m, than a phone's ~3–5 m). Then put the drone back on the pad, and power-cycle it there
   if it was carried around (section 2).
3. Edit `src/skyscan_mission/config/mission.yaml`:

   ```yaml
   delivery_zone:
     frame: gps
     origin_gps: [12.9716012, 77.5946021]     # take-off pad
     corners:                                  # any order, convex
       - [12.9716990, 77.5947512]
       - [12.9714301, 77.5947530]
       - [12.9714288, 77.5951190]
       - [12.9716975, 77.5951170]
   ```

4. Check it before flying. This prints the corners in metres east/north of the pad. They should match
   what you see on the field:

   ```bash
   source /opt/ros/humble/setup.bash && source ~/skyscan_ws/install/setup.bash
   python3 -c "
   import yaml; from skyscan_mission.search import DeliveryZone
   z = yaml.safe_load(open('$HOME/skyscan_ws/src/skyscan_mission/config/mission.yaml'))['delivery_zone']
   print(DeliveryZone.from_config(z).corners.round(1))"
   ```

5. With `frame: gps`, give `scan.target_A` and `exit_corridor.expected` as `[lat, lon]` too: they are read
   in the same frame as the geofence. `no_fly` is always metres. To turn a GPS reading into metres:

   ```bash
   python3 -c "from skyscan_mission.search import gps_to_local as g; print(g([LAT, LON], [PAD_LAT, PAD_LON]))"
   ```

The workspace is built with `--symlink-install`, so an edited `mission.yaml` is used on the next start
without a rebuild.

**Margins:** GPS error is why `search.margin` keeps the lanes inside the fence, and why
`no_fly_margin` grows measured red zones. Don't shrink them on the field.

**Also set ArduPilot's own fence** (QGroundControl → Plan → GeoFence). Draw an inclusion polygon around
the *whole* arena (pad, corridors and field, a few metres larger), with `FENCE_ENABLE=1`,
`FENCE_ALT_MAX` (e.g. 10 m) and `FENCE_ACTION` = RTL or LAND. This one runs on the Cube and works even
if the Jetson crashes. The `delivery_zone` above only steers the search.

### The ArUco markers

Target A shows a pattern, and the delivery zone has several markers, each with a different pattern.
The target is the one whose pattern matches Target A's. A pattern is a key `"<dictionary>:<id>"`.

* **Dictionary and ids.** Find out which dictionary the organisers use (assumed `4X4_50`) and which
  ids are on the field. Pass both to the detector, so nothing else can match:
  `ros2 run skyscan_mission marker_detector --ros-args -p dictionaries:=4X4_50 -p valid_ids:=3,11,17,23,42`.
  `phase.launch.py` starts it with defaults (all ids of `4X4_50`).
* **Accuracy settings** (detector parameters): `error_correction 0.0` accepts only perfect bit
  patterns, and `min_px_per_cell 3` ignores markers too small in the image. The mission then needs 3
  agreeing sightings at one place, with 80 % agreement (`mission.yaml → markers`), and re-reads the
  pattern at the 5 m drop height before lowering. How these were chosen, and how far each dictionary
  and size reads: `tools/aruco_bench/README.md`.
* **Check on the field.** Before the mission, run `p3_marker_read` with `expect_key` set to one
  delivery marker and `alt` at the search height. It must pass with `wrong_read_rate` 0.

---

## 4. Taking off

There are two ways to fly, and they differ in how safe they are.

### 4a. Phase tests: what works on the real drone now

Every phase runs under the **runner**: a start gate, a watchdog (max altitude, max radius from
take-off, time limit, pose dropout → LAND), the console's ABORT, and a PASS/FAIL record. On the drone
(`phases.yaml → safety.drone`) the default is **pilot take-off**:

1. You launch the phase (console or terminal). The log says `PILOT: arm and take off in LOITER ...`.
2. The pilot arms and takes off in **LOITER** on the RC and climbs above 1 m.
3. The pilot flips the mode switch to **GUIDED**. That starts the test, and the Jetson flies.
4. At the end the drone holds position. The pilot flips back to **LOITER** and lands.

With `takeoff: auto` (only after p1 has passed in pilot mode) the Jetson arms and takes off by itself.
It waits for **Start** in the console (`autostart: false`), so nothing spins up until you press it.

### 4b. The full mission (`demo_mission`)

There is no launch file for it on the real drone yet. Start it by hand on the Jetson:

```bash
# T1: bring-up (bridge, camera, camera pose); wait for "heartbeat from system 1"
ros2 launch skyscan_mission drone.launch.py camera_calibration:=$HOME/osmo.yaml
# T2, T3: detectors (the phase launch normally starts these)
ros2 run skyscan_mission marker_detector
ros2 run skyscan_mission zone_detector
# T4: the mission, real-drone settings
ros2 run skyscan_mission demo_mission --ros-args -p target:=drone
```

`target:=drone` uses `mission.yaml → safety.drone` and merges `overrides.drone`:

* **Pilot take-off.** The log says `PILOT: arm and take off in LOITER ...`. The pilot takes off in
  LOITER, climbs above 1 m and switches to **GUIDED**: the mission starts then. (`-p takeoff:=auto`
  arms and takes off by itself instead, after **Start** in the console's Full mission card.)
* **Watchdog** (every 0.1 s): above `max_alt` (8 m), farther than `max_radius` from take-off
  (default: the farthest geofence corner + 5 m), longer than `mission_timeout` (900 s), or no pose
  for 1 s → LAND. Switching out of GUIDED stops the mission for good. Switching back does **not**
  resume it.
* **ABORT** in the console header lands it (`/skyscan/mission/abort`).
* **Camera**: `search.camera_pitch: -90` and the banner look off, for the fixed straight-down DJI Osmo.

Fly it only after the phases pass (`JETSON_SETUP.md` §8). Without `target:=drone` it uses the sim
settings: auto take-off as soon as it starts, and a −75° camera.

---

## 5. Aborting: every way, most reliable first

| # | How | What happens | Works for |
|---|---|---|---|
| 1 | **RC mode switch → LOITER** (or LAND) | ArduPilot stops listening to the Jetson immediately. The pilot has the drone. In a phase, the runner sees the mode change, stops its setpoints and does **not** send LAND, so it won't fight you | everything, even if the Jetson hangs |
| 2 | **RC motor emergency stop** (`RCx_OPTION = 31`, set up in QGC) | motors off, so the drone **falls**. Only for "about to hit someone" | everything |
| 3 | **ArduPilot failsafes and fence** (RC loss, battery, EKF, `FENCE_*`) | RTL or LAND, set on the Cube | everything |
| 4 | **Console ABORT** (red, top right) | calls `/skyscan/phase/abort` and `/skyscan/mission/abort`: setpoints stop and the drone switches to **LAND** | phase tests and the full mission |
| 5 | **Watchdog** (automatic) | LAND when altitude > `max_alt`, distance > `max_radius`, time > `phase_timeout` / `mission_timeout`, or no pose for 1 s | phase tests and the full mission |
| 6 | Ctrl-C / **Stop process** | the program stops sending targets. ArduPilot stays in GUIDED and **holds the last target (hovers)**. It does not land, so follow with #1 | anything started from the Jetson |

Before any flight: the pilot has the RC in hand with the mode switch set up (LOITER / GUIDED /
LAND), and has practised flipping it. Treat #4–#6 as conveniences. #1 is the real abort.

---

## 6. The bench console, step by step

### Starting it

On the **Jetson**, after the bring-up launch is running:

```bash
source /opt/ros/humble/setup.bash && source ~/skyscan_ws/install/setup.bash
python3 ~/skyscan_ws/bench_console/jetson_agent.py          # serves http://<jetson-ip>:8765
```

On the **laptop**, open `http://<jetson-ip>:8765` (`hostname -I` on the Jetson gives the IP). The
header dot shows the link. You can also open `bench_console/index.html` from the laptop's checkout,
type the Jetson address in the header, and press **Connect**.

To try it **with the simulator on the laptop** first:

```bash
ros2 launch skyscan_sim sim.launch.py          # terminal 1: sim with the stand-in autopilot
bench_console/run_local.sh                     # terminal 2: the agent in the background (stop / status)
# browser: http://localhost:8765, Target = sim
```

### What each part is for

| Card | Use it to |
|---|---|
| **Header** | link status, **ABORT** (phase test and full mission: LAND), theme |
| **Flight controller / Pose** | armed, mode, EKF ok, height above ground; position and a 60 s altitude trace. Dots: green = fresh, amber = slow, red = stale |
| **Camera, markers & zones** | camera rate, last ArUco patterns read (with pixels per cell: under ~3 is too small to trust) and where they are on the map, the pattern a phase read, last red/blue blobs. Hold a printed marker or a red sheet under the drone to check the detectors |
| **Range sensors** | one bar per `/skyscan/range/*`. Walk a board towards each sensor and watch it shorten. This is what the corridor flight relies on |
| **Phase test** | pick the phase and options, **Launch**, then **Start** if it is waiting. **Stop process** = Ctrl-C |
| **Parameters** | the phase's numbers for this target. Edits apply to this launch only and are saved in the result |
| **Gimbal / Winch** | send a gimbal angle (sim; the real camera is fixed); set the winch line length, **Reel in**, **Release…** (asks first) |
| **Bag recording** | record a ros2 bag without running a phase |
| **Full mission** | `demo_mission`'s step and state; **Start** (when it waits for it), **Abort mission** |
| **Snapshots** | **Take picture**: the next camera frame is saved on the Jetson (`~/skyscan_test_logs/snapshots/`, with the pose) and then sent to the laptop in pieces, at the rate you pick, pausing and resuming when the link drops |
| **Logs** | phase console, ROS log (filter by level and text), command acks, **Results** (every run's JSON, **Copy TEST_LOG.md row**) |

### Phase test options

| Option | Meaning |
|---|---|
| **Target** | `drone` = real hardware (asks you to confirm before a flying phase), `sim` = simulator |
| **Take-off** | `pilot`: you take off in LOITER and flip to GUIDED to start. `auto`: the Jetson arms and takes off. `config default` = `phases.yaml → safety.<target>.takeoff` (pilot on the drone) |
| **Autostart** | `false`: the runner waits until you press **Start** (it pulses). `true`: starts straight away |
| **Backend** | `bridge (skyscan_mavlink)`: the one we use. `mavros` only with a real MAVROS install |
| **Marker detector** | `auto` starts `marker_detector` for the marker phases (p3 / p4); `start it` / `already running` to force |

### A typical field session

1. Power on **on the pad** (section 2). Jetson: bring-up, then the agent. Laptop: open the console.
2. **p0_preflight** (no arming): all dots green, EKF ok, camera running, range bars reacting.
3. Pilot ready on the RC. Launch the next phase on the ladder with Target `drone`, Take-off `pilot`.
   Press **Launch**, confirm, wait for `PILOT: arm and take off...`, then take off in LOITER and flip to GUIDED.
4. Watch the `[ok]` / `[FAILED]` lines and the final **PASS / FAIL / ABORT**. At the end, flip to LOITER and land.
5. **Results → Copy TEST_LOG.md row** and paste it into `src/skyscan_phases/TEST_LOG.md`.

The order of the phases and their pass gates are in `src/skyscan_phases/README.md`. The console has
**no arm or take-off button** on purpose: those only happen inside a phase, under the watchdog.

---

## 7. Missing before the full mission flies on the real drone

Done: start gate, abort service, watchdog, pilot takeover and the camera settings (section 4b), and
a **Full mission** card in the console (Start, Abort, current step).

| Missing | Why it matters | Fix (not built yet) |
|---|---|---|
| A mission launch for the drone | today it is 4 terminals by hand (4b) | `mission_drone.launch.py`: bring-up + detectors + mission, `use_sim_time: false` |
| Geofence entry in the console | the corners are typed into `mission.yaml` on the Jetson | corners (GPS) in the Full mission card |
| Range-sensor and winch drivers | the corridor and the drop need them (`JETSON_SETUP.md` §9) | driver nodes on the topic contracts |

Fly the real drone **phase by phase** from the console (4a) before the full mission. The full mission
runs in the simulator with `ros2 launch skyscan_mission demo.launch.py`.
