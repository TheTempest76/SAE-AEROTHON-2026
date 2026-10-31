# Mission 2 on the Jetson: one script

`demo_mission.py` flies the whole mission. It talks MAVLink straight to the Cube and reads the
camera with OpenCV. It needs no ROS and no camera calibration.

1. Hover over Target A at 3 m and read its ArUco id. If it doesn't decode (unknown dictionary or a
   custom pattern), read its black/white grid instead (4×4 to 7×7). In the zone, match that grid in
   any rotation, allowing 1 bit of difference from 5×5 up.
2. Lawn-mower the geofence at 3.5 m, looking for a marker with the same id.
3. Centre over it, step down (2 m, then 1.2 m), and LAND on it.
4. Once landed, set servo 9 to full high (2000 µs) to drop the payload.

If Target A can't be read, it tries again lower (5 m, then 3 m), then switches to RTL. It never lands on a
random marker unless you set `ANY_MARKER_IF_UNREAD = True`. If the code isn't found, it switches to RTL.

## Run

```bash
cd ~/SAE-AEROTHON-2026 && git pull
./jetson/run.sh --servo     # no flying: servo 9 goes high for 2 s, then low. Check the drop works
./jetson/run.sh --bench     # no flying: show a marker to the camera, check it's seen
./jetson/run.sh             # the mission: take off in LOITER over Target A, then switch to GUIDED
```

`./jetson/run.sh --auto` makes the script arm and take off by itself. Put the drone on Target A first.

`run.sh` starts the mission inside `tmux`. If SSH drops, the mission keeps flying: ssh back in and run
`./jetson/run.sh` again (or `tmux attach -t mission`) to see it. The script also ignores the hang-up
itself, so it keeps flying without tmux too.

Pictures and the log (`mission.log`) go to `~/mission_logs/<date_time>/`. That includes what the
camera saw over Target A at each height, whether or not it read the marker.

## Before the first flight

Edit the settings at the top of `demo_mission.py`:

| Setting | What |
|---|---|
| `GEOFENCE` | the 4 corners of the delivery zone, `[lat, lon]`. Already set from the "Geo fence aero" map |
| `TARGET_A` | `[lat, lon]` of Target A, or `None` = where the drone is when you switch to GUIDED |
| `CAMERA`, `CAM_W`, `CAM_H` | the camera device and resolution (`v4l2-ctl --list-devices`) |
| `CAM_HFOV_DEG` | the camera's horizontal field of view. Roughly right is fine |
| `IMAGE_TOP_YAW` | where the top of the image points: 0 = nose, 90 = left, 180 = tail, -90 = right |
| `CAM_FORWARD` | how far the lens is ahead of the drone's centre, in metres |
| `SEARCH_ALT`, `SEARCH_SPEED` | 3.5 m and 2 m/s. Slow down if markers are missed |
| `ARUCO_DICTS` | the ArUco dictionaries to try first (`4X4_50`). Pattern matching covers anything else |
| `PATTERN_FALLBACK` | `True`: match the grid if Target A doesn't decode as ArUco |

On the Cube: set `SERVO9_FUNCTION` = 0 so the script can drive output 9. The safety switch must be
off (pressed), or `BRD_SAFETY_DEFLT` = 0, or the servo won't move.

## Bench check of the camera orientation

Run `./jetson/run.sh --bench` and hold a marker under the camera. It prints the ArUco id, or the
grid it read (`#` = black, `.` = white) for a marker that isn't ArUco. Slide it toward the nose: the
printed position should move in the direction the nose points. If it moves sideways or backwards,
fix `IMAGE_TOP_YAW`.

## Safety

- Switching out of GUIDED (or out of LAND during the final landing) gives control back to you, and
  the script stops sending commands.
- RTL if any of these happens:
  - the drone goes more than 3 m outside the geofence during the search;
  - position is lost for 2 s;
  - the camera is lost for 2 s;
  - the 10-minute timeout runs out;
  - an error, or Ctrl-C.
- Keep the Cube's own fence and failsafes on, as described in `JETSON_SETUP.md`.
