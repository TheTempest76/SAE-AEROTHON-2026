# bench_console – laptop UI for bench tests

A browser page on the laptop that shows what the Jetson sees and runs the bench tests with buttons
instead of `ros2 launch` / `ros2 service call` over SSH. Two files:

- `jetson_agent.py` runs **on the Jetson** next to the bring-up launch. It subscribes to the vehicle
  topics, streams them plus `/rosout` and the phase output to the browser (Server-Sent Events),
  and turns button presses into ROS commands. It needs only the Python standard library, rclpy and PyYAML,
  so there is nothing to `pip install`.
- `index.html` is the UI. The agent serves it, so the laptop needs only a browser. It works offline
  at the field because it loads nothing from the internet.

```bash
# Jetson (ssh in once), with the bring-up launch (bridge + drivers) already running
source /opt/ros/humble/setup.bash && source ~/skyscan_ws/install/setup.bash
python3 ~/skyscan_ws/bench_console/jetson_agent.py        # --port 8765 --bind 0.0.0.0 --log-dir ~/skyscan_test_logs

# laptop
open http://<jetson-ip>:8765
```

To run the agent on the laptop instead (with the sim, or listening to the Jetson over the same
ROS_DOMAIN_ID), use `bench_console/run_local.sh` (`start` / `stop` / `status`). It keeps running after
the terminal closes and logs to `~/skyscan_test_logs/bench_console.out`.

You can also open `index.html` directly from the laptop's checkout and type the Jetson address in the
header. The address is remembered, and `?host=<ip>:8765` works too.

## What's on the page

| Area | Shows / does |
|---|---|
| Header | Link status, **ABORT** (`/skyscan/phase/abort` and `/skyscan/mission/abort` → LAND: whichever is running), light/dark toggle |
| Flight controller, Pose | `/skyscan/fc/state` (armed, mode, EKF, AGL), `/mavros/local_position/pose` + a 60 s altitude trace. The dots go green / amber / red with message age |
| Camera, markers & zones | `camera_info` rate, last `/skyscan/perception/markers` patterns (`4X4_50:23`, with pixels per cell: under ~3 is too small to trust) and their map position, the pattern a phase read (`/skyscan/phase/marker`, also as a pop-up), last `/skyscan/perception/zones` red / blue blobs (area, map centre) |
| Range sensors | Every `/skyscan/range/*` topic, discovered automatically, as a bar. Use it for the p5 "walk the drone at a wall" check |
| Phase test | Pick a phase from `phases.yaml`, choose target / take-off / autostart / backend / marker detector / bag, then **Launch**. **Start** calls `/skyscan/phase/start` and pulses when the runner is waiting for it. **Stop process** sends SIGINT. `[ok]` / `[FAILED]` checks and the final PASS / FAIL / ABORT appear live |
| Parameters | The phase's merged parameters for the target, editable. Edited values go into a copy of phases.yaml (`log_dir/.bench_*.yaml`) as `overrides.<target>.<phase>`. They also end up in the result JSON. The **bench (fly: false)** box sets `fly` for p3 / p6 |
| Gimbal, Winch | `/skyscan/gimbal/cmd` pitch/yaw with presets, `/skyscan/winch/cmd_length`, `/skyscan/winch/release` (asks first), `/skyscan/winch/state` |
| Bag recording | A free-standing `ros2 bag record` of the same topics `phase.launch.py record:=true` records |
| Full mission | `demo_mission`'s state from its log (waiting / running step n/6 / ABORT / complete), **Start** (`/skyscan/mission/start`, pulses when the mission waits for it), **Abort mission** |
| Snapshots | **Take picture** saves the next `/skyscan/camera/image_raw` frame on the Jetson as `log_dir/snapshots/snap_<time>.jpg`, with a `.json` of the pose and FC state. The page then fetches every picture it does not have yet, in pieces (see below) |
| Logs | Phase console (the launch's stdout), ROS log (`/rosout` with level and text filter), command acks, and **Results**: the JSON records in the log dir. **Copy TEST_LOG.md row** pre-fills a row for [TEST_LOG.md](../src/skyscan_phases/TEST_LOG.md) |

Launching a phase that flies with target `drone` asks for confirmation first. The console has no
arm or take-off button. Those only happen inside a phase, under the runner's watchdog.

## Snapshots: how they reach the laptop

The Jetson keeps every picture in `log_dir/snapshots/`. The page fetches them in pieces
(`GET /api/snapshots/<file>?offset=&length=`):

* **Send at** caps the rate (50 kB/s, 200 kB/s by default, 1 MB/s, or as fast as the link goes), so the
  pictures don't crowd out telemetry. The piece size adapts so each request takes about a second.
* When the link drops (no telemetry for 2.5 s, or a request fails), the page waits 1, 2, 4 … up to 30 s
  between tries, then carries on from the byte where it stopped.
* Received pictures are kept in the browser (IndexedDB), so a reload does not fetch them again, and
  are written to a folder: **Choose folder…** (Chrome / Edge, with the page on `localhost` or opened as
  a file; the browser asks once per session to allow it again), otherwise to Downloads. The last 12
  show as thumbnails: click one to open it.
* Without a browser: `rsync -av --bwlimit=200 jetson:~/skyscan_test_logs/snapshots/ ./snapshots/`.

## Notes

- The agent has no authentication. Run it only on the bench network, or `--bind` it to the
  laptop-facing interface.
- One phase process at a time. Closing the browser does not stop a running phase. Stopping the agent
  (Ctrl-C) SIGINTs the phase and the bag.
- The HTTP API is plain JSON, so it can be scripted:
  `curl -X POST <jetson>:8765/api/cmd -d '{"cmd":"gimbal","pitch":-90}'`. The full command list is in
  the docstring of `jetson_agent.py`.
- If the bag topic regex in `src/skyscan_phases/launch/phase.launch.py` changes, update `BAG_TOPICS`
  in the agent too.
