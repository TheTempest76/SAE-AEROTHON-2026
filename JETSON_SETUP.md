# Jetson setup and the QR fetch test

How to get this workspace onto the Jetson Orin Nano, bring up the drone (Cube Orange+ on USB, Osmo
Action 4 straight down), and run `p3b_qr_fetch`: take off, hover, fly straight ahead to a QR,
read it, send the text to the laptop, fly back.

The laptop and the Jetson must be on the same network. ROS 2 topics then reach the laptop
directly, and the bench console (a web page served by the Jetson) shows everything in a browser.

## 1. One-time setup on the Jetson

Assumes JetPack 6 (Ubuntu 22.04) with ROS 2 Humble installed in `/opt/ros/humble`.

```bash
# system packages (skip any that are already installed)
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-opencv python3-numpy python3-yaml \
                    python3-pip libzbar0 v4l-utils git
pip install --user pymavlink pyzbar

# serial port and camera access for your user (log out and back in afterwards)
sudo usermod -aG dialout,video $USER

# the code (this branch has the QR fetch test and the merged Jetson bring-up)
git clone -b mission2-search-qrfetch https://github.com/TheTempest76/SAE-AEROTHON-2026.git ~/skyscan_ws
cd ~/skyscan_ws
source /opt/ros/humble/setup.bash
# the simulator (MuJoCo) is not needed on the drone: build only these three
colcon build --symlink-install --packages-select skyscan_mavlink skyscan_mission skyscan_phases
echo 'source /opt/ros/humble/setup.bash && source ~/skyscan_ws/install/setup.bash' >> ~/.bashrc
```

If `~/skyscan_ws` already exists from an earlier clone, update it instead:

```bash
cd ~/skyscan_ws && git fetch origin && git checkout mission2-search-qrfetch && git pull
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select skyscan_mavlink skyscan_mission skyscan_phases
```

Check the hardware is visible:

```bash
ls /dev/serial/by-id/          # usb-CubePilot_CubeOrange+_...-if00  (the MAVLink port)
v4l2-ctl --list-devices        # the Osmo in webcam mode, usually /dev/video0
```

If the Cube's by-id name differs from the one in `src/skyscan_mission/launch/drone.launch.py`,
pass `connection:=/dev/serial/by-id/<yours>-if00` below.

## 2. Run the QR fetch test

**Field setup.** Mount a QR code flat on a board (a creased paper print does not decode), on the
ground 3–6 m straight ahead of the take-off spot. Point the drone's nose at it before take-off. The
test flies along the take-off heading for at most `max_distance` (8 m), 3 m up, at 1 m/s.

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
test** pick `p3b_qr_fetch`, target `drone`, tick record if you want a bag, and press **Launch**.
To launch from a terminal instead (Jetson, terminal 3):

```bash
ros2 launch skyscan_phases phase.launch.py phase:=p3b_qr_fetch target:=drone record:=true
```

**Flying it.** On the drone, phases start in **pilot** take-off mode (see `phases.yaml → safety.drone`):

1. The console log says `PILOT: arm and take off in LOITER ...`.
2. The pilot arms and takes off in **LOITER**, climbs above 1 m, then switches to **GUIDED**. The
   test starts at that moment.
3. The drone climbs to 3 m, hovers 3 s, and flies straight ahead. It stops as soon as it decodes a
   code, hovers 2 s to confirm, **sends the text**, and flies back to where GUIDED was engaged.
4. It then holds position. The pilot switches to **LOITER** and lands.
   Switching out of GUIDED at any time stops the test and leaves the pilot in control.
   **ABORT** in the console (or the watchdog: above 6 m, more than 15 m away, or over time) lands it.

**Where the text shows up on the laptop:**

* the bench console: a pop-up `QR read by the drone: ...`, and **phase QR text** in the Camera card.
  The **Results** table keeps it in the run's record (`decoded_text`).
* any ROS 2 terminal on the laptop (same network, same `ROS_DOMAIN_ID`):
  `ros2 topic echo /skyscan/phase/qr_text`
* the record file on the Jetson: `~/skyscan_test_logs/<time>_p3b_qr_fetch_drone.json`

Change the numbers (height, speed, distance, `expect_data` to accept only one text) in
`src/skyscan_phases/config/phases.yaml → p3b_qr_fetch`, or in the console's Parameters box before
launching.

## 3. Try it in the simulator first (laptop)

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch skyscan_sim sim.launch.py                                           # terminal 1 (stand-in autopilot)
ros2 launch skyscan_phases phase.launch.py phase:=p3b_qr_fetch target:=sim      # terminal 2
ros2 topic echo /skyscan/phase/qr_text                                          # terminal 3: the text
```

Or `bench_console/run_local.sh` and open `http://localhost:8765` to launch it from the browser.
In the sim the drone takes off by itself, flies to the Target A code 3.2 m ahead, reads
`SKYSCAN TARGET:T4`, comes back and lands.

## 4. Troubleshooting

| Symptom | Check |
|---|---|
| Bridge never prints `heartbeat` | Cube powered and on USB; `ls /dev/serial/by-id/`; user in `dialout` |
| `cannot open /dev/video0` | Osmo in webcam (UVC) mode; `v4l2-ctl --list-devices`; user in `video` |
| Nothing decodes | `ros2 topic hz /skyscan/camera/image_raw` and `/skyscan/camera/pose` both running (the detector pairs every image with a pose); code flat and in focus; `pip install --user pyzbar` (the detector logs `decoder=zbar`) |
| Test never starts | It waits for GUIDED above 1 m with the drone armed (pilot mode) |
| Laptop sees no topics | Same Wi-Fi/LAN, same `ROS_DOMAIN_ID`, no firewall blocking UDP multicast; or just use the bench console page |
