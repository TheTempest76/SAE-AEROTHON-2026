"""MuJoCo world + ArduPilot SITL (real ArduCopter firmware) + MAVLink bridge.

    ros2 launch skyscan_sim sitl.launch.py               # viewer on
    ros2 launch skyscan_sim sitl.launch.py headless:=true

Ports: SITL MAVLink SERIAL0 tcp:5760 (used by the bridge), SERIAL1 tcp:5762 (connect
QGroundControl / MAVProxy here), JSON physics udp:9002.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    from skyscan_sim import drone_model
    from skyscan_sim.config import load_configs

    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    share = Path(get_package_share_directory("skyscan_sim"))
    drone, _, sim = load_configs(lc("config_dir") or None, lc("drone_config") or None,
                                 lc("arena_config") or None, lc("sim_config") or None)
    sc = sim["sitl"]
    ap = Path(os.path.expanduser(lc("ardupilot_dir") or sc["ardupilot_dir"]))
    binary = ap / "build" / "sitl" / "bin" / "arducopter"
    if not binary.exists():
        raise RuntimeError(f"{binary} not found - build it: cd {ap} && ./waf configure --board sitl && ./waf copter")
    workdir = Path(os.path.expanduser("~/.cache/skyscan_sim/sitl"))
    workdir.mkdir(parents=True, exist_ok=True)
    defaults = f"{ap}/Tools/autotest/default_params/copter.parm,{share}/config/sitl/skyscan_copter.parm"
    home = ",".join(str(v) for v in sc["home"])
    spawn = sim.get("spawn", {}).get("pos", [0.0, 0.0])

    sim_node = Node(
        package="skyscan_sim", executable="sim_node", name="skyscan_sim", output="screen", emulate_tty=True,
        parameters=[{"autopilot": "sitl", "headless": lc("headless") == "true",
                     "config_dir": lc("config_dir"), "drone_config": lc("drone_config"),
                     "arena_config": lc("arena_config"), "sim_config": lc("sim_config")}])
    sitl = ExecuteProcess(
        cmd=[str(binary), "--model", "JSON:127.0.0.1", "--speedup", str(sc.get("speedup", 1)),
             "--defaults", defaults, "--home", home, "-I0", "-w"],
        cwd=str(workdir), output="log", name="arducopter")
    bridge = Node(
        package="skyscan_mavlink", executable="mavlink_bridge", output="screen", emulate_tty=True,
        parameters=[{"connection": "tcp:127.0.0.1:5760",
                     # ArduPilot's local origin is on the ground under the vehicle; the sim's map
                     # frame measures base_link height above ground, so shift by the rest height.
                     "origin_offset": [float(spawn[0]), float(spawn[1]), float(drone_model.spawn_height(drone))]}])
    return [sim_node, sitl, bridge]


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value=v) for n, v in (
        ("headless", "false"), ("ardupilot_dir", ""), ("config_dir", ""), ("drone_config", ""),
        ("arena_config", ""), ("sim_config", ""))]
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
