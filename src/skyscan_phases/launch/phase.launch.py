"""Run one phased test (start the vehicle side first).

    # laptop: sim (or sitl.launch.py) in one terminal, then
    ros2 launch skyscan_phases phase.launch.py phase:=p1_hover
    # Jetson: bring-up launch running, then
    ros2 launch skyscan_phases phase.launch.py phase:=p1_hover target:=drone record:=true

Arguments: phase, target (sim | drone), takeoff (auto | pilot), autostart (true | false),
with_detector (auto = only for the marker phases p3 / p4; false if marker_detector already runs),
record (ros2 bag of everything except raw images, into log_dir), config, log_dir, backend.
The launch shuts down when the test finishes.
"""
import datetime
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BAG_TOPICS = r"/mavros/.*|/skyscan/(fc|perception|range|winch|phase|sim|payload)/.*|/skyscan/camera/(pose|camera_info)|/tf|/rosout"


def _setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    phase, target = lc("phase"), lc("target")
    sim_time = target == "sim"
    log_dir = Path(os.path.expanduser(lc("log_dir")))
    params = {"phase": phase, "target": target, "backend": lc("backend"), "log_dir": str(log_dir),
              "use_sim_time": sim_time}
    for k in ("config", "takeoff"):
        if lc(k):
            params[k] = lc(k)
    if lc("autostart"):
        params["autostart"] = lc("autostart") == "true"
    actions = [Node(package="skyscan_phases", executable="phase", output="screen", emulate_tty=True,
                    parameters=[params], on_exit=Shutdown())]
    with_det = lc("with_detector")
    if with_det == "true" or (with_det == "auto" and phase.startswith(("p3", "p4"))):
        actions.append(Node(package="skyscan_mission", executable="marker_detector", output="screen",
                            parameters=[{"use_sim_time": sim_time}]))
    if lc("record") == "true":
        log_dir.mkdir(parents=True, exist_ok=True)
        out = log_dir / f"bag_{datetime.datetime.now():%Y%m%d_%H%M%S}_{phase}_{target}"
        actions.append(ExecuteProcess(cmd=["ros2", "bag", "record", "-e", BAG_TOPICS, "-o", str(out)], output="log"))
    return actions


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value=v) for n, v in (
        ("phase", "p0_preflight"), ("target", "sim"), ("takeoff", ""), ("autostart", ""), ("with_detector", "auto"),
        ("record", "false"), ("config", ""), ("log_dir", "~/skyscan_test_logs"), ("backend", "sim"))]
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
