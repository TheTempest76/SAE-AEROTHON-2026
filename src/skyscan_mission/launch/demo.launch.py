"""Simulator + ArUco marker / colour-zone detectors + demo mission, all in one.

    ros2 launch skyscan_mission demo.launch.py
    ros2 launch skyscan_mission demo.launch.py headless:=true show_camera:=true
    ros2 launch skyscan_mission demo.launch.py autopilot:=internal  # stand-in controller, no ArduPilot
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_share = get_package_share_directory("skyscan_sim")
    decl = [
        DeclareLaunchArgument("headless", default_value="false"),
        # internal = stand-in controller in the sim, sitl = real ArduCopter firmware (SITL)
        DeclareLaunchArgument("autopilot", default_value="sitl"),
        DeclareLaunchArgument("show_camera", default_value="false"),
        DeclareLaunchArgument("arena_config", default_value=""),
        DeclareLaunchArgument("mission_config", default_value=""),
    ]
    is_sitl = PythonExpression(["'", LaunchConfiguration("autopilot"), "' == 'sitl'"])
    common = {"headless": LaunchConfiguration("headless"), "arena_config": LaunchConfiguration("arena_config")}
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(f"{sim_share}/launch/sim.launch.py"),
        launch_arguments=common.items(), condition=UnlessCondition(is_sitl))
    sitl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(f"{sim_share}/launch/sitl.launch.py"),
        launch_arguments=common.items(), condition=IfCondition(is_sitl))
    markers = Node(package="skyscan_mission", executable="marker_detector", output="screen",
              parameters=[{"use_sim_time": True, "show": LaunchConfiguration("show_camera")}])
    zones = Node(package="skyscan_mission", executable="zone_detector", output="screen",
                 parameters=[{"use_sim_time": True, "show": LaunchConfiguration("show_camera")}])
    mission = Node(package="skyscan_mission", executable="demo_mission", output="screen", emulate_tty=True,
                   parameters=[{"use_sim_time": True, "mission_config": LaunchConfiguration("mission_config")}])
    # give the sim a moment to build the world before the mission starts
    return LaunchDescription(decl + [sim, sitl, markers, zones, TimerAction(period=3.0, actions=[mission])])
