"""Start the MuJoCo simulator.

    ros2 launch skyscan_sim sim.launch.py                       # with viewer
    ros2 launch skyscan_sim sim.launch.py headless:=true        # no window
    ros2 launch skyscan_sim sim.launch.py arena_config:=/path/to/my_arena.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {
        "headless": "false",
        "real_time_factor": "-1.0",
        "camera_enabled": "true",
        "config_dir": "",
        "drone_config": "",
        "arena_config": "",
        "sim_config": "",
        "use_sim_time": "true",
    }
    decl = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    sim = Node(
        package="skyscan_sim",
        executable="sim_node",
        name="skyscan_sim",
        output="screen",
        emulate_tty=True,
        parameters=[{
            "headless": LaunchConfiguration("headless"),
            "real_time_factor": LaunchConfiguration("real_time_factor"),
            "camera_enabled": LaunchConfiguration("camera_enabled"),
            "config_dir": LaunchConfiguration("config_dir"),
            "drone_config": LaunchConfiguration("drone_config"),
            "arena_config": LaunchConfiguration("arena_config"),
            "sim_config": LaunchConfiguration("sim_config"),
            # the sim publishes /clock itself and must not wait for it
            "use_sim_time": False,
        }],
    )
    return LaunchDescription(decl + [sim])
