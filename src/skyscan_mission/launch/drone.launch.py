"""Bring-up on the real drone (Jetson): MAVLink bridge to the Cube + the camera and its pose.

    ros2 launch skyscan_mission drone.launch.py
    ros2 launch skyscan_mission drone.launch.py camera_calibration:=$HOME/osmo_1080p.yaml

Then, in a second terminal, run a phase (ros2 launch skyscan_phases phase.launch.py ... target:=drone)
or start the bench console. The phase launch starts marker_detector itself for the marker phases.

connection          Cube link. Default: our Cube Orange+ on USB (if00 = MAVLink). Also /dev/ttyACM0,
                    /dev/ttyTHS1 (TELEM2 on the Jetson UART, baud 921600), udp:0.0.0.0:14550
camera_device       the DJI Osmo Pro in webcam (UVC) mode, fixed, looking straight down (v4l2-ctl --list-devices)
camera_calibration  camera_info YAML from camera_calibration; without it codes decode but get no
                    ground position (fine for p3/p3b, needed for p4 and the search)
image_top_yaw       where the top of the image points: 0 = the drone's nose, 90 = its left side
camera_offset       [forward, left, up] m, lens position from the drone's centre (base_link)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

CUBE_USB = "/dev/serial/by-id/usb-CubePilot_CubeOrange+_2A003A000551333232393436-if00"


def generate_launch_description():
    args = [
        DeclareLaunchArgument("connection", default_value=CUBE_USB),
        DeclareLaunchArgument("baud", default_value="921600"),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("camera_device", default_value="/dev/video0"),
        DeclareLaunchArgument("camera_width", default_value="1920"),
        DeclareLaunchArgument("camera_height", default_value="1080"),
        DeclareLaunchArgument("camera_calibration", default_value="''"),
        DeclareLaunchArgument("image_top_yaw", default_value="0.0"),
        DeclareLaunchArgument("camera_offset", default_value="[0.0, 0.0, -0.05]"),
    ]
    cam_on = IfCondition(LC("camera"))
    return LaunchDescription(args + [
        Node(package="skyscan_mavlink", executable="mavlink_bridge", output="screen",
             parameters=[{"connection": LC("connection"), "baud": LC("baud")}]),
        Node(package="skyscan_mission", executable="uvc_camera", output="screen", condition=cam_on,
             parameters=[{"device": LC("camera_device"), "width": LC("camera_width"),
                          "height": LC("camera_height"), "calibration_file": LC("camera_calibration")}]),
        Node(package="skyscan_mission", executable="camera_pose", output="screen", condition=cam_on,
             parameters=[{"image_top_yaw_deg": LC("image_top_yaw"), "offset": LC("camera_offset")}]),
    ])
