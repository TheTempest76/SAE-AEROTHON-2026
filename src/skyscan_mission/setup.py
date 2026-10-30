from glob import glob

from setuptools import find_packages, setup

package_name = "skyscan_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="afnaan",
    maintainer_email="Claudeisgoat69@gmail.com",
    description="SkyScan Mission 2 autonomy",
    license="MIT",
    entry_points={
        "console_scripts": [
            "marker_detector = skyscan_mission.marker_detector:main",
            "zone_detector = skyscan_mission.zone_detector:main",
            "uvc_camera = skyscan_mission.uvc_camera:main",
            "camera_pose = skyscan_mission.camera_pose:main",
            "demo_mission = skyscan_mission.demo_mission:main",
        ],
    },
)
