from glob import glob

from setuptools import find_packages, setup

package_name = "skyscan_mavlink"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="afnaan",
    maintainer_email="Claudeisgoat69@gmail.com",
    description="MAVLink <-> ROS 2 bridge for SkyScan",
    license="MIT",
    entry_points={"console_scripts": ["mavlink_bridge = skyscan_mavlink.bridge:main"]},
)
