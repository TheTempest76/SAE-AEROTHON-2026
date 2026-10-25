from glob import glob

from setuptools import find_packages, setup

package_name = "skyscan_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config/sitl", glob("config/sitl/*")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="afnaan",
    maintainer_email="Claudeisgoat69@gmail.com",
    description="MuJoCo simulation of the SkyScan drone and Aerothon Mission 2 arena",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sim_node = skyscan_sim.sim_node:main",
            "build_world = skyscan_sim.world_builder:main",
            "view = skyscan_sim.standalone:main",
        ],
    },
)
