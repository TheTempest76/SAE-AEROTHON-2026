"""Locate and load the YAML configs (works from the source tree and from a colcon install)."""
import os
from pathlib import Path

import yaml


def default_config_dir():
    """Config dir: $SKYSCAN_CONFIG_DIR, else the installed package share, else the source tree."""
    env = os.environ.get("SKYSCAN_CONFIG_DIR")
    if env:
        return Path(env)
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("skyscan_sim")) / "config"
    except Exception:
        return Path(__file__).resolve().parent.parent / "config"


def load_configs(config_dir=None, drone=None, arena=None, sim=None):
    """Load (drone, arena, sim) dicts. Individual file paths override the directory."""
    d = Path(config_dir) if config_dir else default_config_dir()

    def _load(p, name):
        with open(p or d / name) as f:
            return yaml.safe_load(f)

    return _load(drone, "drone.yaml"), _load(arena, "arena.yaml"), _load(sim, "sim.yaml")
