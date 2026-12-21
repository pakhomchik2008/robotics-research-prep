# Check everything:  ~/.venv/bin/python -m pytest -v
"""Paths and names used everywhere. Change things here, not in every file."""
import os
from pathlib import Path

# Where your MuJoCo Menagerie clone lives.
# Default = your current location; override with:  export MENAGERIE_ROOT=/some/path
MENAGERIE_ROOT = Path(os.environ.get(
    "MENAGERIE_ROOT", Path.home() / "robotics-week1" / "mujoco_menagerie"))

ARM_SCENE = MENAGERIE_ROOT / "universal_robots_ur5e" / "scene.xml"
GRIPPER_XML = MENAGERIE_ROOT / "robotiq_2f85" / "2f85.xml"
GRIPPER_SCENE = MENAGERIE_ROOT / "robotiq_2f85" / "scene.xml"

ARM_JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
