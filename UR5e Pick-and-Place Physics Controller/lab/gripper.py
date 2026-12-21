# Check (from the "UR5e Pick-and-Place Physics Controller" folder):
#   ~/.venv/bin/python -m pytest tests/test_gripper.py -v
"""Robotiq 2F-85 open / close."""
import numpy as np


def set_gripper(model, data, command):
    actuator_id = model.actuator("fingers_actuator").id
    lower = model.actuator_ctrlrange[actuator_id, 0]
    upper = model.actuator_ctrlrange[actuator_id, 1]
    # NOTE (bug to find yourself): look at what `out=data.ctrl` writes into.
    # With the bare gripper (nu = 1) it is harmless. With arm + gripper
    # (nu = 7), print data.ctrl before and after this call.
    command1 = np.clip(command, lower, upper, out=data.ctrl)
    return command1


def open_gripper(model, data):
    return set_gripper(model, data, 0.0)


def close_gripper(model, data):
    return set_gripper(model, data, 250.0)
