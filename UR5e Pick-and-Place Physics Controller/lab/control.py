# Check (from the "UR5e Pick-and-Place Physics Controller" folder):
#   ~/.venv/bin/python -m pytest tests/test_control.py -v
"""Joint targets, errors, and which qpos/qvel slots belong to the arm."""
import numpy as np


def set_joint_targets(model, data, joint_targets):
    lower_limits = model.actuator_ctrlrange[:, 0]
    upper_limits = model.actuator_ctrlrange[:, 1]
    np.clip(joint_targets, lower_limits, upper_limits, out=data.ctrl)
    return data.ctrl.copy()


def calculate_joint_errors(q_target, q_current):
    return np.subtract(q_target, q_current)


def is_target_reached(error, tolerance=0.01):
    return np.max(np.abs(error)) < tolerance


def get_arm_indices(model, joint_names):
    qpos_indices = []
    dof_indices = []
    for name in joint_names:
        index = model.joint(name).id
        qpos_indices.append(model.jnt_qposadr[index])
        dof_indices.append(model.jnt_dofadr[index])
    return qpos_indices, dof_indices
