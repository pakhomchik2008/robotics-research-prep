# Check (from the "UR5e Pick-and-Place Physics Controller" folder):
#   ~/.venv/bin/python -m pytest tests/test_jacobian.py tests/test_ik.py -v
"""Jacobian, end-effector velocity, and your work-in-progress IK."""
import mujoco
import numpy as np


def calculate_jacobian(model, data, site_name):
    site_id = model.site(site_name).id
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
    return jacp, jacr


def end_effector_velocity(jacp, jacr, qvel):
    linear_velocity = jacp @ qvel
    angular_velocity = jacr @ qvel
    return linear_velocity, angular_velocity


def required_joint_velocities(jacp, target_velocity):
    pseudoinverse = np.linalg.pinv(jacp)
    return pseudoinverse @ target_velocity


# ---------------------------------------------------------------------------
# YOUR numerical_ik, unfinished, copied as it was (kept commented so the
# module imports). This is your Lesson 8 work: finish it yourself.
# Questions to guide you:
#   - where does `target_position` come from? (it is not a parameter)
#   - which site name exists on the UR5e? (play_01 prints all sites)
#   - which data should the Jacobian be computed on: data or temp_data?
#   - one step is not enough: what should repeat, and when should it stop?
#   - q_new is computed but never written back or returned.
# ---------------------------------------------------------------------------
# def numerical_ik(model, data, alpha, joint_names, current_position):
#     temp_data = mujoco.MjData(model)
#     temp_data.qpos[:] = data.qpos
#     mujoco.mj_forward(model, temp_data)
#     error = target_position - current_position
#     if np.max(np.abs(error)) < 0.01:
#         return data.qpos
#     else:
#         jacp, jacr = calculate_jacobian(model, data, 'end_effector')
#         qpos_indices, dof_indices = get_arm_indices(model, joint_names)
#         jacp = jacp[:, dof_indices]
#         delta_q = np.linalg.pinv(jacp) @ error
#         q_new = temp_data.qpos[qpos_indices] + alpha * delta_q
#         site_id = model.site(site_name).id
#         current_position = temp_data.site_xpos[site_id].copy()
