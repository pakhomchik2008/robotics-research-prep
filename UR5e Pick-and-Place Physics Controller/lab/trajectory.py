# Check (from the "UR5e Pick-and-Place Physics Controller" folder):
#   ~/.venv/bin/python -m pytest tests/test_trajectory.py -v
"""Building, running and scoring trajectories."""
import time
import mujoco
import numpy as np
from lab.control import set_joint_targets, calculate_joint_errors


def calculate_trajectory(start, target, duration, time_step):
    n = round(duration / time_step) + 1
    factors = np.linspace(0, 1, n)
    trajectory = []
    for i in range(len(factors)):
        q_i = start + (target - start) * factors[i]
        trajectory.append(q_i)
    return np.array(trajectory)


def smoothstep(alpha):
    return 3 * alpha**2 - 2 * alpha**3


def smooth_trajectory(q_target, q_start, smoothness, duration, time_step):
    # NOTE: `smoothness` is not used yet. Explore: what could it control?
    n = round(duration / time_step) + 1
    factors = np.linspace(0, 1, n)
    trajectory = []
    for i in range(len(factors)):
        alpha = smoothstep(factors[i])
        formula = q_start + (q_target - q_start) * alpha
        trajectory.append(formula)
    return np.array(trajectory)


def execute_trajectory(model, viewer, data, trajectory):
    time_step = model.opt.timestep
    errors = []
    if viewer.is_running():
        for q in trajectory:
            targets = set_joint_targets(model, data, q)
            mujoco.mj_step(model, data)
            error = calculate_joint_errors(targets, data.qpos)
            max_absolute_error = np.max(np.abs(error))
            errors.append(max_absolute_error)
            viewer.sync()
            time.sleep(time_step)
    return np.array(errors)


def evaluate_trajectory(errors):
    dict_of_errors = {}
    mean_error = np.mean(errors)
    max_error = np.max(errors)
    rms_error = 0
    for i in errors:
        rms_error += i**2
    rms_error = np.sqrt(rms_error / len(errors))
    final_error = errors[-1]
    dict_of_errors["mean_error"] = mean_error
    dict_of_errors["max_error"] = max_error
    dict_of_errors["rms_error"] = rms_error
    dict_of_errors["final_error"] = final_error
    return dict_of_errors


def compare_trajectories(linear_trajectory, smooth_trajectory):
    result = {}
    for metric in linear_trajectory:
        linear_value = linear_trajectory[metric]
        smooth_value = smooth_trajectory[metric]
        if linear_value < smooth_value:
            result[metric] = "linear"
        elif linear_value > smooth_value:
            result[metric] = "smooth"
        else:
            result[metric] = "equal"
    return result
