# Check (from the "UR5e Pick-and-Place Physics Controller" folder):
#   ~/.venv/bin/python -m pytest tests/test_frames.py -v
"""Coordinate frames and transformations."""
import numpy as np


def get_observations(model, data, site_name):
    dictionary_of_observations = {}
    site_id = model.site(site_name).id
    joint_positions = data.qpos.copy()
    joint_velocities = data.qvel.copy()
    global_position = data.site_xpos[site_id].copy()
    global_rotation_matrix = data.site_xmat[site_id].copy()
    matrix = global_rotation_matrix.reshape(3, 3)

    dictionary_of_observations["joint_positions"] = joint_positions
    dictionary_of_observations["joint_velocities"] = joint_velocities
    dictionary_of_observations["global_position"] = global_position
    dictionary_of_observations["global_rotation_matrix"] = matrix
    return dictionary_of_observations


def local_to_global(p, R, t):
    return (R @ p) + t


def global_to_local(p, R, t):
    # Explore: R is a rotation matrix. Is there something cheaper than inv(R)?
    return np.linalg.inv(R) @ (p - t)


def transformation_matrix(position, rotation):
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = position
    return T


def transform_point(p, T):
    p_h = np.append(p, 1)
    result = T @ p_h
    return result[:3]
