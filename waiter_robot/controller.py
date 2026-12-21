import numpy as np

def set_wheel_velocities(model, data, left_velocity, right_velocity):

    names = [model.actuator(i).name for i in range(model.nu)]

    left_id = next(
        i for i, name in enumerate(names)
        if name.endswith("wheel_left")
    )

    right_id = next(
        i for i, name in enumerate(names)
        if name.endswith("wheel_right")
    )

    data.ctrl[left_id] = np.clip(left_velocity, -12, 12)
    data.ctrl[right_id] = np.clip(right_velocity, -12, 12)