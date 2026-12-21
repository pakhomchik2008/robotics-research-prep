# Check (from the "UR5e Pick-and-Place Physics Controller" folder):
#   ~/.venv/bin/python -m pytest tests/test_scene.py -v
"""Loading models: bare arm, bare gripper, arm + gripper."""
import mujoco
from lab import config


def load_arm():
    model = mujoco.MjModel.from_xml_path(str(config.ARM_SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def load_gripper():
    model = mujoco.MjModel.from_xml_path(str(config.GRIPPER_SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def load_arm_with_gripper():
    """Your MjSpec code: attach the Robotiq 2F-85 to the UR5e flange."""
    arm_spec = mujoco.MjSpec.from_file(str(config.ARM_SCENE))
    gripper_spec = mujoco.MjSpec.from_file(str(config.GRIPPER_XML))

    attachment_site = arm_spec.site("attachment_site")
    arm_spec.attach(gripper_spec, prefix="gripper_", site=attachment_site)

    model = arm_spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def reset_robot(model, data, key_name="home"):
    reset_keyframe_id = model.key(key_name).id
    mujoco.mj_resetDataKeyframe(model, data, reset_keyframe_id)
    mujoco.mj_forward(model, data)
