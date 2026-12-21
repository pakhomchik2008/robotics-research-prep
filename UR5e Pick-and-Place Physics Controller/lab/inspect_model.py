# Check everything:  ~/.venv/bin/python -m pytest -v
"""Your print-everything code, as functions you can call one by one."""


def print_sizes(model, data):
    print("Position coordinates (nq):", model.nq)
    print("Velocity DoF (nv):        ", model.nv)
    print("Control inputs (nu):      ", model.nu)
    print("Joints:                   ", model.njnt)
    print("Bodies:                   ", model.nbody)
    print("Timestep:                 ", model.opt.timestep)
    print("qpos:", data.qpos)
    print("qvel:", data.qvel)
    print("ctrl:", data.ctrl)


def print_joints_and_actuators(model):
    print("--- joints ---")
    for i in range(model.njnt):
        print(model.joint(i).name)
    print("--- actuators ---")
    for i in range(model.nu):
        print(model.actuator(i).name)


def print_actuator_params(model):
    for i in range(model.nu):
        print("Actuator:     ", model.actuator(i).name)
        print("Gain:         ", model.actuator_gainprm[i])
        print("Bias:         ", model.actuator_biasprm[i])
        print("Control range:", model.actuator_ctrlrange[i])
        print("Force range:  ", model.actuator_forcerange[i])
        print("------------------------")


def print_keyframes(model):
    for i in range(model.nkey):
        print("Keyframe:", model.key(i).name)
        print("Joint positions:", model.key_qpos[i])
        print("Controls:", model.key_ctrl[i])


def print_bodies_and_sites(model):
    for i in range(model.nbody):
        print("Body:", model.body(i).name)
    for i in range(model.nsite):
        print("Site:", model.site(i).name)
