import mujoco
import mujoco.viewer
import numpy as np
import time
from pathlib import Path

MODEL_PATH = Path.home() / "robotics-week1/mujoco_menagerie/universal_robots_ur5e/scene.xml"

print("File exists:", MODEL_PATH.exists())

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

mujoco.mj_forward(model, data)



# print('poSITION COORDINATES:', model.nq)
# print('VELOCITY degree of freedom:', model.nv)
# print('Number of control inputs:', model.nu)
# print('Number of joints:', model.njnt)
# print('Number of bodies:', model.nbody)
# print('Simulation timestep:', model.opt.timestep)
# print('Current Positions:', data.qpos)
# print('Current Velocities:', data.qvel)
# print('Control inputs:', data.ctrl)

# print('--------------------------------')
# for i in range(model.njnt):
#     print(model.joint(i).name)
# for i in range(model.nu):
#     print(model.actuator(i).name)
# print('--------------------------------')

# for i in range(model.nu):
#     print("Actuator:", model.actuator(i).name)
#     print("Gain:", model.actuator_gainprm[i])
#     print("Bias:", model.actuator_biasprm[i])
#     print("Control range:", model.actuator_ctrlrange[i])
#     print("Force range:", model.actuator_forcerange[i])
#     print("------------------------")

# for i in range(model.nkey):
#     print("Keyframe:", model.key(i).name)
#     print("Joint positions:", model.key_qpos[i])
#     print("Controls:", model.key_ctrl[i])

# viewer = mujoco.viewer.launch_passive(model, data)
# def reset_robot(model, data):
#     reset_keyframe_id = model.key('home').id
#     mujoco.mj_resetDataKeyframe(model, data, reset_keyframe_id)
#     mujoco.mj_forward(model, data)

# def calculate_trajectory(start,target,duration,time_step):
#     n=round(duration / time_step)+1
#     factors = np.linspace(0,1,n)
#     trajectory = []
#     for i in range(len(factors)):
#         q_i = start + (target - start) * factors[i]
#         trajectory.append(q_i)
#     return np.array(trajectory)

# def execute_trajectory(model,viewer, data, trajectory):
#     time_step = model.opt.timestep
#     errors = []
#     if viewer.is_running():
#         for q in trajectory:   
#             targets = set_joint_targets(model, data, q)
#             mujoco.mj_step(model, data)
#             error = calculate_joint_errors(targets, data.qpos)
#             max_absolute_error = np.max(np.abs(error))
#             errors.append(max_absolute_error)
#             viewer.sync()
#             time.sleep(time_step)
                
#     return np.array(errors)

# def set_joint_targets(model, data, joint_targets):
#     lower_limits = model.actuator_ctrlrange[:, 0]
#     upper_limits = model.actuator_ctrlrange[:, 1]
#     np.clip(joint_targets, lower_limits, upper_limits, out=data.ctrl)
#     return data.ctrl.copy()




# def calculate_joint_errors(q_target, q_current):
#     return np.subtract(q_target, q_current)

# def smoothstep(alpha):
#     return 3 * alpha**2 - 2 * alpha**3

# # print(smoothstep(0))     # 0
# # print(smoothstep(0.25))  # 0.15625
# # print(smoothstep(0.5))   # 0.5
# # print(smoothstep(0.75))  # 0.84375
# # print(smoothstep(1))     # 1


# def smooth_trajectory(q_target,q_start,smoothness,duration,time_step):
#     n=round(duration / time_step)+1
#     factors = np.linspace(0,1,n)
#     trajectory = []
#     for i in range(len(factors)):
#         alpha = smoothstep(factors[i])
#         formula = q_start + (q_target - q_start) * alpha
#         trajectory.append(formula)
#     return np.array(trajectory)

# def evaluate_trajectory(errors):
#     dict_of_errors = {}
#     mean_error = np.mean(errors)
#     max_error = np.max(errors)
#     rms_error = 0
#     for i in errors:
#         rms_error += i**2
#     rms_error = np.sqrt(rms_error / len(errors))
#     final_error = errors[-1]
#     dict_of_errors['mean_error'] = mean_error
#     dict_of_errors['max_error'] = max_error
#     dict_of_errors['rms_error'] = rms_error
#     dict_of_errors['final_error'] = final_error
#     return dict_of_errors

# def compare_trajectories(linear_trajectory,smooth_trajectory):
#     result = {}
#     for metric in linear_trajectory:
#         linear_value = linear_trajectory[metric]
#         smooth_value = smooth_trajectory[metric]
#         if linear_value < smooth_value:
#             result[metric] = 'linear'
#         elif linear_value > smooth_value:
#             result[metric] = 'smooth'
#         else:
#             result[metric] = 'equal'
# #     return result

from pathlib import Path
import mujoco
import mujoco.viewer
import numpy as np
import time

ROOT = Path.home() / "robotics-week1" / "mujoco_menagerie"

arm_path = ROOT / "universal_robots_ur5e" / "scene.xml"
gripper_path = ROOT / "robotiq_2f85" / "2f85.xml"

arm_spec = mujoco.MjSpec.from_file(str(arm_path))
gripper_spec = mujoco.MjSpec.from_file(str(gripper_path))

attachment_site = arm_spec.site("attachment_site")

arm_spec.attach(
    gripper_spec,
    prefix="gripper_",
    site=attachment_site
)

model = arm_spec.compile()
data = mujoco.MjData(model)

mujoco.mj_forward(model, data)

print("nq:", model.nq)
print("nv:", model.nv)
print("nu:", model.nu)

for i in range(model.nu):
    print(
        model.actuator(i).name,
        model.actuator_ctrlrange[i]
    )


def set_the_thing(model, data, command):
    actuator_id = model.actuator("gripper_fingers_actuator").id
    lower = model.actuator_ctrlrange[actuator_id, 0]
    upper = model.actuator_ctrlrange[actuator_id, 1]
    command = np.clip(command, lower, upper)
    data.ctrl[actuator_id] = command
    return data.ctrl.copy()

def open_the_thing(model, data):
    return set_the_thing(model, data, 0.0)

def close_the_thing(model, data):
    return set_the_thing(model, data, 50.0)


# joint_names = [
#     "shoulder_pan_joint",
#     "shoulder_lift_joint",
#     "elbow_joint",
#     "wrist_1_joint",
#     "wrist_2_joint",
#     "wrist_3_joint"
# ]

# def get_arm_indices(model,joint_names):
#     arm_indices = {}
#     for name in joint_names:
#         index = model.joint(name).id
#         qpos_indices = model.jnt_qposadr[index]
#         qvel_indices = model.jnt_dofadr[index]
#         arm_indices[name] = {
#             'id': index,
#             'qpos_index': qpos_indices,
#             'qvel_index': qvel_indices
#         }
#     return arm_indices

joint_names = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint"
]
def calculate_jacobian(model, data, site_name):
    site_id = model.site(site_name).id

    #  Create jacp with shape (3, model.nv)
    jacp = np.zeros((3, model.nv))
    #  Create jacr with shape (3, model.nv)
    jacr = np.zeros((3, model.nv))
    # Calculate Jacobian using mj_jacSite
    jacobian =mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
    #  Return jacp, jacr
    return jacp, jacr


def numerical_ik(model,data,alpha,joint_names,current_position):
    temp_data = mujoco.MjData(model)
    temp_data.qpos[:] = data.qpos
    mujoco.mj_forward(model, temp_data)
    error = target_position - current_position
    if np.max(np.abs(error)) < 0.01:
        return data.qpos
    else:
        jacp, jacr = calculate_jacobian(model, data, 'end_effector')
        qpos_indices,dof_indices = get_arm_indices(model,joint_names)
        jacp = jacp[:,dof_indices]
        delta_q = np.linalg.pinv(jacp) @ error
        q_new = temp_data.qpos[qpos_indices] + alpha * delta_q
        site_id = model.site(site_name).id
        current_position = temp_data.site_xpos[site_id].copy()


def get_arm_indices(model,joint_names):
    qpos_indices = []
    dof_indices = []

    for name in joint_names:
        index = model.joint(name).id
        qpos_indices.append(model.jnt_qposadr[index])
        dof_indices.append(model.jnt_dofadr[index])
    return qpos_indices, dof_indices

qpos_indices,dof_indices = get_arm_indices(model,joint_names)
print(qpos_indices)
print(dof_indices)

print(data.qpos[qpos_indices])
print(data.qvel[dof_indices])

current_position = np.array([0.2, 0.2, 0.3])
target_position = np.array([0.4, 0.2, 0.3])
error = target_position - current_position


# with mujoco.viewer.launch_passive(model, data) as viewer:
#     while viewer.is_running():
#         mujoco.mj_step(model, data)
#         viewer.sync()
#         time.sleep(model.opt.timestep)

# from pathlib import Path
# import mujoco
# import mujoco.viewer
# import time

# MODEL_PATH = (
#     Path.home()
#     / "robotics-week1"
#     / "mujoco_menagerie"
#     / "robotiq_2f85"
#     / "scene.xml"
# )

# model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
# data = mujoco.MjData(model)

print("nq:", model.nq)
print("nv:", model.nv)
print("nu:", model.nu)

for i in range(model.nu):
    print("Actuator:", model.actuator(i).name)
    print("Control range:", model.actuator_ctrlrange[i])

def set_gripper(model,data,command):
    actuator_id = model.actuator('elbow').id
    lower = model.actuator_ctrlrange[actuator_id,0]
    upper = model.actuator_ctrlrange[actuator_id,1]
    command1 = np.clip(command,lower,upper)
    data.ctrl[actuator_id] = command1
    return data.ctrl.copy()
def set_arm(model,data,command):
    actuator_id = model.actuator('shoulder_pan').id
    lower = model.actuator_ctrlrange[actuator_id,0]
    upper = model.actuator_ctrlrange[actuator_id,1]
    command1 = np.clip(command,lower,upper)
    data.ctrl[actuator_id] = command1
    return data.ctrl.copy()

def open_arm(model,data,command):
    return set_arm(model,data,command)
def close_arm(model,data,command):
    return set_arm(model,data,command)

def open_gripper(model,data,command):
    return set_gripper(model,data,command)

def close_gripper(model,data,command):
    return set_gripper(model,data,command)

def hold_and_step(model, data, viewer, duration):
    steps = int(duration / model.opt.timestep)
    for _ in range(steps):
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)

def make_circle(model, data, viewer):
    for i in range(4):
        command_gripper = np.radians(180)
        command_arm = np.radians(90)
        open_gripper(model, data, command_gripper)
        close_gripper(model, data, command_gripper)
        hold_and_step(model, data, viewer, 0.5)

        command_gripper = np.radians(270)
        command_arm = np.radians(270)
        open_arm(model, data, command_arm)
        close_arm(model, data, command_arm)
        hold_and_step(model, data, viewer, 0.5)
    return data.ctrl.copy()

def rotate_base(model, data, viewer):
    actuator_id = model.actuator("shoulder_pan").id
    lower = model.actuator_ctrlrange[actuator_id, 0]
    upper = model.actuator_ctrlrange[actuator_id, 1]
    for angle_deg in range(0, 361, 30):
        command = np.clip(np.radians(angle_deg), lower, upper)
        data.ctrl[actuator_id] = command
        hold_and_step(model, data, viewer, 0.4)
    return data.ctrl.copy()

def lift_up(model, data, viewer):
    actuator_id = model.actuator("shoulder_lift").id
    lower = model.actuator_ctrlrange[actuator_id, 0]
    upper = model.actuator_ctrlrange[actuator_id, 1]
    for angle_deg in range(0, -91, -15):
        command = np.clip(np.radians(angle_deg), lower, upper)
        data.ctrl[actuator_id] = command
        hold_and_step(model, data, viewer, 0.3)
    return data.ctrl.copy()

mujoco.mj_forward(model, data)
jacp, jacr = calculate_jacobian(model, data, "attachment_site")
print("jacp:\n", jacp)
print("jacr:\n", jacr)

with mujoco.viewer.launch_passive(model, data) as viewer:
    rotate_base(model, data, viewer)
    lift_up(model, data, viewer)
    rotate_base(model, data, viewer)
    while viewer.is_running():
        if int(data.time / 2) % 2 == 0:
            open_the_thing(model, data)
        else:
            close_the_thing(model, data)
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)

# mujoco.mj_resetData(model, data)

# with mujoco.viewer.launch_passive(model, data) as viewer:
#     while viewer.is_running():

#         if int(data.time / 3) % 2 == 0:
#             open_gripper(model, data)
#         else:
#             close_gripper(model, data)

#         mujoco.mj_step(model, data)
#         viewer.sync()
#         time.sleep(model.opt.timestep)


# with mujoco.viewer.launch_passive(model, data) as viewer:
#     while viewer.is_running():
#         mujoco.mj_step(model, data)
#         viewer.sync()
#         time.sleep(model.opt.timestep)

# def is_target_reached(error):
#     return np.max(np.abs(error)) < 0.01

# reset_robot(model, data)
# time_step = model.opt.timestep
# target_angles = data.qpos.copy()
# target_angles[0] += np.radians(60)

# set_joint_targets(model, data, target_angles)
# target_angles = data.ctrl.copy()

# with mujoco.viewer.launch_passive(model, data) as viewer:
#     while viewer.is_running():
#         mujoco.mj_step(model, data)

#         joint_errors = calculaate_joint_errors(target_angles, data.qpos)
#         max_absolute_error = np.max(np.abs(joint_errors))
#         print('Time', round(data.time,3))
#         print('Max Absolute Error', max_absolute_error)
#         viewer.sync()

#         if is_target_reached(joint_errors):
#             print("Target reached")
#             break
#         time.sleep(time_step)




# def get_observations(model, data,site_name):
#     dictionary_of_observations = {}
#     site_id = model.site(site_name).id
#     joint_positions = data.qpos.copy()
#     joint_velocities = data.qvel.copy()
#     print('--------------------------------')
#     global_position = data.site_xpos[site_id].copy()
#     global_rotation_matrix = data.site_xmat[site_id].copy()
#     matrix = global_rotation_matrix.reshape(3, 3)

#     dictionary_of_observations['joint_positions'] = joint_positions
#     dictionary_of_observations['joint_velocities'] = joint_velocities
#     dictionary_of_observations['global_position'] = global_position
#     dictionary_of_observations['global_rotation_matrix'] = matrix
#     return dictionary_of_observations

# def local_to_global(p,R,t):
#     return (R @ p) + t

# def global_to_local(p,R,t):
#     return np.linalg.inv(R) @ (p - t)

# def transformation_matrix(position, rotation):
#     T = np.eye(4)
#     T[:3, :3] = rotation
#     T[:3, 3] = position
#     return T

# def transform_point(p,T):
#     p_h = np.append(p, 1)
#     result = T @ p_h
#     return result[:3]



def end_effector_velocity(jacp, jacr, qvel):
    #Calculate linear velocity
    linear_velocity = jacp @ qvel
    # Calculate angular velocity
    angular_velocity = jacr @ qvel
    #  Return both velocities
    return linear_velocity, angular_velocity

def required_joint_velocities(jacp, target_velocity):
    # Calculate pseudoinverse
    pseudoinverse = np.linalg.pinv(jacp)
    # Calculate required joint velocities
    required_joint_velocities = pseudoinverse @ target_velocity
    return required_joint_velocities

linear_velocity, angular_velocity = end_effector_velocity(jacp, jacr, data.qvel)
print("linear_velocity:", linear_velocity)
print("angular_velocity:", angular_velocity)
print("required_joint_velocities:", required_joint_velocities(jacp, np.array([0.1, 0.0, 0.0])))

for i in range(model.nbody):
    print('Body:', model.body(i).name)
for i in range(model.nsite):
    print('Site:', model.site(i).name)


# while viewer.is_running():
#     mujoco.mj_step(model, data)
#     viewer.sync()
#     time.sleep(0.01)
