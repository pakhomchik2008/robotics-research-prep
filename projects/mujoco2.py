# # ~/.venv/bin/mjpython projects/mujoco_practice.py

# from multiprocessing import current_process
# import mujoco
# import mujoco.viewer
# from inverse_kinematics import inverse_kinematics
# import numpy as np
# import math
# import time


# xml = """
# <mujoco>
#     <worldbody>
#         <geom type="plane" size="2 2 0.1"/>

#         <body name="link1" pos="0 0 2.5">
#             <joint name="shoulder" type="hinge" axis="0 1 0" damping="0.5"/>
#             <geom type="capsule" fromto="0 0 0 1 0 0"
#                   size="0.1" mass="1" rgba="0 0.5 1 1"/>

#             <body name="link2" pos="1 0 0">
#                 <joint name="elbow" type="hinge" axis="0 1 0" damping="0.5"/>
#                 <geom type="capsule" fromto="0 0 0 1 0 0"
#                       size="0.1" mass="1" rgba="0 0.5 1 1"/>
#             </body>
#         </body>

#     <body name="cube" pos="0.5 0 0.5">
#         <freejoint/>
#         <geom name="cube_geom"
#           type="box"
#           size="0.05 0.05 0.05"
#           mass="0.2"
#           friction="0.8 0.005 0.0001"/>
#     </body>

#     </worldbody>

#     <actuator>
#         <motor name="shoulder" joint="shoulder"/>
#         <motor name="elbow" joint="elbow"/>
#     </actuator>

#     <sensor>
#         <jointpos name='shoulder_pos' joint='shoulder'/>
#         <jointvel name='shoulder_vel' joint='shoulder'/>
#         <jointpos name='elbow_pos' joint='elbow'/>
#         <jointvel name='elbow_vel' joint='elbow'/>
#     </sensor>
# </mujoco>
# """

# model = mujoco.MjModel.from_xml_string(xml)
# data = mujoco.MjData(model)
# print(data.ncon)
# # Продвигаем физическую симуляцию
# for _ in range(1000):
#     mujoco.mj_step(model, data)

# print("Number of contacts:", data.ncon)

# for i in range(data.ncon):
#     print("Contact:", i)
#     print("Geom 1:", data.contact[i].geom1)
#     print("Geom 2:", data.contact[i].geom2)
#     print("Position:", data.contact[i].pos)

#     force = np.zeros(6)

#     mujoco.mj_contactForce(model, data, i, force)

#     print("Normal force:", force[0])
#     print("Tangential force 1:", force[1])
#     print("Tangential force 2:", force[2])



# def minimum_grip_force(mass, mu, acceleration=0):
#     return mass*(9.81+acceleration)/(2*mu)

# def safe_grip_force(mass, mu, acceleration, safety_factor):
#     return minimum_grip_force(mass, mu, acceleration) * safety_factor

# def is_grasp_stable(mass, mu, grip_force, acceleration=0):
#     return 2*mu*grip_force >= mass*(9.81+acceleration)

# # print(minimum_grip_force(2, 0.5))
# # # 19.62

# # print(minimum_grip_force(2, 0.5, 5))
# # # 29.62

# # print(safe_grip_force(2, 0.5, 5, 1.5))
# # # 44.43

# # print(is_grasp_stable(2, 0.5, 15))
# # # False

# # print(is_grasp_stable(2, 0.5, 25))
# # # True

# import mujoco.viewer
# import time

# mujoco.mj_resetData(model, data)
# mujoco.mj_forward(model, data)

# with mujoco.viewer.launch_passive(model, data) as viewer:
#     while viewer.is_running():
#         mujoco.mj_step(model, data)
#         viewer.sync()
#         time.sleep(model.opt.timestep)


# mujoco.mj_forward(model, data)

# body_id = model.body("link2").id

# position = data.xpos[body_id].copy()
# rotation = data.xmat[body_id].reshape(3, 3).copy()

# mujoco.mj_step(model, data)

# print(position) #положение тела 
# print(rotation) #ориентация тела 
import numpy as np
import math
def rotation_matrix(axis,angle):
    angle = math.radians(angle)
    if axis == "x":
        return np.array([[1, 0, 0], [0, math.cos(angle), -math.sin(angle)], [0, math.sin(angle), math.cos(angle)]])
    elif axis == "y":
        return np.array([[math.cos(angle), 0, math.sin(angle)], [0, 1, 0], [-math.sin(angle), 0, math.cos(angle)]])
    elif axis == "z":
        return np.array([[math.cos(angle), -math.sin(angle), 0], [math.sin(angle), math.cos(angle), 0], [0, 0, 1]])
    else:
        raise ValueError("Invalid axis")

def global_to_local(p,R,t):
    return np.linalg.inv(R) @ (p - t)
def local_to_global(p,R,t):
    return (R @ p) + t

def transformation_matrix(position, rotation):
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = position
    return T

def transform_point(p,T):
    p_h = np.append(p, 1)
    result = T @ p_h
    return result[:3]

R = rotation_matrix("z", 90)
t = np.array([3, 2, 0])
p = np.array([1, 0, 0])

global_point = local_to_global(p, R, t)
local_point = global_to_local(global_point, R, t)

T = transformation_matrix(t, R)
transformed = transform_point(p, T)

print("Global:", global_point)
print("Local:", local_point)
print("Matrix:\n", T)
print("Transformed:", transformed)

assert np.allclose(global_point, [3, 3, 0])
assert np.allclose(local_point, p)
assert np.allclose(transformed, global_point)

print("All tests passed!")