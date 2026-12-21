# ~/.venv/bin/mjpython projects/mujoco_practice.py

from multiprocessing import current_process
import mujoco
import mujoco.viewer
from inverse_kinematics import inverse_kinematics
import numpy as np
import math
import time

xml = """
<mujoco>
    <worldbody>
        <geom type="plane" size="2 2 0.1"/>

        <body name="link1" pos="0 0 2.5">
            <joint name="shoulder" type="hinge" axis="0 1 0" damping="0.5"/>
            <geom type="capsule" fromto="0 0 0 1 0 0"
                  size="0.1" mass="1" rgba="0 0.5 1 1"/>

            <body name="link2" pos="1 0 0">
                <joint name="elbow" type="hinge" axis="0 1 0" damping="0.5"/>
                <geom type="capsule" fromto="0 0 0 1 0 0"
                      size="0.1" mass="1" rgba="0 0.5 1 1"/>
            </body>
        </body>

    <body name="cube" pos="0.5 0 0.5">
        <freejoint/>
        <geom name="cube_geom"
          type="box"
          size="0.05 0.05 0.05"
          mass="0.2"
          friction="0.8 0.005 0.0001"/>
    </body>

    </worldbody>

    <actuator>
        <motor name="shoulder" joint="shoulder"/>
        <motor name="elbow" joint="elbow"/>
    </actuator>

    <sensor>
        <jointpos name='shoulder_pos' joint='shoulder'/>
        <jointvel name='shoulder_vel' joint='shoulder'/>
        <jointpos name='elbow_pos' joint='elbow'/>
        <jointvel name='elbow_vel' joint='elbow'/>
    </sensor>
</mujoco>
"""

import math
import time
model = mujoco.MjModel.from_xml_string(xml)
data = mujoco.MjData(model)

l1 = 1
l2 = 1
target_x = 1
target_y = 1.5

theta1,theta2 = inverse_kinematics(l1, l2, target_x, target_y)
print("IK angles:", theta1, theta2)
shoulder_angle = math.radians(theta1)
elbow_angle = math.radians(theta2)
kp = 30
kd = 5
print(model.nsensor) #the amount of sensors in the model
print(model.nsensordata) #the amount of sensor data in the model

mujoco.mj_forward(model, data)
with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        shoulder_position = data.qpos[0]
        elbow_position = data.qpos[1]

        shoulder_error = shoulder_angle - shoulder_position
        shoulder_velocity = data.qvel[0]
        P = kp * shoulder_error
        D = -kd * shoulder_velocity
        gravity_compensation_shoulder = data.qfrc_bias[0]
        shoulder_torque = P + D + gravity_compensation_shoulder
        data.ctrl[0] = shoulder_torque
        



        elbow_error = elbow_angle - elbow_position
        elbow_velocity = data.qvel[1]
        P = kp * elbow_error
        D = -kd * elbow_velocity
        gravity_compensation_elbow = data.qfrc_bias[1]
        elbow_torque = P + D + gravity_compensation_elbow
        data.ctrl[1] = elbow_torque

        
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)


print('Target X: ', target_x)
print('Target Y: ', target_y)
print('Shoulder: ', math.degrees(data.qpos[0]))
print('Elbow: ', math.degrees(data.qpos[1]))

def get_observations(data):
    return np.array([
        (data.sensordata[0]), #shoulder_pos
        (data.sensordata[2]), #shoulder_vel
        (data.sensordata[1]), #elbow_pos
        (data.sensordata[3]), #elbow_vel
    ]

def get_goal_observation(data,shoulder_angle,elbow_angle):
    observation = get_observations(data)
    e1 = shoulder_angle - observation[0]
    e2 = elbow_angle - observation[1]
    return np.concatenate([observation, [e1, e2]])

mujoco.mj_forward(model, data)
print('observations: ', get_observations(data))
print('goal observation: ', get_goal_observation(data,shoulder_angle,elbow_angle))



class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.kd = kd
        self.ki = ki
        self.integral = 0
        self.last_error = 0
        
    def update(self,target,current,dt):
        error = target - current
        P = self.kp * error

        integral_sum = self.integral + error * dt
        I = self.ki * integral_sum


        derivative = (error-self.last_error)/dt
        D = self.kd * derivative
        output = P + I + D
        self.integral = integral_sum
        self.last_error = error
        return output

pid = PIDController(10, 2, 1)

pid.last_error = 0.6
pid.integral = 0.2

print(pid.update(1.5, 1.0, 0.1))
print(pid.update(1.5, 1.1, 0.1))
    
# import time
# with mujoco.viewer.launch_passive(model, data) as viewer:
#     while viewer.is_running():

#         mujoco.mj_step(model, data)
#         viewer.sync()

#         print(data.qpos[0])
#         time.sleep(model.opt.timestep)

def intermediate_angle(current, target, dt):