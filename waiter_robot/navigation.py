import numpy as np
import math

def calculate_target(current_position, target_position):
    distance_to_target = math.sqrt((target_position[0] - current_position[0])**2 + (target_position[1] - current_position[1])**2)
    required_heading = math.atan2(target_position[1] - current_position[1], target_position[0] - current_position[0])
    return distance_to_target, required_heading

def get_current_heading(data):
    R = data.body("robot_chassis").xmat.reshape(3,3)
    heading = math.atan2(R[1,0], R[0,0])
    return heading

def heading_error(current_heading, required_heading):
    e = required_heading - current_heading
    return np.arctan2(np.sin(e), np.cos(e))

def navigation_controller(distance_to_target, angular_error, K_w, K_v, stop_distance=0.15):
    if distance_to_target < stop_distance:
        return 0.0, 0.0
    else:
        linear_velocity = K_v * distance_to_target
        linear_velocity = np.clip(linear_velocity, 0, 0.3)
        angular_velocity = K_w * angular_error
        angular_velocity = np.clip(angular_velocity, -1, 1)
        if abs(angular_error) > 0.1: # if the angular error is too large, set the linear velocity to a small value to prevent the robot from spinning
            linear_velocity = 0.01
        return linear_velocity, angular_velocity
    
def inverse_kinematics(v,omega,r,l):
    wL = (v - omega*l/2)/r
    wR = (v + omega*l/2)/r
    return wL, wR

