import forward_kinematics as fk
import inverse_kinematics as ik
import motion_planning as mp

def all_three(l1,l2,x,y,start,steps):
    target_joint_angles = list(ik.inverse_kinematics(l1,l2,x,y))
    intermediate_configurations = mp.generate_path(start, target_joint_angles,steps)

    positions = []
    for theta1,theta2 in intermediate_configurations:
        end_effector = fk.forward_kinematics(2,2,theta1,theta2)
        positions.append(end_effector)

    return positions

