import math
import forward_kinematics as fk
def inverse_kinematics(l1, l2, x, y):
    # 1. Calculate distance to target
    distance_to_target = math.sqrt(x**2+y**2)

    # 2. Check if target is reachable
    if not (abs(l1-l2)<=distance_to_target<=l1+l2):
        return ('Target is unreachable') 
    
    
    # 3. Calculate theta2
    theta2 = math.acos((distance_to_target**2 - (l1**2) - (l2**2)) / (2 * l1*l2))
    # 4. Calculate theta1
    theta1 = math.atan2(y,x) - math.atan2(l2*math.sin(theta2), l1+ l2 * math.cos(theta2))

    # 5. Convert angles to degrees
    theta1 = math.degrees(theta1)
    theta2 = math.degrees(theta2)
    # 6. Return theta1, theta2
    return theta1,theta2

