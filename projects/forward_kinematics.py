import math

def forward_kinematics(l1, l2, theta1, theta2):
    # Convert degrees to radians
    
    # Calculate x and y
    x = l1 * math.cos(math.radians(theta1)) + l2 * math.cos(math.radians(theta1+theta2))
    y = l1 * math.sin(math.radians(theta1)) + l2 * math.sin(math.radians(theta1+theta2))
    # Return the position
    return(x,y)

