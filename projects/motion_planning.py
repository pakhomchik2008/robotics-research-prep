def generate_path(start, goal, steps):
    # 1. Create an empty list for configurations
    empty_list = []

    # 2. Generate progress values from 0 to 1
    for i in range(steps+1):
        s = i/steps
        # 3. Interpolate theta1
        theta1 = start[0] + s*(goal[0] - start[0])
        # 4. Interpolate theta2
        theta2 = start[1] + s*(goal[1] - start[1])
        # 5. Append the configuration to the list
        empty_list.append((theta1,theta2))
    # 6. Return the complete path
    return empty_list





