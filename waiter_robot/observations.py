
def inspect_robot(model):
    print('Number of position coordinates:', model.nq)
    print('Number of velocity coordinates:', model.nv)
    print('Number of actuators:', model.nu)
    print('\nBODIES')
    for i in range(model.nbody):
        print(i, model.body(i).name)
    print('\nJOINTS')
    for i in range(model.njnt):
        print(i, model.joint(i).name)
    print('\nACTUATORS')
    for i in range(model.nu):
        print(i, model.actuator(i).name)
        print('Range:', model.actuator_ctrlrange[i])
    print('\nKitchen things')
    for i in range(model.nsite):
        print(i, model.site(i).name)