import warp as wp
import numpy as np
# import warp as wp
# device = "cuda:0" if wp.is_cuda_available() else "cpu"
# wp.init()

# @wp.kernel
# def experiment():
#     i = wp.tid()
#     print(i)

# wp.launch(
#     kernel=experiment,
#     dim=15,
#     device=device
# )

# wp.synchronize()


# a = np.array([10, 20, 30])
# b = wp.array([10, 20, 30], dtype=wp.float32, device="cpu")
#warp needs device and dtype



# wp.init()

# @wp.kernel

# # def square(
# #     numbers: wp.array(dtype=wp.float32),
# #     results: wp.array(dtype=wp.float32)
# # ):
# #     i = wp.tid()
# #     results[i] = numbers[i] ** 2.0

# def square_root(
#     numbers: wp.array(dtype = wp.float32),
#     result : wp.array(dtype = wp.float32)
# ):
#     i = wp.tid()
#     result[i] = wp.sqrt(numbers[i])

# numbers = wp.array(
#     [4, 9, 16, 25, 36],
#     dtype=wp.float32,
#     device="cpu"
# )

# results = wp.zeros(5, dtype=wp.float32, device="cpu")

# wp.launch(
#     kernel=square_root,
#     dim=5,
#     inputs=[numbers],
#     outputs=[results],
#     device="cpu"
# )

# print(numbers.numpy())
# print(results.numpy())




# wp.init()
# @wp.kernel
# def experiment():
#     robot, joint = wp.tid()
#     print(robot, joint)

# wp.launch(
#     kernel=experiment,
#     dim=(3, 6),
#     device="cpu"
# )

# import warp as wp

wp.init()

@wp.kernel
def calculate_pd(
    targets: wp.array2d(dtype=wp.float32),
    positions: wp.array2d(dtype=wp.float32),
    velocities: wp.array2d(dtype=wp.float32),
    torques: wp.array2d(dtype=wp.float32),
    kp: float,
    kd: float
):
    robot, joint = wp.tid()

    error = targets[robot, joint] - positions[robot, joint]

    P = kp * error
    D = -kd * velocities[robot, joint]

    torques[robot, joint] = P + D

@wp.kernel
def update_joints(
    positions: wp.array2d(dtype=wp.float32),
    velocities: wp.array2d(dtype=wp.float32),
    torques: wp.array2d(dtype=wp.float32),
    inertias: wp.array2d(dtype=wp.float32),
    dt: float
):
    robot, joint = wp.tid()

    acceleration = torques[robot, joint] / inertias[robot, joint]

    velocities[robot, joint] += acceleration * dt

    positions[robot, joint] += velocities[robot, joint] * dt


positions = wp.array([[0., 0.], [0., 0.]], dtype=wp.float32, device="cpu")
velocities = wp.array([[0., 0.], [0., 0.]], dtype=wp.float32, device="cpu")
torques = wp.array([[10., 20.], [30., 40.]], dtype=wp.float32, device="cpu")
inertias = wp.array([[2., 4.], [5., 10.]], dtype=wp.float32, device="cpu")

dt = 0.1

wp.launch(
    kernel=update_joints,
    dim=positions.shape,
    inputs=[positions, velocities, torques, inertias, dt],
    device="cpu"
)

wp.synchronize()

print("Torques:", torques.numpy())
print("Positions:", positions.numpy())
print("Velocities:", velocities.numpy())

# targets = wp.array(
#     [[1., 2., 3.],
#      [2., 3., 4.]],
#     dtype=wp.float32,
#     device="cpu"
# )

# positions = wp.array(
#     [[0.5, 1., 2.],
#      [1., 2., 3.]],
#     dtype=wp.float32,
#     device="cpu"
# )

# velocities = wp.zeros(
#     (2, 3),
#     dtype=wp.float32,
#     device="cpu"
# )

# torques = wp.zeros(
#     (2, 3),
#     dtype=wp.float32,
#     device="cpu"
# )

# wp.launch(
#     kernel=update_joints,
#     dim=positions.shape,
#     inputs=[positions, velocities, torques, inertias, dt],
#     outputs=[q_vel, q_pos],
#     device="cpu"
# )

# print(torques.numpy())