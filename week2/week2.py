import torch

device = torch.device("mps")

import numpy as np
import time

def sequential_physics(pos,vel,masses,forces,dt):
    new_positions = np.zeros_like(pos)
    new_velocities = np.zeros_like(vel)
    for i in range(len(pos)):
        alpha_i = forces[i] / masses[i]
        new_velocities[i] = vel[i] + alpha_i * dt
        new_positions[i] = pos[i] + new_velocities[i] * dt
    return new_positions, new_velocities

def vectorized_physics(pos,vel,masses,forces,dt):
    alpha = forces / masses
    diff_vel = vel + alpha * dt
    x_pos = pos + diff_vel*dt
    return np.array(x_pos), np.array(diff_vel)

def benchmark(func, *args):
    T_start = time.perf_counter()
    func(*args)
    T_end = time.perf_counter()
    return T_end - T_start

def speedup(T_seq, T_vec):  # speedup is the ratio of the sequential time to the vectorized time
    return T_seq / T_vec

# 3 robots
# positions = np.array([1., 2., 3.])
# velocities = np.array([0., 0., 0.])
# masses = np.array([60., 20., 30.])
# forces = np.array([10., 10., 10.])
# dt = 0.1
# print(sequential_physics(positions,velocities,masses,forces,dt))


#test2 robot stops before the customer
# positions = np.array([2., 2., 2.])
# velocities = np.array([1., 1., 1.])
# masses = np.array([20., 20., 20.])
# forces = np.array([-20., -40., -100.])
# dt = 0.1

# positions = np.zeros(6)
# velocities = np.zeros(6)
# inertias = np.array([5., 4., 3., 2., 1., 0.5])
# torques = np.array([50., 40., 30., 10., 5., 2.5])
# dt = 0.1

# print(vectorized_physics(
#     positions, velocities, inertias, torques, dt
# ))


n = 10_000

positions = np.zeros(n)
velocities = np.zeros(n)
masses = np.full(n, 20.)
forces = np.full(n, 40.)
dt = 0.1

args = (positions, velocities, masses, forces, dt)

p_seq, v_seq = sequential_physics(*args)
p_vec, v_vec = vectorized_physics(*args)

assert np.allclose(p_seq, p_vec)
assert np.allclose(v_seq, v_vec)

T_seq = benchmark(sequential_physics, *args)
T_vec = benchmark(vectorized_physics, *args)

print("Sequential:", T_seq)
print("Vectorized:", T_vec)
print("Speedup:", speedup(T_seq, T_vec))



# print(sequential_physics(positions,velocities,masses,forces,dt))
# print(vectorized_physics(positions,velocities,masses,forces,dt))