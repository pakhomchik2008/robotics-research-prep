import time
from pathlib import Path
import collections
import queue
import threading
import mujoco
import mujoco.viewer

from controller import set_wheel_velocities
from navigation import calculate_target, get_current_heading, heading_error, navigation_controller, inverse_kinematics
from observations import inspect_robot
from tasks import DESTINATIONS, get_destination, get_script

Script1 = [
    'table 1',
    'kitchen',
    'table 1'
]
Script2 = [
    'table 2',
    'kitchen',
    'table 2'
]
Script3 = [
    'table 3',
    'kitchen',
    'table 3'
]
PROJECT_DIR = Path(__file__).resolve().parent
RESTAURANT_SCENE = PROJECT_DIR / "restaurant.xml"
ROBOT_MODEL = PROJECT_DIR / "robot.xml"
ROBOT_START = (0.0, 0.0, 0.0)
# How close to a target site counts as "arrived". Used both to detect arrival
# here and to shut the wheels off inside navigation_controller, so keep it
# as one constant rather than two numbers that can drift apart.
STOP_DISTANCE = 0.6


def load_model(robot_start=ROBOT_START):
    """Drop the waiter robot into the dining room and compile the result."""
    scene = mujoco.MjSpec.from_file(str(RESTAURANT_SCENE))
    robot = mujoco.MjSpec.from_file(str(ROBOT_MODEL))
    frame = scene.worldbody.add_frame(pos=robot_start)
    scene.attach(robot, prefix="robot_", frame=frame)
    return scene.compile()


def read_orders(orders):
    """Read destinations the waiter should visit until the user types 'quit'."""
    while True:
        try:
            order = input("Where to? ").strip().lower()
        except EOFError:
            order = "quit"
        orders.put(order)
        if order in ("quit", "exit"):
            return


def main():
    model = load_model()
    data = mujoco.MjData(model)

    # MjData starts zeroed, so every xpos is (0, 0, 0) until the kinematics run.
    # Without this, the first get_destination() would hand back the origin.
    mujoco.mj_forward(model, data)
    inspect_robot(model)

    r = 0.09   # wheel radius, must match the cylinder size in robot.xml
    L = 0.45   # distance between the two wheels (they sit at y = +/-0.225)

    # Where the robot is driving right now. None means "idle, ready for the next stop".
    target_position = None

    # The robot's to-do list: destination names, served front to back.
    pending = collections.deque()
    # pending.extend(get_script(Script3))
    # print("\nScript:", " -> ".join(pending))

    orders = queue.Queue()
    threading.Thread(target=read_orders, args=(orders,), daemon=True).start()
    print("\nDestinations:", ", ".join(DESTINATIONS))

    # Passive viewer: it only draws. Stepping the physics is this loop's job,
    # which is why nothing here is allowed to block.
    with mujoco.viewer.launch_passive(model, data) as viewer:

        # One pass = one 2 ms tick of control. A whole trip is a few thousand of them.
        while viewer.is_running():

            # 0a. Drain the keyboard inbox every tick, so 'quit' works mid-drive.
            # Appending (not assigning to target_position) is what keeps a typed
            # order from wiping out the stop the robot is already driving to.
            try:
                order = orders.get_nowait()
            except queue.Empty:
                order = None
            if order in ('quit', 'exit'):
                break
            elif order is not None:
                pending.append(order)

            # 0b. when robot is free - just take next order from pending
            if target_position is None and pending:
                destination = pending.popleft()
                try:
                    target_position = get_destination(data, destination)
                except ValueError:
                    print(f"I don't know '{destination}'. Try:", ", ".join(DESTINATIONS))
                else:
                    print(f"On my way to {destination}.")

            # Nothing to do: keep the sim alive so the window stays usable,
            # but hold the wheels at zero.
            if target_position is None:
                set_wheel_velocities(model, data, 0.0, 0.0)
                mujoco.mj_step(model, data)
                viewer.sync()
                time.sleep(model.opt.timestep)
                continue

            # 1. Get current robot position
            current_position = data.body("robot_chassis").xpos[:2].copy()

            # 2. Calculate distance and required heading
            distance_to_target, required_heading = calculate_target(
                current_position,
                target_position
            )

            if distance_to_target < STOP_DISTANCE:
                print("Arrived. Enjoy your meal!")
                target_position = None
                continue

            # 3. Calculate current orientation
            current_heading = get_current_heading(data)

            # 4. Calculate heading error
            angular_error = heading_error(
                current_heading,
                required_heading
            )

            # 5. Calculate desired robot velocities
            v, omega = navigation_controller(
                distance_to_target,
                angular_error,
                K_w=2,
                K_v=0.5,
                stop_distance=STOP_DISTANCE
            )

            # 6. Convert robot velocities into wheel velocities
            left_velocity, right_velocity = inverse_kinematics(
                v, omega, r, L
            )

            # 7. Send commands to actuators
            # The velocity actuators in robot.xml take wheel speed in rad/s.
            set_wheel_velocities(
                model,
                data,
                left_velocity,
                right_velocity
            )

            # 8. Advance simulation
            mujoco.mj_step(model, data)

            viewer.sync()
            # Slow the loop down to roughly real time, otherwise the sim runs
            # as fast as the CPU allows and the robot blurs across the room.
            time.sleep(model.opt.timestep)


if __name__ == "__main__":
    main()