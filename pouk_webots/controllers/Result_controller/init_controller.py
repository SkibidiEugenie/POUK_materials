from controller import Supervisor
import sys

TIME_STEP = 32
robot = Supervisor()
robot_node = robot.getSelf()
timestep = int(robot.getBasicTimeStep())

if robot_node is None:
    print("ОШИБКА: Включите supervisor TRUE!")
    sys.exit(1)

def step():
    if robot.step(TIME_STEP) == -1:
        sys.exit(0)