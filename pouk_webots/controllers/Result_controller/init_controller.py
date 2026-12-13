from controller import Supervisor
import sys

TIME_STEP = 32
robot = Supervisor()
robot_node = robot.getSelf()
timestep = int(robot.getBasicTimeStep())
translation_field = robot_node.getField("translation")
rotation_field = robot_node.getField("rotation")

if robot_node is None:
    sys.exit(1)

def step():
    if robot.step(TIME_STEP) == -1:
        sys.exit(0)