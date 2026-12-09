from controller import Supervisor
import math
import sys
import numpy as np

TIME_STEP = 32
robot = Supervisor()
robot_node = robot.getSelf()
timestep = int(robot.getBasicTimeStep())

if robot_node is None:
    print("ОШИБКА: Включите supervisor TRUE!")
    sys.exit(1)

gripper = []

def step():
    if robot.step(TIME_STEP) == -1:
        sys.exit(0)

def init_gripper():
    r = robot.getDevice('finger::right')
    l = robot.getDevice('finger::left')
    if r is None or l is None:
            print(f"ОШИБКА: Не найден схват")
            return False
    r.setVelocity(0.5)
    l.setVelocity(0.5)
    gripper.append(r)
    gripper.append(l)
    return True

def gripperState(state): 
    if state == 0:
        gripper[0].setPosition(0.025)
        gripper[1].setPosition(0.025)
    else:
        gripper[0].setPosition(0)
        gripper[1].setPosition(0)

def main():
    if not init_gripper():
        print("Init not Done")
        return
    gripperState(0)
    
    while True:
        step()
        
main()