from manipulator_funct import Manipulator
from init_controller import step
from transitions import Machine

class ManipulatorAutomat():
    def __init__(self):
        self.manip = Manipulator()
        self.manip.transportationPose()

        self.states = ['transportation_pose', 'gripper_pose', 'place_pose', 'cargo_pose']
        self.transitions = [
            {'trigger': 'to_plate', 'source': 'transportation_pose', 'dest': 'gripper_pose',
            'before': 'takePlate'},
            {'trigger': 'to_transport', 'source': 'gripper_pose', 'dest': 'cargo_pose',
            'before': 'transportationPose'},
            
        ]

        self.machine = Machine(self.manip, states=self.states, transitions=self.transitions,
                        initial='closed', ignore_invalid_triggers=True)

def main():
    manip = Manipulator()
    manip.placePlate((-0.25, -0.05, 0.4))

    while True:
        step()

main()