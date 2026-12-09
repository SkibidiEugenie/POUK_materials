from grip_funct import Gripper
from init_controller import step
from transitions import Machine

class GripperAutomat():
    def __init__(self):
        self.grip = Gripper()

        self.states = ['open', 'closed', 'detached']

        self.transitions = [
            {'trigger': 'close_grip', 'source': 'open', 'dest': 'closed',
            'before': 'close_Gripper'},

            {'trigger': 'open_grip', 'source': 'closed', 'dest': 'open',
            'before': 'open_Gripper'},

            {'trigger': 'detach_grip', 'source': 'closed', 'dest': 'detached',
            'before': 'close_Gripper'},

            {'trigger': 'open_grip', 'source': 'detached', 'dest': 'open',
            'before': 'close_Gripper'},
        ]

        self.machine = Machine(self.grip, states=self.states, transitions=self.transitions,
                        initial='closed', ignore_invalid_triggers=True)
    
    def open_grip(self):
        self.grip.open_grip()
    
    def close_grip(self):
        self.grip.close_grip()
        if self.grip.detached():
            self.detach_grip()

    def state(self):
        print(self.grip.state)


def main():
    
    grip_automat = GripperAutomat()
    step()
    grip_automat.state()
    grip_automat.open_grip()
    grip_automat.state()
    grip_automat.close_grip()
    grip_automat.state()

    while True:
        step()


main()