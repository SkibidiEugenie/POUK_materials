from manipulator_funct import Manipulator
from init_controller import step
from transitions import Machine


class ManipulatorAutomat():
    def __init__(self):
        self.manip = Manipulator()
        self.manip.transportationPose()

        self.states = ['transportation_pose', 'gripper_pose', 'place_pose', 'cargo_pose']

        self.transitions = [
            {'trigger': 'take_plate', 'source': 'transportation_pose', 'dest': 'gripper_pose',
             'before': 'move_to_take'},

            {'trigger': 'have_plate', 'source': 'gripper_pose', 'dest': 'cargo_pose',
             'before': 'move_to_transport'},

            {'trigger': 'place_plate', 'source': 'cargo_pose', 'dest': 'place_pose',
             'before': 'move_to_place'},

            {'trigger': 'no_plate', 'source': 'place_pose', 'dest': 'transportation_pose',
             'before': 'move_to_transport'},

            {'trigger': 'lost_plate', 'source': 'gripper_pose', 'dest': 'gripper_pose'},
            {'trigger': 'lost_plate', 'source': 'place_pose', 'dest': 'place_pose'},
            {'trigger': 'lost_plate', 'source': 'cargo_pose', 'dest': 'transportation_pose',
             'before': 'move_to_transport'},
        ]

        # логирование переходов: в каждый переход добавляем after-колбэк,
        # печатающий [имя автомата] из какого состояния в какое
        for t in self.transitions:
            log = self._make_transition_log(t['source'], t['dest'])
            t['after'] = [log, t['after']] if t.get('after') else log

        # model=self: before-колбэки ищутся в этом классе
        self.machine = Machine(self, states=self.states, transitions=self.transitions,
                               initial='transportation_pose', ignore_invalid_triggers=True)

    # ---------- логирование переходов ----------
    def _make_transition_log(self, source, dest):
        def log_transition(*args, **kwargs):
            print(f"[{type(self).__name__}] переход: {source} -> {dest}")
        return log_transition

    # ---------- before-колбэки ----------
    def move_to_take(self, target):
        self.manip.takePlate(target)

    def move_to_place(self, target):
        self.manip.placePlate(target)

    def move_to_transport(self, *args, **kwargs):
        self.manip.transportationPose()

    # ---------- внешний интерфейс ----------
    def get_state(self):
        return self.state
