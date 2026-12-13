from init_controller import step
from mobile_funct import Mobile
from mobile_strategy import Strategy
import math
from transitions import Machine 

class MobileAutomat():
    def __init__(self):
        self.mob = Mobile()
        self.strategy = Strategy()

        self.states = ['base', 'move_to_printer', 'printer', 'move_to_ware', 'ware', 'move_to_base', 'stop']

        self.transitions = [
            {'trigger': 'moving_to_tasks', 'source': 'base', 'dest': 'move_to_printer',
             'after': 'move_to_target'},
            {'trigger': 'stop_moving', 'source': 'move_to_printer', 'dest': 'printer'},

            {'trigger': 'moving_to_tasks', 'source': 'printer', 'dest': 'move_to_ware',
             'after': 'move_to_target'},
            {'trigger': 'stop_moving', 'source': 'move_to_ware', 'dest': 'ware'},

            {'trigger': 'start_moving', 'source': 'ware', 'dest': 'move_to_base',
             'after': 'move_to_base'},
            {'trigger': 'stop_moving', 'source': 'move_to_base', 'dest': 'base'},

            {'trigger': 'interupted', 'source': 'move_to_printer', 'dest': 'move_to_base',
             'after': 'move_to_base'},
            {'trigger': 'interupted', 'source': 'move_to_ware', 'dest': 'move_to_base',
             'after': 'move_to_base'},
            {'trigger': 'interupted', 'source': 'move_to_base', 'dest': 'stop',
             'after': 'stop_robot'},
        ]

        # логирование переходов: в каждый переход добавляем after-колбэк,
        # печатающий [имя автомата] из какого состояния в какое
        for t in self.transitions:
            log = self._make_transition_log(t['source'], t['dest'])
            t['after'] = [log, t['after']] if t.get('after') else log

        self.machine = Machine(self, states=self.states, transitions=self.transitions,
                        initial='base', ignore_invalid_triggers=True)

    # ---------- логирование переходов ----------
    def _make_transition_log(self, source, dest):
        def log_transition(*args, **kwargs):
            print(f"[{type(self).__name__}] переход: {source} -> {dest}")
        return log_transition
        
    def move_to_target(self, x, y):
        self.target = (x, y)
        x_mob, y_mob = self.mob.location()
        self.route = self.strategy.plan(
            self.strategy.nearest_node(x_mob, y_mob),
            self.strategy.nearest_node(x, y))
        self.done = self.move_path(self.route)

    def move_to_base(self, *args, **kwargs):
        x_mob, y_mob = self.mob.location()
        self.route = self.strategy.plan(
            self.strategy.nearest_node(x_mob, y_mob), "A")
        self.done = self.move_path(self.route)

    def stop_robot(self, *args, **kwargs):
        self.mob.stop()

    # ---------- движение ----------
    def move_path(self, route):
        for point in route:
            self.mob.to_point(point[0], point[1])
        return True

    # ---------- внешний интерфейс ----------
    def moving_to_base(self):
        self.start_moving()            # ware -> move_to_base (before: move_to_base)
        self._finish_move()

    def go_to(self, x, y):
        self.moving_to_tasks(x, y)     # -> move_to_* (before: move_to_target)
        self._finish_move()

    def _finish_move(self):
        self.stop_moving()             # before: drive_route, затем -> printer/ware/base
        if not self.done:
            self.interupted()          # -> move_to_base или stop

    def get_state(self):
        return self.state
