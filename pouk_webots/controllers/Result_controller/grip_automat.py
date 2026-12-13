from grip_funct import Gripper
from init_controller import step
from transitions import Machine

class GripperAutomat():
    def __init__(self):
        self.grip = Gripper()

        self.states = ['open', 'closed', 'detached']

        self.transitions = [
            {'trigger': 'close_grip', 'source': 'open', 'dest': 'closed',
             'before': 'close_fingers'},

            {'trigger': 'open_grip', 'source': 'closed', 'dest': 'open',
             'before': 'open_fingers'},

            {'trigger': 'detach_grip', 'source': 'closed', 'dest': 'detached',
             'before': 'close_fingers'},

            {'trigger': 'open_grip', 'source': 'detached', 'dest': 'open',
             'before': 'open_fingers'},
        ]

        # логирование переходов: в каждый переход добавляем after-колбэк,
        # печатающий [имя автомата] из какого состояния в какое
        for t in self.transitions:
            log = self._make_transition_log(t['source'], t['dest'])
            t['after'] = [log, t['after']] if t.get('after') else log

        # model=self: before-колбэки ищутся в этом классе
        self.machine = Machine(self, states=self.states, transitions=self.transitions,
                               initial='closed', ignore_invalid_triggers=True)

    # ---------- логирование переходов ----------
    def _make_transition_log(self, source, dest):
        def log_transition(*args, **kwargs):
            print(f"[{type(self).__name__}] переход: {source} -> {dest}")
        return log_transition

    # ---------- before-колбэки ----------
    def open_fingers(self):
        self.grip.open_Gripper()      # открывает пальцы, отпирает connector, ждёт датчики

    def close_fingers(self):
        self.grip.close_Gripper()

    # ---------- внешний интерфейс ----------
    def do_open(self):
        self.open_grip()              # closed/detached -> open

    def do_close(self):
        self.close_grip()             # open -> closed
        if self.state == 'closed' and self.grip.grab():
            self.detach_grip()        # closed -> detached (деталь захвачена, connector заперт)

    def get_state(self):
        return self.state
    
    def debug_lock(self):
        """Возвращает состояние полей коннектора (без вывода в консоль)."""
        if self.grip_node is None:
            return None
        fields = {}
        for name in ("isLocked", "autoLock"):
            f = self.grip_node.getField(name)
            fields[name] = f.getSFBool() if f is not None else None
        return fields
