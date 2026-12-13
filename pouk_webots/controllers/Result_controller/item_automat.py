from init_controller import step
from transitions import Machine


class Item():
    def __init__(self):
        self.name = "Vase"
        self.location = "3D"      # где сейчас деталь: 3D-печать, в руке, на складе и т.д.
        self.available = True     # False после give_up


class ItemAutomat():
    def __init__(self):
        self.item = Item()

        # 3D - напечатана, Hn - в захвате, St - на складе,
        # Fl - потеряна (упала), Un - недоступна (отказались искать)
        self.states = ['3D', 'Hn', 'St', 'Fl', 'Un']

        self.transitions = [
            {'trigger': 'taken', 'source': '3D', 'dest': 'Hn',
             'before': 'mark_taken'},

            {'trigger': 'placed', 'source': 'Hn', 'dest': 'St',
             'before': 'mark_placed'},

            {'trigger': 'lost', 'source': 'Hn', 'dest': 'Fl',
             'before': 'mark_lost'},

            {'trigger': 'give_up', 'source': 'Fl', 'dest': 'Un',
             'before': 'mark_unavailable'},
        ]

        # логирование переходов: в каждый переход добавляем after-колбэк,
        # печатающий [имя автомата] из какого состояния в какое
        for t in self.transitions:
            log = self._make_transition_log(t['source'], t['dest'])
            t['after'] = [log, t['after']] if t.get('after') else log

        # model=self: before-колбэки ищутся в этом классе
        self.machine = Machine(self, states=self.states, transitions=self.transitions,
                               initial='3D', ignore_invalid_triggers=True)

    # ---------- логирование переходов ----------
    def _make_transition_log(self, source, dest):
        def log_transition(*args, **kwargs):
            print(f"[{type(self).__name__}] переход: {source} -> {dest}")
        return log_transition

    # ---------- before-колбэки ----------
    def mark_taken(self):
        self.item.location = "gripper"

    def mark_placed(self):
        self.item.location = "storage"

    def mark_lost(self):
        self.item.location = "unknown"

    def mark_unavailable(self):
        self.item.available = False

    # ---------- внешний интерфейс ----------
    def get_state(self):
        return self.state
