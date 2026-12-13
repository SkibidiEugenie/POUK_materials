from camera_funct import Camera
from init_controller import step
from transitions import Machine

class CameraAutomat():
    def __init__(self):
        self.cam = Camera()
        self.coords = None      # координаты детали относительно камеры
        self.dist = None

        # Sr - поиск, F - деталь обнаружена, D - координаты вычислены
        self.states = ['Sr', 'F', 'D']

        self.transitions = [
            {'trigger': 'detect', 'source': 'Sr', 'dest': 'F',
             'before': 'update_distance'},

            {'trigger': 'lost', 'source': 'F', 'dest': 'Sr',
             'before': 'reset_coords'},

            {'trigger': 'calculated', 'source': 'F', 'dest': 'D',
             'before': 'compute_coords'},

            {'trigger': 'lost', 'source': 'D', 'dest': 'F',
             'before': 'reset_coords'},
        ]

        # логирование переходов: в каждый переход добавляем after-колбэк,
        # печатающий [имя автомата] из какого состояния в какое
        for t in self.transitions:
            log = self._make_transition_log(t['source'], t['dest'])
            t['after'] = [log, t['after']] if t.get('after') else log

        # model=self: before-колбэки ищутся в этом классе
        self.machine = Machine(self, states=self.states, transitions=self.transitions,
                               initial='Sr', ignore_invalid_triggers=True)

    # ---------- логирование переходов ----------
    def _make_transition_log(self, source, dest):
        def log_transition(*args, **kwargs):
            print(f"[{type(self).__name__}] переход: {source} -> {dest}")
        return log_transition

    # ---------- before-колбэки ----------
    def update_distance(self):
        self.dist = self.cam.distance()

    def compute_coords(self):
        self.coords = self.cam.define_coords()

    def reset_coords(self):
        self.coords = None
        self.dist = None

    # ---------- внешний интерфейс ----------
    def scan(self):
        # один шаг опроса камеры: подаёт detect или lost по текущему состоянию
        if self.cam.detected():
            self.detect()          # Sr -> F, в других состояниях игнорируется
        else:
            self.lost()            # F -> Sr или D -> F

    def get_coords(self):
        # F -> D (before: compute_coords), затем возвращаем результат
        self.calculated()
        return self.coords

    def get_state(self):
        return self.state
