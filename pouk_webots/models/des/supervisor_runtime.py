"""Исполнитель супервизора (раздел 4.8): читает supervisor.json, разрешает или отклоняет команды, принимает события.
Используется контроллером Webots так:
    sup = Supervisor(path)
    if sup.allowed("c_go_pick"): sup.command("c_go_pick"); drive(...)     # команда выдаётся только после allowed()
    sup.observe("at_pick")                                                 # событие из датчиков/эталонных координат
Отклонённые команды и события вне модели пишутся в sup.journal. Только стандартная библиотека.
Самотест: python supervisor_runtime.py"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


class Supervisor:
    def __init__(self, path=None):
        with open(path or os.path.join(HERE, "supervisor.json"), encoding="utf8") as f:
            d = json.load(f)
        self.events = d["events"]
        self.eid = {e: i for i, e in enumerate(self.events)}
        self.ctrl = set(d["controllable"])
        self.rows = [dict(zip(r[0::2], r[1::2])) for r in d["states"]]
        self.marked = set(d["marked"])
        self.state = d["init"]
        self.journal = []                     # (тип, событие, состояние)
        self.violation = False                # наблюдалось событие вне модели

    def allowed(self, event):
        """Можно ли выдать управляемую команду сейчас."""
        ok = event in self.eid and self.eid[event] in self.rows[self.state]
        if not ok:
            self.journal.append(("отклонена", event, self.state))
        return ok

    def command(self, event):
        """Зафиксировать выданную команду (переход состояния). Вызывать только после allowed()."""
        assert event in self.ctrl and self.eid[event] in self.rows[self.state], f"команда {event} не разрешена"
        self.state = self.rows[self.state][self.eid[event]]

    def observe(self, event):
        """Принять неуправляемое событие. Возвращает False, если модель его не допускает (нарушение модели)."""
        k = self.eid.get(event)
        if k is None or k not in self.rows[self.state]:
            self.violation = True
            self.journal.append(("вне модели", event, self.state))
            return False
        self.state = self.rows[self.state][k]
        return True

    def enabled(self):
        """Управляемые команды, разрешённые сейчас."""
        return sorted(self.events[k] for k in self.rows[self.state] if self.events[k] in self.ctrl)

    def finished(self):
        return self.state in self.marked and not self.enabled()


def run(sup, trace):
    """Прогон трассы: команды проходят через allowed(), события через observe(). Возвращает номер отклонённого шага или None."""
    for k, e in enumerate(trace):
        if e in sup.ctrl:
            if not sup.allowed(e):
                return k
            sup.command(e)
        elif not sup.observe(e):
            return k
    return None


PICK = ["start", "c_go_pick", "at_pick", "c_arm_to_pre", "pre_done", "c_arm_approach", "appr_done", "c_close", "grasp_ok"]
NOMINAL = PICK + ["c_arm_carry", "carry_done", "c_go_unload", "at_unload", "c_arm_to_place", "place_done", "c_open", "placed",
                  "c_arm_carry", "carry_done", "mission_done"]
TESTS = [
    ("номинальная миссия (20 событий)", NOMINAL, None),
    ("рука уходит при раскрытии пальцев", PICK + ["c_arm_carry", "carry_done", "c_go_unload", "at_unload", "c_arm_to_place", "place_done", "c_open", "c_arm_carry"], 16),
    ("платформа едет при движении руки", ["start", "c_go_pick", "at_pick", "c_arm_to_pre", "c_go_unload"], 4),
    ("движение при потере разрешения", ["start", "c_go_pick", "estop_lost", "c_go_pick"], 3),
    ("mission_done без выгрузки", ["start", "mission_done"], 1),
    ("движение после столкновения", ["start", "us_blind", "c_go_pick", "collision", "c_go_pick"], 4),
]


def selftest():
    bad = 0
    for name, tr, expect in TESTS:
        s = Supervisor()
        got = run(s, tr)
        ok = got == expect
        bad += not ok
        print(f"{'OK ' if ok else 'ОШИБКА'} {name}: " + ("принята" if got is None else f"отклонено событие {tr[got]} (шаг {got + 1})") + (f"; журнал: {s.journal}" if s.journal else ""))
    return bad


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    sys.exit(1 if selftest() else 0)
