"""Автоматы компонентов комплекса (вариант А) и таблица событий. Версия 1 — без исхода у отказа руки (намеренно, см. 3.8)."""
import os


class Aut:
    def __init__(self, name, short, states, init, marked):
        self.name, self.short, self.states, self.init, self.marked = name, short, list(states), init, set(marked)
        self.trans, self.notes, self.loops = {}, {}, []
        self.desc = {}

    def t(self, src, ev, dst, note=""):
        assert src in self.states and dst in self.states, (self.name, src, dst)
        assert (src, ev) not in self.trans, (self.name, src, ev)
        self.trans[(src, ev)] = dst
        self.notes[(src, ev)] = note

    def loop(self, srcs, ev, note=""):
        """Событие разрешено только в srcs и не меняет состояние (физическая связь с другим автоматом)."""
        srcs = list(srcs)
        for s in srcs:
            assert s in self.states, (self.name, s)
            self.trans[(s, ev)] = s
        self.loops.append((srcs, ev, note))

    @property
    def alphabet(self):
        return {e for (_, e) in self.trans}


# Таблица событий: имя -> (управляемое, наблюдаемое, механизм предотвращения, источник сигнала)
EVENTS = {
    "start": (False, True, "—", "команда оператора; контроллер читает признак пуска"),
    "estop_lost": (False, True, "—", "отсутствие сигнала разрешения 3 шага подряд: T_обн = 3·32 + 32 = 128 мс (2.2)"),
    "estop_restored": (False, True, "—", "сигнал разрешения снова приходит каждый шаг (2.2)"),
    "deadline": (False, True, "—", "robot.getTime() − t_start ≥ 180 с (2.1)"),
    "c_go_pick": (True, True, "не вызывать DriveTo(AT_PICK_POSE): не выставлять v на колёса wheel1…wheel4", "команда супервизора, журнал"),
    "c_go_unload": (True, True, "не вызывать DriveTo(AT_UNLOAD_POSE)", "команда супервизора, журнал"),
    "c_stop": (True, True, "не выдавать команду торможения (допускать запрет только в состояниях, где она не нужна)", "команда супервизора, журнал"),
    "at_pick": (False, True, "—", "эталонные координаты: |dx|,|dy| ≤ 0,02 м, |dyaw| ≤ 0,03 рад, |v| < 0,01 м/с (2.4)"),
    "at_unload": (False, True, "—", "эталонные координаты: |dx| ≤ 0,02 м, |dy| ≤ 0,05 м, |dyaw| ≤ 0,05 рад, |v| < 0,01 м/с (2.4)"),
    "collision": (False, False, "—", "в сцене нет контактного датчика платформы; косвенный признак (остановка колёс при ненулевой команде) не проверен"),
    "c_arm_to_pre": (True, True, "не подавать цели ik_num и setPosition руке (Manipulator.step)", "команда супервизора, журнал"),
    "c_arm_approach": (True, True, "то же", "команда супервизора, журнал"),
    "c_arm_carry": (True, True, "то же", "команда супервизора, журнал"),
    "c_arm_to_place": (True, True, "то же", "команда супервизора, журнал"),
    "pre_done": (False, True, "—", "arm1sensor…arm5sensor в пределах 0,05 рад от цели (2.4)"),
    "appr_done": (False, True, "—", "то же"),
    "carry_done": (False, True, "—", "то же; допуск 0,05 рад"),
    "place_done": (False, True, "—", "то же"),
    "arm_fault": (False, True, "—", "угол звена не меняется при ненулевой команде 3 шага или ik_num не сошлась (2.2)"),
    "c_close": (True, True, "не выдавать setPosition пальцам на смыкание", "команда супервизора, журнал"),
    "c_open": (True, True, "не выдавать setPosition пальцам на раскрытие", "команда супервизора, журнал"),
    "grasp_ok": (False, True, "—", "finger::leftsensor и rightsensor остановились на 0,020 ± 0,002 м (2.4)"),
    "grasp_miss": (False, True, "—", "ход пальцев вне 0,020 ± 0,002 м, в том числе смыкание до нуля (2.1)"),
    "opened": (False, True, "—", "оба датчика пальцев ≥ 0,023 м при разжатии без изделия"),
    "placed": (False, True, "—", "пальцы раскрылись; изделие на столе: эталонные координаты z 0,23–0,27 м, скорость < 0,01 м/с (2.1)"),
    "dropped_on_release": (False, True, "—", "пальцы раскрылись; изделие вне стола: эталонные координаты z < 0,15 м"),
    "placed_bad": (False, True, "—", "пальцы раскрылись у стола, но изделие вне области 2.1 или лежит (z вне 0,23–0,27 м): эталонные координаты"),
    "regrasp_ok": (False, True, "—", "повторный захват изделия со стола: пальцы остановились на 0,020 ± 0,002 м"),
    "item_lost": (False, True, "—", "ход пальцев ушёл с 0,020 м при команде удержания или z изделия < 0,15 м вне стола"),
    "item_fell": (False, True, "—", "эталонные координаты: изделие вышло из области стола или z < 0,15 м после placed"),
    "obstacle_appears": (False, True, "—", "ультразвуковое расстояние спереди/сбоку ≤ d_stop (0,10 или 0,06 м, 2.6)"),
    "obstacle_cleared": (False, True, "—", "расстояние снова > d_stop"),
    "us_lost": (False, True, "—", "нет обновления ультразвука 3 периода: T_обн = 3·128 + 32 = 416 мс (2.2)"),
    "us_restored": (False, True, "—", "обновления возобновились"),
    "us_blind": (False, False, "—", "датчик залип на максимуме lookupTable (0,5 м): выглядит как свободная зона; признака в сцене нет"),
    "cam_lost": (False, True, "—", "нет кадра 3 шага подряд: T_обн = 128 мс (2.2)"),
    "cam_restored": (False, True, "—", "кадры возобновились"),
    "mission_done": (True, True, "не писать MISSION_DONE в журнал", "запись супервизора, журнал"),
    "mission_failed": (True, True, "не писать MISSION_FAILED", "запись супервизора, журнал"),
}


def build_plant(ver=2):
    # ---- Платформа ----
    P = Aut("Платформа", "P", ["AT_START", "MOVING_TO_PICK", "STOPPED_TO_PICK", "AT_PICK", "MOVING_TO_UNLOAD", "STOPPED_TO_UNLOAD", "AT_UNLOAD"],
            "AT_START", ["AT_START", "AT_PICK", "AT_UNLOAD", "STOPPED_TO_PICK", "STOPPED_TO_UNLOAD"])
    P.desc = {
        "AT_START": "на стартовой площадке, стоит", "MOVING_TO_PICK": "едет к позиции захвата (DriveTo, T2–T3)",
        "STOPPED_TO_PICK": "остановлена на пути к захвату (по команде или по потере разрешения)", "AT_PICK": "стоит в AT_PICK_POSE",
        "MOVING_TO_UNLOAD": "едет к зоне разгрузки (T6)", "STOPPED_TO_UNLOAD": "остановлена на пути к разгрузке",
        "AT_UNLOAD": "стоит в AT_UNLOAD_POSE",
    }
    P.t("AT_START", "c_go_pick", "MOVING_TO_PICK")
    P.t("STOPPED_TO_PICK", "c_go_pick", "MOVING_TO_PICK", "повторный пуск после остановки")
    P.t("MOVING_TO_PICK", "at_pick", "AT_PICK")
    P.t("MOVING_TO_PICK", "c_stop", "STOPPED_TO_PICK")
    P.t("MOVING_TO_PICK", "estop_lost", "STOPPED_TO_PICK", "приводы останавливаются по потере сигнала (2.2)")
    P.t("AT_PICK", "c_go_unload", "MOVING_TO_UNLOAD")
    P.t("STOPPED_TO_UNLOAD", "c_go_unload", "MOVING_TO_UNLOAD", "повторный пуск после остановки")
    P.t("MOVING_TO_UNLOAD", "at_unload", "AT_UNLOAD")
    P.t("MOVING_TO_UNLOAD", "c_stop", "STOPPED_TO_UNLOAD")
    P.t("MOVING_TO_UNLOAD", "estop_lost", "STOPPED_TO_UNLOAD", "приводы останавливаются по потере сигнала (2.2)")
    P.t("MOVING_TO_PICK", "collision", "STOPPED_TO_PICK", "контакт останавливает платформу; возможен только при слепом ультразвуке (связь с «Восприятие»)")
    P.t("MOVING_TO_UNLOAD", "collision", "STOPPED_TO_UNLOAD", "то же")
    P.loop(["AT_START", "STOPPED_TO_PICK", "AT_PICK", "STOPPED_TO_UNLOAD", "AT_UNLOAD"], "estop_lost", "стоящая платформа остаётся стоять; событие нужно для синхронизации с каналом и рукой")
    P.loop(["AT_PICK"], "c_arm_to_pre", "рука идёт к стеллажу, только если платформа у стеллажа (досягаемость)")
    P.loop(["AT_PICK"], "c_arm_approach", "то же")
    P.loop(["AT_UNLOAD"], "c_arm_to_place", "рука идёт к столу, только если платформа у стола")
    P.loop(["AT_PICK"], "grasp_ok", "взять можно только у стеллажа")
    P.loop(["AT_UNLOAD"], "placed", "поставить на стол можно только у стола")
    P.loop(["AT_UNLOAD"], "placed_bad", "то же")
    P.loop(["AT_UNLOAD"], "regrasp_ok", "повторно взять изделие со стола можно только у стола")

    # ---- Манипулятор ----
    A = Aut("Манипулятор", "A", ["Q0", "MOV_PRE", "PRE", "MOV_APPR", "GRASP", "MOV_CARRY", "MOV_PLACE", "PLACE", "STOPPED", "FAULT"], "Q0", ["Q0"])
    A.desc = {
        "Q0": "поза переноса q_carry (с грузом или без)", "MOV_PRE": "движется в позу захода (0,10 м до изделия)",
        "PRE": "в позе захода", "MOV_APPR": "движется на последние 0,10 м к изделию (≤ 0,10 м/с, 2.6)", "GRASP": "инструмент у изделия",
        "MOV_CARRY": "возвращается в позу переноса (подъём 0,03 м, отвод, возврат)", "MOV_PLACE": "движется к позе выгрузки над столом",
        "PLACE": "в позе выгрузки", "STOPPED": "остановлена по потере разрешения (ARM_HOLD)", "FAULT": "отказ руки: датчик звена или ik_num",
    }
    A.t("Q0", "c_arm_to_pre", "MOV_PRE")
    A.t("MOV_PRE", "pre_done", "PRE")
    A.t("PRE", "c_arm_approach", "MOV_APPR")
    A.t("MOV_APPR", "appr_done", "GRASP")
    for s in ("PRE", "GRASP", "PLACE", "STOPPED"):
        A.t(s, "c_arm_carry", "MOV_CARRY")
    if ver >= 2:
        A.t("FAULT", "c_arm_carry", "MOV_CARRY", "исход отказа: повторная команда возврата в позу переноса; при повторном отказе снова FAULT")
    A.t("GRASP", "c_arm_to_pre", "MOV_PRE", "отвод на заход (0,10 м) при промахе: recovery GraspItem (2.4)")
    A.t("MOV_CARRY", "carry_done", "Q0")
    A.t("Q0", "c_arm_to_place", "MOV_PLACE")
    A.t("MOV_PLACE", "place_done", "PLACE")
    for s in ("MOV_PRE", "MOV_APPR", "MOV_CARRY", "MOV_PLACE"):
        A.t(s, "estop_lost", "STOPPED", "рука останавливается (setVelocity(0))")
        A.t(s, "arm_fault", "FAULT")
    A.loop(["Q0", "PRE", "GRASP", "PLACE", "STOPPED", "FAULT"], "estop_lost", "неподвижная рука остаётся на месте")
    A.loop(["GRASP"], "grasp_ok", "взять можно только инструментом у изделия")
    A.loop(["PLACE"], "placed", "поставить можно только из позы выгрузки")
    A.loop(["PLACE"], "placed_bad", "то же")
    A.loop(["PLACE"], "regrasp_ok", "повторно взять изделие со стола можно только из позы выгрузки (recovery UnloadToTable, 2.4)")
    A.loop([s for s in A.states if s != "PLACE"], "dropped_on_release", "изделие падает, если пальцы раскрылись не в позе выгрузки")

    # ---- Захват ----
    G = Aut("Захват", "G", ["OPEN", "CLOSING", "HOLDING", "CLOSED_EMPTY", "OPENING", "RELEASING"], "OPEN", ["OPEN", "HOLDING"])
    G.desc = {
        "OPEN": "пальцы открыты (0,025 м каждый)", "CLOSING": "пальцы смыкаются", "HOLDING": "пальцы остановились на изделии (0,020 м)",
        "CLOSED_EMPTY": "пальцы сомкнуты без изделия (промах)", "OPENING": "пальцы раскрываются без изделия",
        "RELEASING": "пальцы раскрываются, изделие отпускается",
    }
    G.t("OPEN", "c_close", "CLOSING")
    G.t("CLOSING", "grasp_ok", "HOLDING")
    G.t("CLOSING", "regrasp_ok", "HOLDING", "повторный захват со стола")
    G.t("CLOSING", "grasp_miss", "CLOSED_EMPTY")
    G.t("HOLDING", "c_open", "RELEASING")
    G.t("CLOSED_EMPTY", "c_open", "OPENING")
    G.t("OPENING", "opened", "OPEN")
    G.t("RELEASING", "placed", "OPEN", "отпускание в позе выгрузки у стола")
    G.t("RELEASING", "placed_bad", "OPEN", "изделие поставлено, но вне области или лежит")
    G.t("RELEASING", "dropped_on_release", "OPEN", "отпускание вне позы выгрузки")
    G.t("HOLDING", "item_lost", "CLOSED_EMPTY", "изделие выскользнуло")

    # ---- Восприятие ----
    V = Aut("Восприятие", "V", [f"{c}/{u}" for c in ("CAM_OK", "CAM_LOST") for u in ("US_CLEAR", "US_OBSTACLE", "US_LOST", "US_BLIND")],
            "CAM_OK/US_CLEAR", [f"{c}/{u}" for c in ("CAM_OK", "CAM_LOST") for u in ("US_CLEAR", "US_OBSTACLE", "US_LOST", "US_BLIND")])
    V.desc = {"CAM_OK": "камера отдаёт кадры", "CAM_LOST": "камера пропала (обнаружено за 128 мс)", "US_CLEAR": "ультразвук исправен, препятствий нет",
              "US_OBSTACLE": "ультразвук видит препятствие ближе d_stop", "US_LOST": "ультразвук пропал (обнаружено за 416 мс)",
              "US_BLIND": "ультразвук залип на максимуме: не видит, но признака нет"}
    for c in ("CAM_OK", "CAM_LOST"):
        V.t(f"{c}/US_CLEAR", "obstacle_appears", f"{c}/US_OBSTACLE")
        V.t(f"{c}/US_OBSTACLE", "obstacle_cleared", f"{c}/US_CLEAR")
        V.t(f"{c}/US_CLEAR", "us_lost", f"{c}/US_LOST")
        V.t(f"{c}/US_OBSTACLE", "us_lost", f"{c}/US_LOST")
        V.t(f"{c}/US_LOST", "us_restored", f"{c}/US_CLEAR")
        V.t(f"{c}/US_CLEAR", "us_blind", f"{c}/US_BLIND", "необнаружимый отказ")
        V.t(f"{c}/US_OBSTACLE", "us_blind", f"{c}/US_BLIND", "необнаружимый отказ")
    for u in ("US_CLEAR", "US_OBSTACLE", "US_LOST", "US_BLIND"):
        V.t(f"CAM_OK/{u}", "cam_lost", f"CAM_LOST/{u}")
        V.t(f"CAM_LOST/{u}", "cam_restored", f"CAM_OK/{u}")
    V.loop([f"{c}/US_BLIND" for c in ("CAM_OK", "CAM_LOST")], "collision", "платформа сталкивается только когда ультразвук слеп незаметно (2.6: при обнаруженном отказе путь вслепую 0,136 м меньше запаса)")
    # ---- Предмет ----
    I = Aut("Изделие", "I", ["ON_SHELF", "HELD", "ON_TABLE", "ON_TABLE_BAD", "DROPPED"], "ON_SHELF", ["ON_SHELF", "HELD", "ON_TABLE", "ON_TABLE_BAD", "DROPPED"])
    I.desc = {"ON_SHELF": "стоит на столике стеллажа", "HELD": "в пальцах", "ON_TABLE": "стоит на столе зоны разгрузки в области 2.1", "ON_TABLE_BAD": "на столе, но вне области или лежит", "DROPPED": "упало вне стола (пол)"}
    I.t("ON_SHELF", "grasp_ok", "HELD")
    I.t("HELD", "placed", "ON_TABLE")
    I.t("HELD", "placed_bad", "ON_TABLE_BAD")
    I.t("ON_TABLE_BAD", "regrasp_ok", "HELD", "повторный захват для перестановки")
    I.t("ON_TABLE_BAD", "item_fell", "DROPPED")
    I.t("HELD", "dropped_on_release", "DROPPED")
    I.t("HELD", "item_lost", "DROPPED")
    I.t("ON_TABLE", "item_fell", "DROPPED", "изделие упало со стола или опрокинулось")
    I.loop(["ON_TABLE"], "mission_done", "успех можно записать, только если изделие на столе (R5)")
    # ---- Срок и исход ----
    M = Aut("Миссия (срок и исход)", "M", ["IDLE", "RUN", "LATE", "DONE", "FAIL"], "IDLE", ["DONE", "FAIL"])
    M.desc = {"IDLE": "ожидание команды пуска", "RUN": "миссия идёт, срок не истёк", "LATE": "срок 180 с истёк", "DONE": "исход MISSION_DONE", "FAIL": "исход MISSION_FAILED"}
    M.t("IDLE", "start", "RUN")
    M.t("RUN", "deadline", "LATE")
    M.t("RUN", "mission_done", "DONE")
    M.t("RUN", "mission_failed", "FAIL")
    M.t("LATE", "mission_failed", "FAIL")
    # ---- Канал разрешения ----
    C = Aut("Канал разрешения", "C", ["OK", "LOST"], "OK", ["OK", "LOST"])
    C.desc = {"OK": "сигнал разрешения есть", "LOST": "сигнал пропал"}
    C.t("OK", "estop_lost", "LOST")
    C.t("LOST", "estop_restored", "OK")
    return [M, C, P, A, G, V, I]


def build_resource():
    R = Aut("Право на движение", "R", ["FREE", "BUSY_P", "BUSY_A"], "FREE", ["FREE"])
    R.desc = {"FREE": "ни платформа, ни рука не движутся", "BUSY_P": "движется платформа", "BUSY_A": "движется рука"}
    for e in ("c_go_pick", "c_go_unload"):
        R.t("FREE", e, "BUSY_P")
    for e in ("at_pick", "at_unload", "c_stop", "collision"):
        R.t("BUSY_P", e, "FREE")
    for e in ("c_arm_to_pre", "c_arm_approach", "c_arm_carry", "c_arm_to_place"):
        R.t("FREE", e, "BUSY_A")
    for e in ("pre_done", "appr_done", "carry_done", "place_done", "arm_fault"):
        R.t("BUSY_A", e, "FREE")
    R.t("BUSY_P", "estop_lost", "FREE")
    R.t("BUSY_A", "estop_lost", "FREE")
    R.loop(["FREE"], "estop_lost")
    return R


def write_markdown(plant, res, path):
    out = []
    for a in plant + [res]:
        out.append(f"**Автомат «{a.name}»** (`{a.short}`), начальное состояние `{a.init}`\n")
        out.append("| Состояние | Расшифровка | Маркировано |\n|---|---|---|")
        for s in a.states:
            key = s.split("/")
            d = a.desc.get(s) or "; ".join(a.desc[k] for k in key if k in a.desc)
            out.append(f"| `{s}` | {d} | {'да' if s in a.marked else 'нет'} |")
        out.append("")
        out.append("| Из состояния | Событие | В состояние | Комментарий (физическая связь) |\n|---|---|---|---|")
        for (s, e), d in a.trans.items():
            if s == d and any(s in srcs and e == ev for srcs, ev, _ in a.loops):
                continue
            out.append(f"| `{s}` | `{e}` | `{d}` | {a.notes[(s, e)]} |")
        for srcs, ev, note in a.loops:
            out.append(f"| {', '.join('`'+s+'`' for s in srcs)} | `{ev}` | то же (петля) | {note} |")
        out.append("")
    with open(path, "w", encoding="utf8") as f:
        f.write("\n".join(out))


LAYOUT = {
    "M": {"IDLE": (0, 0), "RUN": (1, 0), "LATE": (2, 0.6), "DONE": (2, -0.6), "FAIL": (3, 0)},
    "P": {"AT_START": (0, 0), "MOVING_TO_PICK": (1, 0), "STOPPED_TO_PICK": (1, 1.1), "AT_PICK": (2, 0),
          "MOVING_TO_UNLOAD": (3, 0), "STOPPED_TO_UNLOAD": (3, 1.1), "AT_UNLOAD": (4, 0)},
    "A": {"Q0": (0, 0), "MOV_PRE": (1, 0.9), "PRE": (2, 0.9), "MOV_APPR": (3, 0.9), "GRASP": (4, 0.9),
          "MOV_CARRY": (2, -0.3), "MOV_PLACE": (1, -1.3), "PLACE": (3, -1.4), "STOPPED": (4, -0.1), "FAULT": (4.3, -0.9)},
    "G": {"OPEN": (0, 0), "CLOSING": (1, 0), "HOLDING": (2, 0.9), "CLOSED_EMPTY": (2, -0.9), "RELEASING": (3, 0.9), "OPENING": (3, -0.9)},
    "I": {"ON_SHELF": (0, 0), "HELD": (1, 0), "ON_TABLE": (2, 1.0), "ON_TABLE_BAD": (2, 0.0), "DROPPED": (3, 0.5)},
}
SKIP = {"A": {"estop_lost", "arm_fault", "dropped_on_release", "grasp_ok", "placed"}, "P": {"estop_lost", "collision"},
        "G": {"dropped_on_release"}, "I": set(), "M": set()}
NOTE = {
    "A": "не показаны переходы по estop_lost (из любого движения в STOPPED) и arm_fault (из любого движения в FAULT)",
    "P": "не показаны estop_lost (из MOVING_* в STOPPED_*) и collision (из MOVING_* в STOPPED_*, только при US_BLIND)",
    "G": "dropped_on_release: RELEASING -> OPEN, как placed (вне позы выгрузки)",
}


def draw(plant, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyArrowPatch
    by = {a.short: a for a in plant}
    order = ["M", "P", "A", "G", "I", "V"]
    fig, axes = plt.subplots(3, 2, figsize=(17, 14))
    for ax, k in zip(axes.flat, order):
        a = by[k]
        ax.set_title(f"{a.name} ({len(a.states)} состояний)", fontsize=13)
        ax.set_axis_off()
        if k == "V":
            us = ["US_CLEAR", "US_OBSTACLE", "US_LOST", "US_BLIND"]
            pos = {f"{c}/{u}": (i, 0.8 if c == "CAM_OK" else -0.8) for c in ("CAM_OK", "CAM_LOST") for i, u in enumerate(us)}
        else:
            pos = LAYOUT[k]
        xs = [p[0] for p in pos.values()]
        ys = [p[1] for p in pos.values()]
        ax.set_xlim(min(xs) - 0.6, max(xs) + 0.6)
        ax.set_ylim(min(ys) - 0.6, max(ys) + 0.6)
        for s, (x, y) in pos.items():
            ax.text(x, y, s.replace("/", "\n"), ha="center", va="center", fontsize=8,
                    bbox=dict(boxstyle="round,pad=0.35", fc="#dff0d8" if s in a.marked else "#f2f2f2", ec="black", lw=2.5 if s == a.init else 0.8), zorder=3)
        edges = {}
        for (s, e), d in a.trans.items():
            if s == d or e in SKIP.get(k, set()):
                continue
            edges.setdefault((s, d), []).append(e)
        if k == "V":
            # показываем одну колонку-образец: переходы по ультразвуку в верхнем ряду и по камере вертикально
            edges = {(s, d): ev for (s, d), ev in edges.items() if (s.startswith("CAM_OK") and d.startswith("CAM_OK")) or s.split("/")[1] == d.split("/")[1]}
        for (s, d), evs in edges.items():
            (x0, y0), (x1, y1) = pos[s], pos[d]
            dx, dy = x1 - x0, y1 - y0
            rev = (d, s) in edges
            span = abs(dx) > 1.01
            my0 = (y0 + y1) / 2
            sy = 1 if my0 >= 0 else -1
            if abs(dx) < 1e-9:
                rad = (0.3 if k == "V" else 0.6) if rev else 0.0
            elif rev:
                rad = -sy * 0.3
            elif span:
                rad = -sy * (1 if dx > 0 else -1) * 0.3
            else:
                rad = 0.0
            ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), connectionstyle=f"arc3,rad={rad}", arrowstyle="-|>", mutation_scale=10,
                                         shrinkA=28, shrinkB=28, lw=0.8, color="#555555", zorder=1))
            ax.text((x0 + x1) / 2 + 0.5 * rad * dy, my0 - 0.5 * rad * dx + (0.06 if rad == 0 else 0), "\n".join(evs), fontsize=6.5,
                    ha="center", va="bottom" if rad == 0 or (-0.5 * rad * dx) * sy >= 0 else "top", color="#1f3f8f", zorder=4,
                    bbox=dict(fc="white", ec="none", pad=0.5, alpha=0.8))
        if k == "V":
            ax.text(0.01, 0.0, "Показано: ультразвук (верхний ряд, CAM_OK) и камера (по столбцам); для CAM_LOST переходы ультразвука те же.\nus_blind допустим из US_CLEAR и US_OBSTACLE, возврата нет; collision разрешён только в US_BLIND.", transform=ax.transAxes, fontsize=7)
        elif k in NOTE:
            ax.text(0.01, 0.0, NOTE[k], transform=ax.transAxes, fontsize=7)
    fig.suptitle("Рис. 3. Автоматы компонентов (зелёные состояния маркированы, жирная рамка: начальное)", fontsize=14)
    fig.tight_layout()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    fig.savefig(path, dpi=110)


def write_events(shared, path):
    """Таблица классификации событий (3.2) и таблица общих событий (3.3) в виде markdown."""
    L = ["| Событие | Σc / Σuc | Механизм предотвращения | Σo / Σuo | Источник сигнала |", "|---|---|---|---|---|"]
    for e, (c, o, mech, src) in EVENTS.items():
        L.append(f"| `{e}` | {'управляемое' if c else 'неуправляемое'} | {mech} | {'набл.' if o else 'ненабл.'} | {src} |")
    L += ["", "| Общее событие | Автоматы |", "|---|---|"]
    for e in sorted(shared):
        if len(shared[e]) > 1:
            L.append(f"| `{e}` | {', '.join(shared[e])} |")
    with open(path, "w", encoding="utf8") as f:
        f.write("\n".join(L) + "\n")


def draw_trace(plant, init, trace, path):
    """Кратчайшая трасса в блокировку: строки — автоматы, столбцы — шаги, ячейка — состояние, цветом отмечены изменения."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cols = [init] + [y for _, y in trace]
    evs = [""] + [e for e, _ in trace]
    fig, ax = plt.subplots(figsize=(11, 4.2))
    ax.set_xlim(0, len(cols))
    ax.set_ylim(0, len(plant) + 1)
    ax.axis("off")
    for j, (x, e) in enumerate(zip(cols, evs)):
        ax.text(j + 0.5, len(plant) + 0.55, f"шаг {j}" + (f"\n{e}" if e else "\nначало"), ha="center", va="center", fontsize=9, color="#1f3b8a")
        for i, a in enumerate(plant):
            changed = j > 0 and x[i] != cols[j - 1][i]
            last = j == len(cols) - 1
            fc = "#ffd9d9" if (last and a.short == "A") else ("#fff1c2" if changed else "#f4f4f4")
            ax.add_patch(plt.Rectangle((j + 0.04, len(plant) - 1 - i + 0.1), 0.92, 0.8, fc=fc, ec="#888"))
            ax.text(j + 0.5, len(plant) - 1 - i + 0.5, x[i].replace("/", "\n"), ha="center", va="center", fontsize=8)
    for i, a in enumerate(plant):
        ax.text(-0.03, len(plant) - 1 - i + 0.5, a.short, ha="right", va="center", fontsize=10, fontweight="bold")
    ax.set_xlim(-0.3, len(cols))
    ax.set_title("Рис. 4. Кратчайшая трасса в блокировку (версия 1); жёлтым — изменившееся состояние, красным — A=FAULT без исхода", fontsize=10)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)
