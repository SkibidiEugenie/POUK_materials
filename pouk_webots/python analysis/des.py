"""Раздел 3: ДЭС-модель комплекса (вариант А), параллельная композиция и проверка неблокируемости.
Запуск: python des.py     (стандартная библиотека; рисунок рис. 3 строится, если установлен matplotlib)
Вывод: des_вывод.txt (числа раздела 3.8), automata.md (таблицы разделов 3.1-3.4), ../../figures/fig_automata.png.
Автоматы описаны в automata.py; здесь только композиция, неблокируемость и вывод."""
import os
import sys
from collections import deque
from math import ceil, log2, prod

from automata import build_plant, build_resource, EVENTS

HERE = os.path.dirname(os.path.abspath(__file__))


def compose(auts):
    """Синхронная композиция: событие общее для автоматов, у которых оно в алфавите; остальные стоят на месте.
    Возвращает (init, граф: состояние -> [(событие, состояние)])."""
    alph = [a.alphabet for a in auts]
    events = sorted(set().union(*alph))
    init = tuple(a.init for a in auts)
    graph, queue = {init: []}, deque([init])
    while queue:
        x = queue.popleft()
        for e in events:
            nxt, ok = list(x), True
            for i, a in enumerate(auts):
                if e in alph[i]:
                    d = a.trans.get((x[i], e))
                    if d is None:
                        ok = False
                        break
                    nxt[i] = d
            if not ok:
                continue
            y = tuple(nxt)
            graph[x].append((e, y))
            if y not in graph:
                graph[y] = []
                queue.append(y)
    return init, graph


def is_marked(auts, x):
    return all(x[i] in a.marked for i, a in enumerate(auts))


def blocking(auts, init, graph):
    """Множество блокирующих состояний: достижимые, из которых маркированное недостижимо."""
    rev = {x: [] for x in graph}
    for x, out in graph.items():
        for _, y in out:
            rev[y].append(x)
    good = {x for x in graph if is_marked(auts, x)}
    queue = deque(good)
    while queue:
        y = queue.popleft()
        for x in rev[y]:
            if x not in good:
                good.add(x)
                queue.append(x)
    return {x for x in graph if x not in good}, {x for x in graph if is_marked(auts, x)}


def shortest_trace(init, graph, targets):
    """Кратчайшая трасса (поиск в ширину) от начального состояния до ближайшего состояния из targets."""
    prev, queue = {init: None}, deque([init])
    while queue:
        x = queue.popleft()
        if x in targets:
            path = []
            while prev[x] is not None:
                x0, e = prev[x]
                path.append((e, x))
                x = x0
            return list(reversed(path))
        for e, y in graph[x]:
            if y not in prev:
                prev[y] = (x, e)
                queue.append(y)
    return None


def fmt(auts, x):
    return ", ".join(f"{a.short}={s}" for a, s in zip(auts, x))


def report(title, auts, out):
    init, graph = compose(auts)
    n_tr = sum(len(v) for v in graph.values())
    bound = prod(len(a.states) for a in auts)
    blk, marked = blocking(auts, init, graph)
    deadlocks = {x for x, v in graph.items() if not v}
    out(f"== {title} ==")
    out(f"автоматов: {len(auts)}; состояния по автоматам: " + ", ".join(f"{a.short}={len(a.states)}" for a in auts))
    out(f"верхняя оценка |X| = {bound}, бит {ceil(log2(bound))}")
    out(f"достижимых состояний: {len(graph)} ({100 * len(graph) / bound:.1f} % от оценки), бит {ceil(log2(len(graph)))}")
    out(f"переходов: {n_tr}; маркированных достижимых: {len(marked)}; тупиков (без переходов): {len(deadlocks)}")
    out(f"неблокирующая: {'да' if not blk else 'нет'}; блокирующих состояний: {len(blk)}")
    if blk:
        tr = shortest_trace(init, graph, blk)
        out("кратчайшая трасса в блокировку (поиск в ширину), длина %d:" % len(tr))
        cur = init
        out("  0. " + fmt(auts, cur))
        for k, (e, y) in enumerate(tr, 1):
            out(f"  {k}. {e} -> " + fmt(auts, y))
        out("состояния компонентов, общие для всех блокирующих состояний: " + ", ".join(
            f"{a.short}={next(iter(v))}" for i, a in enumerate(auts)
            for v in [{x[i] for x in blk}] if len(v) == 1))
        out("значения компонентов среди блокирующих состояний: " + "; ".join(
            f"{a.short}: {sorted({x[i] for x in blk})}" for i, a in enumerate(auts) if len({x[i] for x in blk}) > 1))
        # все события, ведущие из небл. состояния в блокирующее (границы входа)
        entry = {}
        for x, outs in graph.items():
            if x in blk:
                continue
            for e, y in outs:
                if y in blk:
                    entry[e] = entry.get(e, 0) + 1
        out("события входа в блокирующее множество (из неблокирующих состояний): " + ", ".join(f"{e} ({n})" for e, n in sorted(entry.items())))
    out("")
    return init, graph, blk


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")  # кириллица в консоли Windows
    lines = []

    def out(s=""):
        print(s)
        lines.append(s)

    out("Модель комплекса: вариант А (платформа, манипулятор, захват, восприятие, предмет + срок/исход миссии + канал разрешения)\n")
    res = {}
    for ver in (1, 2):
        plant = build_plant(ver)
        res[ver] = report(f"Версия {ver}: объект G ({'отказ руки без исхода' if ver == 1 else 'исходы отказов добавлены'})", plant, out)
    plant = build_plant(2)
    init2, graph2, _ = res[2]
    done = {x for x in graph2 if is_marked(plant, x) and x[0] == "DONE"}
    tr = shortest_trace(init2, graph2, done)
    nominal = ["start", "c_go_pick", "at_pick", "c_arm_to_pre", "pre_done", "c_arm_approach", "appr_done", "c_close", "grasp_ok",
               "c_arm_carry", "carry_done", "c_go_unload", "at_unload", "c_arm_to_place", "place_done", "c_open", "placed",
               "c_arm_carry", "carry_done", "mission_done"]
    x = init2
    for e in nominal:
        nxt = [y for ev, y in graph2[x] if ev == e]
        assert nxt, f"номинальный сценарий: событие {e} не разрешено в {fmt(plant, x)}"
        x = nxt[0]
    out("== Номинальный сценарий (версия 2) ==")
    out(f"{len(nominal)} событий принимается моделью: " + " -> ".join(nominal))
    out("конечное состояние: " + fmt(plant, x) + f"; маркировано: {is_marked(plant, x)}")
    out(f"достижимых маркированных состояний с исходом DONE: {len(done)}; с исходом FAIL: "
        f"{len([y for y in graph2 if is_marked(plant, y) and y[0] == 'FAIL'])}")
    out(f"кратчайшая трасса до DONE без спецификаций тоже {len(tr)} событий, но нарушает порядок навыков: " + " -> ".join(e for e, _ in tr))
    out("")
    pick = ["start", "c_go_pick", "at_pick", "c_arm_to_pre", "pre_done", "c_arm_approach", "appr_done"]
    to_unload = ["c_arm_carry", "carry_done", "c_go_unload", "at_unload", "c_arm_to_place", "place_done"]
    scenarios = [
        ("S1 промах захвата и повтор (GraspItem.recovery)", pick + ["c_close", "grasp_miss", "c_open", "opened", "c_arm_to_pre", "pre_done",
                                                                  "c_arm_approach", "appr_done", "c_close", "grasp_ok"]),
        ("S2 попытки исчерпаны: GRASP (MISSION_FAILED)", pick + ["c_close", "grasp_miss", "c_open", "opened", "c_arm_carry", "carry_done", "mission_failed"]),
        ("S3 изделие поставлено вне области и переставлено (UnloadToTable.recovery)",
         pick + ["c_close", "grasp_ok"] + to_unload + ["c_open", "placed_bad", "c_close", "regrasp_ok", "c_open", "placed", "c_arm_carry", "carry_done", "mission_done"]),
        ("S4 потеря изделия при переносе: LOST_ITEM", pick + ["c_close", "grasp_ok", "item_lost", "c_open", "opened", "c_arm_carry", "carry_done", "mission_failed"]),
        ("S5 препятствие: остановка и повторный пуск (DriveTo.recovery)", ["start", "c_go_pick", "obstacle_appears", "c_stop", "obstacle_cleared", "c_go_pick", "at_pick"]),
        ("S6 потеря сигнала разрешения и возобновление (R7)", ["start", "c_go_pick", "estop_lost", "estop_restored", "c_go_pick", "at_pick"]),
        ("S7 отказ руки и возврат в позу переноса", ["start", "c_go_pick", "at_pick", "c_arm_to_pre", "arm_fault", "c_arm_carry", "carry_done"]),
        ("S8 срок истёк: TIMEOUT", ["start", "c_go_pick", "deadline", "c_stop", "mission_failed"]),
        ("S9 слепой ультразвук и столкновение: завершение", ["start", "us_blind", "c_go_pick", "collision", "mission_failed"]),
    ]
    out("== Проверка сценариев восстановления на модели (версия 2) ==")
    for name, evs in scenarios:
        x = init2
        for e in evs:
            nxt = [y for ev, y in graph2[x] if ev == e]
            assert nxt, f"{name}: событие {e} не разрешено в {fmt(plant, x)}"
            x = nxt[0]
        fin = evs[-1] in ("mission_done", "mission_failed")
        mk = is_marked(plant, x)
        assert mk == fin, name
        out(f"  {name}: {len(evs)} событий, разрешены моделью; " + ("завершение маркировано" if fin else "миссия продолжается (состояние не маркировано)"))
    out("")
    res["R"] = report("Версия 2 + автомат ресурса «право на движение» (проектное ограничение, см. 3.4)", plant + [build_resource()], out)
    # --- таблица событий: сколько автоматов делят событие
    out("== События и общие события (версия 2) ==")
    shared = {}
    for a in plant:
        for e in a.alphabet:
            shared.setdefault(e, []).append(a.short)
    out(f"событий всего: {len(EVENTS)}; общих (в алфавите двух и более автоматов): {sum(len(v) > 1 for v in shared.values())}")
    for e in sorted(shared):
        if len(shared[e]) > 1:
            out(f"  {e}: {', '.join(shared[e])}")
    unused = [e for e in EVENTS if e not in shared]
    out(f"события из таблицы 3.2, не входящие ни в один автомат: {unused}")
    with open(os.path.join(HERE, "des_вывод.txt"), "w", encoding="utf8") as f:
        f.write("\n".join(lines) + "\n")
    from automata import write_markdown, write_events, draw, draw_trace
    write_markdown(plant, build_resource(), os.path.join(HERE, "automata.md"))
    write_events(shared, os.path.join(HERE, "events.md"))
    try:
        draw(plant, os.path.join(HERE, "..", "..", "figures", "fig_automata.png"))
        plant1 = build_plant(1)
        i1, g1, b1 = res[1]
        draw_trace(plant1, i1, shortest_trace(i1, g1, b1), os.path.join(HERE, "..", "..", "figures", "fig_blocking.png"))
    except ImportError:
        print("matplotlib не установлен: рисунки не построены", file=sys.stderr)


if __name__ == "__main__":
    main()
