"""Раздел 4 (этап 2б): спецификации, синтез супервизора (алгоритм Рамаджа-Вонэма), неконфликтность,
проверка разрешений, ограничительность, экспорт таблицы.
Запуск: python supervisor.py        (стандартная библиотека; рисунок рис. 5 строится, если установлен matplotlib)
Вывод:  supervisor_вывод.txt, supervisor.json, specs.md, ../../figures/fig_specs.png.
Модель объекта — automata.py (версия 2 из раздела 3)."""
import json
import os
import sys
from collections import deque

from automata import Aut, EVENTS, build_plant
from des import compose, is_marked, HERE

UNC = {e for e, v in EVENTS.items() if not v[0]}          # неуправляемые события
CTRL = {e for e, v in EVENTS.items() if v[0]}              # управляемые события
MOTION_CMDS = {"c_go_pick", "c_go_unload", "c_arm_to_pre", "c_arm_approach", "c_arm_carry", "c_arm_to_place"}


# ----------------------------------------------------------------------------------------------
# Спецификации
# ----------------------------------------------------------------------------------------------
def spec(name, short, states, init, alphabet, trans, free=(), req=""):
    """Автомат спецификации. trans: (состояние, событие) -> состояние; free: события, не меняющие состояния (во всех состояниях).
    Все состояния маркированы. Событие вне trans и free в состоянии запрещено."""
    a = Aut(name, short, states, init, states)
    a.req = req
    a.alpha = set(alphabet)
    for (s, e), d in trans.items():
        a.t(s, e, d)
    for e in free:
        for s in states:
            if (s, e) not in a.trans:
                a.trans[(s, e)] = s
    missing = a.alpha - a.alphabet
    for e in missing:                      # событие в алфавите, но нигде не разрешено
        a.alpha_forbidden = getattr(a, "alpha_forbidden", set()) | {e}
    return a


def make_specs(e2_fix=True, with_e9=True):
    """e2_fix=False — первая версия E2 (без dropped_on_release в алфавите): вызывает конфликт в 4.5."""
    S = {}
    # E0: порядок: до start команды запрещены; после исхода команды запрещены, кроме безопасных (c_stop, c_arm_carry, c_open)
    cmds = {"c_go_pick", "c_go_unload", "c_arm_to_pre", "c_arm_approach", "c_arm_to_place", "c_close"}
    t = {("W", "start"): "S", ("S", "mission_done"): "END", ("S", "mission_failed"): "END"}
    S["E0"] = spec("Пуск и исход", "E0", ["W", "S", "END"], "W", cmds | {"start", "mission_done", "mission_failed"}, t,
                   free=[], req="2.1, R3")
    for e in cmds:
        S["E0"].trans[("S", e)] = "S"
    # E1: взаимное исключение движения платформы и руки (R6) — автомат ресурса R из 3.4
    t = {}
    for e in ("c_go_pick", "c_go_unload"):
        t[("FREE", e)] = "BUSY_P"
    for e in ("at_pick", "at_unload", "c_stop", "collision", "estop_lost"):
        t[("BUSY_P", e)] = "FREE"
    for e in ("c_arm_to_pre", "c_arm_approach", "c_arm_carry", "c_arm_to_place"):
        t[("FREE", e)] = "BUSY_A"
    for e in ("pre_done", "appr_done", "carry_done", "place_done", "arm_fault", "estop_lost"):
        t[("BUSY_A", e)] = "FREE"
    alph = {e for (_, e) in t}
    S["E1"] = spec("Право на движение", "E1", ["FREE", "BUSY_P", "BUSY_A"], "FREE", alph, t, free=["estop_lost"] if False else [], req="R6")
    S["E1"].trans[("FREE", "estop_lost")] = "FREE"
    # E2: не разжимать пальцы с изделием, пока рука не в позе выгрузки (R4). Состояние (h, p): h — изделие в пальцах, p — рука в позе PLACE
    t = {}
    for h in (0, 1):
        t[(f"h{h}p0", "place_done")] = f"h{h}p1"
        for p in (0, 1):
            t[(f"h{h}p{p}", "c_arm_carry")] = f"h{h}p0"
    t[("h0p0", "grasp_ok")] = "h1p0"
    t[("h0p1", "regrasp_ok")] = "h1p1"
    for s in ("h0p0", "h0p1", "h1p1"):
        t[(s, "c_open")] = s
    for e in ("placed", "placed_bad"):
        t[("h1p1", e)] = "h0p1"
    for p in (0, 1):
        t[(f"h1p{p}", "item_lost")] = f"h0p{p}"
        if e2_fix:
            t[(f"h1p{p}", "dropped_on_release")] = f"h0p{p}"
    S["E2"] = spec("Не выпускать изделие вне позы выгрузки", "E2", ["h0p0", "h0p1", "h1p0", "h1p1"], "h0p0",
                   {e for (_, e) in t}, t, req="R4")
    # E4: потеря сигнала разрешения: двигательные команды и команды захвата запрещены (R7)
    cmds4 = MOTION_CMDS | {"c_close", "c_open"}
    t = {("OK", "estop_lost"): "LOST", ("LOST", "estop_restored"): "OK"}
    S["E4"] = spec("Разрешение на работу", "E4", ["OK", "LOST"], "OK", cmds4 | {"estop_lost", "estop_restored"}, t, req="R7")
    for e in cmds4:
        S["E4"].trans[("OK", e)] = "OK"
    # E5: после истечения срока новые задачи не начинаются (R3)
    new = {"c_go_pick", "c_go_unload", "c_arm_to_pre", "c_arm_approach", "c_arm_to_place", "c_close"}
    t = {("RUN", "deadline"): "LATE"}
    S["E5"] = spec("Срок", "E5", ["RUN", "LATE"], "RUN", new | {"deadline"}, t, req="R3")
    for e in new:
        S["E5"].trans[("RUN", e)] = "RUN"
    # E6: не более MAX_GRASP = 3 попыток подвода к изделию
    t = {("T0", "c_arm_approach"): "T1", ("T1", "c_arm_approach"): "T2", ("T2", "c_arm_approach"): "T3"}
    for k in range(4):
        t[(f"T{k}", "grasp_ok")] = "T0"
    S["E6"] = spec("Число попыток захвата", "E6", ["T0", "T1", "T2", "T3"], "T0", {"c_arm_approach", "grasp_ok"}, t, req="2.1 (MAX_GRASP = 3)")
    # E7: MISSION_FAILED только при причине: срок, столкновение, потеря изделия, три промаха
    states = ["N0", "N1", "N2", "CAUSE"]
    t = {("N0", "grasp_miss"): "N1", ("N1", "grasp_miss"): "N2", ("N2", "grasp_miss"): "CAUSE", ("CAUSE", "grasp_miss"): "CAUSE",
         ("CAUSE", "mission_failed"): "CAUSE"}
    for s in states:
        for e in ("deadline", "collision", "item_lost", "item_fell", "dropped_on_release"):
            t[(s, e)] = "CAUSE"
    S["E7"] = spec("Причина неудачи", "E7", states, "N0", {"mission_failed", "grasp_miss", "deadline", "collision", "item_lost", "item_fell", "dropped_on_release"}, t, req="2.1, R3")
    # E8: порядок операций захвата: смыкать пальцы только при руке в GRASP/PLACE; подходить и отводиться только при открытых пальцах
    t = {}
    for o in "OX":
        t[(f"N{o}", "appr_done")] = f"G{o}"
        t[(f"N{o}", "place_done")] = f"G{o}"
        for a in "NG":
            t[(f"{a}{o}", "c_arm_carry")] = f"N{o}"
    t[("NO", "c_arm_approach")] = "NO"
    t[("NO", "c_arm_to_pre")] = "NO"
    t[("GO", "c_arm_to_pre")] = "NO"
    t[("GO", "c_close")] = "GX"
    for a in "NG":
        for e in ("opened", "placed", "placed_bad", "dropped_on_release"):
            t[(f"{a}X", e)] = f"{a}O"
    S["E8"] = spec("Порядок операций захвата", "E8", ["NO", "NX", "GO", "GX"], "NO", {e for (_, e) in t}, t, req="2.4 (контракты GraspItem, UnloadToTable)")
    if not with_e9:
        return S
    # E9: рука неподвижна, пока пальцы смыкаются или раскрываются
    t = {("FREE", "c_close"): "BUSY", ("FREE", "c_open"): "BUSY"}
    for e in ("grasp_ok", "regrasp_ok", "grasp_miss", "opened", "placed", "placed_bad", "dropped_on_release"):
        t[("BUSY", e)] = "FREE"
    t[("BUSY", "item_lost")] = "BUSY"
    t[("FREE", "item_lost")] = "FREE"
    for e in ("c_arm_to_pre", "c_arm_approach", "c_arm_carry", "c_arm_to_place"):
        t[("FREE", e)] = "FREE"
    S["E9"] = spec("Рука стоит при движении пальцев", "E9", ["FREE", "BUSY"], "FREE", {e for (_, e) in t}, t, req="2.4 (UnloadToTable.cancel, R4)")
    # E10: после столкновения платформа и рука не начинают новых движений; допустимы остановка, отвод руки, раскрытие пальцев и исход
    t = {("OK", "collision"): "HIT", ("HIT", "collision"): "HIT"}
    for e in ("c_go_pick", "c_go_unload", "c_arm_to_pre", "c_arm_approach", "c_arm_to_place", "c_close"):
        t[("OK", e)] = "OK"
    S["E10"] = spec("После столкновения новых движений нет", "E10", ["OK", "HIT"], "OK", {e for (_, e) in t}, t, req="R1 (последствия), 2.1")
    return S


# Спецификация-запрет события в сочетании состояний (шаблон «запрет комбинации»)
def done_guard(plant_idx):
    iP, iA, iG, iI = plant_idx["P"], plant_idx["A"], plant_idx["G"], plant_idx["I"]

    def ok(x):
        return x[iP] == "AT_UNLOAD" and x[iA] == "Q0" and x[iG] == "OPEN" and x[iI] == "ON_TABLE"
    return {"mission_done": ok}


# Спецификация R1 «столкновения нет»: строгая и ослабленная (для 4.6)
def spec_r1_strict():
    return spec("Нет столкновений (строгая)", "E_R1", ["S"], "S", {"collision"}, {}, req="R1")


def spec_r1_weak():
    t = {("S0", "us_blind"): "S1", ("S1", "collision"): "S1"}
    return spec("Нет столкновений при исправном ультразвуке", "E_R1w", ["S0", "S1"], "S0", {"us_blind", "collision"}, t, req="R1 (ослабленное)")


# ----------------------------------------------------------------------------------------------
# Объект и произведение с спецификациями
# ----------------------------------------------------------------------------------------------
class Plant:
    def __init__(self, auts=None):
        self.auts = auts or build_plant(2)
        self.idx = {a.short: i for i, a in enumerate(self.auts)}
        init, graph = compose(self.auts)
        self.states = list(graph)
        self.sid = {x: i for i, x in enumerate(self.states)}
        self.init = self.sid[init]
        self.succ = [[(e, self.sid[y]) for e, y in graph[x]] for x in self.states]
        self.marked = [is_marked(self.auts, x) for x in self.states]


def product(P, specs, guards=None):
    """Достижимая часть произведения объект x спецификации. Возвращает словарь с рёбрами и флагами."""
    guards = guards or {}
    alph = [s.alphabet | getattr(s, "alpha", set()) for s in specs]
    init = (P.init,) + tuple(s.init for s in specs)
    nodes = {init: 0}
    order = [init]
    succ, unc_bad = [], []
    q = 0
    while q < len(order):
        x = order[q]
        q += 1
        g = x[0]
        out, bad = [], False
        for e, g2 in P.succ[g]:
            nxt, ok = [g2], True
            for i, s in enumerate(specs):
                if e in alph[i]:
                    d = s.trans.get((x[i + 1], e))
                    if d is None:
                        ok = False
                        break
                    nxt.append(d)
                else:
                    nxt.append(x[i + 1])
            if ok and e in guards and not guards[e](P.states[g]):
                ok = False
            if not ok:
                if e in UNC:
                    bad = True
                continue
            y = tuple(nxt)
            j = nodes.get(y)
            if j is None:
                j = len(order)
                nodes[y] = j
                order.append(y)
            out.append((e, j))
        succ.append(out)
        unc_bad.append(bad)
    marked = [P.marked[x[0]] for x in order]
    return {"nodes": order, "succ": succ, "unc_bad": unc_bad, "marked": marked}


def synthesize(prod):
    """Алгоритм Рамаджа-Вонэма: удаление по управляемости и по блокировке до неподвижной точки.
    Возвращает (флаги выживших, статистика по итерациям, словарь состояние -> (итерация, причина удаления))."""
    n = len(prod["nodes"])
    succ, marked = prod["succ"], prod["marked"]
    rev_unc = [[] for _ in range(n)]
    rev_all = [[] for _ in range(n)]
    for x in range(n):
        for e, y in succ[x]:
            rev_all[y].append(x)
            if e in UNC:
                rev_unc[y].append(x)
    alive = [True] * n
    stats, removed_at = [], {}

    def reachable():
        seen = {0} if alive[0] else set()
        dq = deque(seen)
        while dq:
            x = dq.popleft()
            for _, y in succ[x]:
                if alive[y] and y not in seen:
                    seen.add(y)
                    dq.append(y)
        return seen

    it = 0
    while True:
        it += 1
        # 1) управляемость: неуправляемое событие, разрешённое объектом, запрещено спецификацией или ведёт в удалённое состояние
        stack = [x for x in range(n) if alive[x] and (prod["unc_bad"][x] or any(e in UNC and not alive[y] for e, y in succ[x]))]
        n_ctrl = 0
        while stack:
            x = stack.pop()
            if alive[x]:
                alive[x] = False
                removed_at[x] = (it, "управляемость")
                n_ctrl += 1
                stack.extend(w for w in rev_unc[x] if alive[w])
        # 2) недостижимые
        reach = reachable()
        n_unreach = 0
        for x in range(n):
            if alive[x] and x not in reach:
                alive[x] = False
                removed_at[x] = (it, "недостижимость")
                n_unreach += 1
        # 3) блокирующие: из состояния нет пути к маркированному
        good = {x for x in range(n) if alive[x] and marked[x]}
        dq = deque(good)
        while dq:
            y = dq.popleft()
            for x in rev_all[y]:
                if alive[x] and x not in good:
                    good.add(x)
                    dq.append(x)
        n_block = 0
        for x in range(n):
            if alive[x] and x not in good:
                alive[x] = False
                removed_at[x] = (it, "блокировка")
                n_block += 1
        if n_ctrl == 0 and n_unreach == 0 and n_block == 0:
            break
        stats.append({"it": it, "ctrl": n_ctrl, "unreach": n_unreach, "block": n_block})
    return alive, stats, removed_at


def shrink(prod, alive):
    """Подграф выживших состояний (рёбра только между выжившими)."""
    new = {}
    ids = [i for i, a in enumerate(alive) if a]
    for k, i in enumerate(ids):
        new[i] = k
    succ = [[(e, new[y]) for e, y in prod["succ"][i] if alive[y]] for i in ids]
    return {"nodes": [prod["nodes"][i] for i in ids], "succ": succ, "marked": [prod["marked"][i] for i in ids]}


def n_trans(sup):
    return sum(len(v) for v in sup["succ"])


def bfs_trace(sup, goal):
    if not sup["nodes"]:
        return None
    prev = {0: None}
    dq = deque([0])
    while dq:
        x = dq.popleft()
        if goal(x):
            path = []
            while prev[x] is not None:
                x0, e = prev[x]
                path.append(e)
                x = x0
            return list(reversed(path))
        for e, y in sup["succ"][x]:
            if y not in prev:
                prev[y] = (x, e)
                dq.append(y)
    return None


SPEC_ORDER = ["E0", "E1", "E2", "E4", "E5", "E6", "E7", "E8", "E9", "E10"]      # автоматные спецификации; E3 — запрет комбинации


def totals(stats):
    return sum(s["ctrl"] for s in stats), sum(s["block"] for s in stats), sum(s["unreach"] for s in stats)


def modular(P, S, guards):
    """Супервизор для каждой спецификации отдельно. Возвращает {имя: (произведение, выжившие, статистика)}."""
    res = {}
    for k in list(S) + ["E3"]:
        specs = [S[k]] if k != "E3" else []
        pr = product(P, specs, guards if k == "E3" else {})
        alive, stats, _ = synthesize(pr)
        res[k] = (pr, alive, stats)
    return res


def joint(P, S, guards, mods):
    """Совместная работа модульных супервизоров: переход разрешён, если его разрешают все модули.
    Состояние модуля — (состояние объекта, состояние его спецификации); у E3 — только состояние объекта."""
    order_k = list(S)
    specs = [S[k] for k in order_k]
    pos = {k: i + 1 for i, k in enumerate(order_k)}
    live = {k: {pr["nodes"][i] for i, a in enumerate(al) if a} for k, (pr, al, _) in mods.items()}

    def key(k, x):
        return (x[0], x[pos[k]]) if k in pos else (x[0],)
    init = (P.init,) + tuple(s.init for s in specs)
    nodes, order, succ = {init: 0}, [init], []
    alph = [s.alphabet | getattr(s, "alpha", set()) for s in specs]
    q = 0
    while q < len(order):
        x = order[q]
        q += 1
        outs = []
        for e, g2 in P.succ[x[0]]:
            y, ok = [g2], True
            for i, s in enumerate(specs):
                if e in alph[i]:
                    d = s.trans.get((x[i + 1], e))
                    if d is None:
                        ok = False
                        break
                    y.append(d)
                else:
                    y.append(x[i + 1])
            if not ok or (e in guards and not guards[e](P.states[x[0]])):
                continue
            y = tuple(y)
            if not all(key(k, x) in live[k] and key(k, y) in live[k] for k in mods):
                continue
            j = nodes.get(y)
            if j is None:
                j = len(order)
                nodes[y] = j
                order.append(y)
            outs.append((e, j))
        succ.append(outs)
    marked = [P.marked[x[0]] for x in order]
    n = len(order)
    rev = [[] for _ in range(n)]
    for i in range(n):
        for _, j in succ[i]:
            rev[j].append(i)
    good = {i for i in range(n) if marked[i]}
    dq = deque(good)
    while dq:
        y = dq.popleft()
        for x in rev[y]:
            if x not in good:
                good.add(x)
                dq.append(x)
    return {"nodes": order, "succ": succ, "marked": marked, "blocking": [i for i in range(n) if i not in good]}


def descr(P, x):
    return ", ".join(f"{a.short}={s}" for a, s in zip(P.auts, P.states[x[0]]))


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    lines = []

    def out(s=""):
        print(s)
        lines.append(s)

    P = Plant()
    guards = done_guard(P.idx)
    iP, iA, iG, iC, iM, iI = (P.idx[k] for k in ("P", "A", "G", "C", "M", "I"))
    out("Раздел 4: синтез супервизора (этап 2б). Объект: версия 2 модели раздела 3, состояний %d, переходов %d" % (len(P.states), sum(len(v) for v in P.succ)))
    out("Управляемых событий %d, неуправляемых %d" % (len(CTRL), len(UNC)))
    out("")

    # ---------------------------------------------------------------- 4.3 спецификации
    S = make_specs(True)
    out("== Спецификации ==")
    for k in SPEC_ORDER:
        s = S[k]
        al = s.alphabet | s.alpha
        out(f"{k}: {s.name}; состояний {len(s.states)}; алфавит ({len(al)}): " + ", ".join(sorted(al)) + f"; требование: {s.req}")
    out("E3: запрет события mission_done вне сочетания P=AT_UNLOAD, A=Q0, G=OPEN, I=ON_TABLE (запрет комбинации); требование R5")
    out("")

    # ---------------------------------------------------------------- 4.5 конфликт первой версии E2
    out("== Неконфликтность: первая версия E2 (без dropped_on_release в алфавите), E0…E8 ==")
    S1 = make_specs(False, with_e9=False)
    m1 = modular(P, S1, guards)
    j1 = joint(P, S1, guards, m1)
    pr1 = product(P, list(S1.values()), guards)
    al1, st1, _ = synthesize(pr1)
    mono1 = shrink(pr1, al1)
    out("модульные супервизоры по отдельности: удалено состояний " + ", ".join(f"{k}: {sum(totals(st))}" for k, (_, _, st) in m1.items()))
    out(f"совместная работа: достижимых состояний {len(j1['nodes'])}, блокирующих {len(j1['blocking'])}")
    out(f"монолитный супервизор для сравнения: {len(mono1['nodes'])} состояний; удалено (управляемость, блокировка, недостижимость): {totals(st1)}")
    bs = set(j1["blocking"])
    trb = bfs_trace(j1, lambda i: i in bs)
    out(f"кратчайшая трасса в блокирующее состояние ({len(trb)} событий): " + " ".join(trb))
    comb = {}
    for i in j1["blocking"]:
        x = j1["nodes"][i]
        k = (P.states[x[0]][iP], P.states[x[0]][iA], P.states[x[0]][iG], P.states[x[0]][iI], "E2=" + x[1 + list(S1).index("E2")])
        comb[k] = comb.get(k, 0) + 1
    out("попарная проверка E2 с остальными спецификациями (монолитный синтез пары: удалено по управляемости, блокировке, недостижимости):")
    for k in S1:
        if k != "E2":
            prp = product(P, [S1["E2"], S1[k]], {})
            alp, stp, _ = synthesize(prp)
            if any(totals(stp)):
                out(f"  E2 + {k}: произведение {len(prp['nodes'])}, супервизор {sum(alp)}, удалено {totals(stp)}")
    out("состав блокирующих состояний (P, A, G, I, E2): число")
    for k, v in sorted(comb.items(), key=lambda kv: -kv[1])[:6]:
        out(f"  {k}: {v}")
    out("")

    # ---------------------------------------------------------------- 4.4 модульный и монолитный синтез (итоговые спецификации)
    out("== Модульный синтез (каждая спецификация отдельно; E2 исправлена, добавлены E9, E10) ==")
    mods = modular(P, S, guards)
    sizes = {}
    for k in mods:
        pr, al, st = mods[k]
        sup = shrink(pr, al)
        c, b, u = totals(st)
        sizes[k] = (len(pr["nodes"]), len(sup["nodes"]), n_trans(sup), c, b, u, len(st) + 1)
        out(f"{k}: произведение {len(pr['nodes'])} состояний; супервизор {len(sup['nodes'])} состояний, {n_trans(sup)} переходов; "
            f"удалено по управляемости {c}, по блокировке {b}, как недостижимых {u}; итераций {len(st) + 1}")
    out("")
    all_specs = [S[k] for k in SPEC_ORDER]
    pr = product(P, all_specs, guards)
    alive, stats, removed = synthesize(pr)
    mono = shrink(pr, alive)
    c, b, u = totals(stats)
    out("== Монолитный синтез (E0…E10) ==")
    out(f"произведение {len(pr['nodes'])} состояний, {sum(len(v) for v in pr['succ'])} переходов")
    out(f"супервизор {len(mono['nodes'])} состояний, {n_trans(mono)} переходов; удалено по управляемости {c}, по блокировке {b}, недостижимых {u}; итераций {len(stats) + 1}")
    for s in stats:
        out(f"  итерация {s['it']}: по управляемости {s['ctrl']}, по блокировке {s['block']}, недостижимых {s['unreach']}")
    n_done = sum(1 for i, x in enumerate(mono["nodes"]) if mono["marked"][i] and P.states[x[0]][iM] == "DONE")
    out(f"маркированных в супервизоре: {sum(mono['marked'])} (из них DONE {n_done}, FAIL {sum(mono['marked']) - n_done})")
    out("")

    # ---------------------------------------------------------------- 4.5 неконфликтность итоговых
    out("== Неконфликтность итоговых модульных супервизоров ==")
    jn = joint(P, S, guards, mods)
    same = set(jn["nodes"]) == set(mono["nodes"])
    out(f"достижимых состояний совместной работы: {len(jn['nodes'])}; блокирующих: {len(jn['blocking'])}; "
        f"переходов {sum(len(v) for v in jn['succ'])}; монолитный: {len(mono['nodes'])} состояний, {n_trans(mono)} переходов; "
        f"множества состояний совпадают: {'да' if same else 'нет'}")
    out("")

    # ---------------------------------------------------------------- 4.3 проверка разрешений
    out("== Проверка разрешений (независимые предикаты по состоянию объекта) ==")
    ARM_MOV = {"MOV_PRE", "MOV_APPR", "MOV_CARRY", "MOV_PLACE"}
    PLAT_MOV = {"MOVING_TO_PICK", "MOVING_TO_UNLOAD"}
    ARM_CMDS = ("c_arm_to_pre", "c_arm_approach", "c_arm_carry", "c_arm_to_place")

    def viol(e, x):
        res = []
        if (e in ARM_CMDS and x[iP] in PLAT_MOV) or (e in ("c_go_pick", "c_go_unload") and x[iA] in ARM_MOV):
            res.append("R6")
        if e == "c_open" and x[iG] == "HOLDING" and x[iA] != "PLACE":
            res.append("R4")
        if e == "mission_done" and not (x[iP] == "AT_UNLOAD" and x[iA] == "Q0" and x[iG] == "OPEN" and x[iI] == "ON_TABLE"):
            res.append("R5")
        if x[iC] == "LOST" and (e in MOTION_CMDS or e in ("c_close", "c_open")):
            res.append("R7")
        if x[iM] == "LATE" and e in ("c_go_pick", "c_go_unload", "c_arm_to_pre", "c_arm_approach", "c_arm_to_place", "c_close"):
            res.append("R3")
        return res

    def count(items):
        d = {}
        for x, e in items:
            for r in viol(e, x):
                d[(r, e)] = d.get((r, e), 0) + 1
        return d
    d0 = count((P.states[g], e) for g, outs in enumerate(P.succ) for e, _ in outs if e in CTRL)
    d1 = count((P.states[x[0]], e) for i, x in enumerate(mono["nodes"]) for e, _ in mono["succ"][i] if e in CTRL)
    out("требование; управляемое событие; состояний без супервизора; состояний под супервизором")
    for k in sorted(set(d0) | set(d1)):
        out(f"  {k[0]}; {k[1]}; {d0.get(k, 0)}; {d1.get(k, 0)}")
    out(f"итого нарушений без супервизора {sum(d0.values())}, под супервизором {sum(d1.values())}")
    # кратчайшие трассы объекта (без супервизора) до первого нарушения каждого вида
    prev, dq, order_g = {P.init: None}, deque([P.init]), []
    while dq:
        g = dq.popleft()
        order_g.append(g)
        for e, h in P.succ[g]:
            if h not in prev:
                prev[h] = (g, e)
                dq.append(h)
    example = {}
    for g in order_g:
        for e, _ in P.succ[g]:
            if e in CTRL:
                for r in viol(e, P.states[g]):
                    if (r, e) not in example:
                        tr, h = [e], g
                        while prev[h] is not None:
                            h, ee = prev[h]
                            tr.append(ee)
                        example[(r, e)] = list(reversed(tr))
    out("кратчайшие трассы объекта без супервизора до первого нарушения (последнее событие — запрещаемая команда):")
    for k in sorted(example):
        out(f"  {k[0]}; {k[1]}; {len(example[k])}: " + " ".join(example[k]))
    out("")

    # ---------------------------------------------------------------- 4.6 реализуемость R1
    out("== Реализуемость: требование R1 «столкновения нет» ==")
    for label, r1 in (("строгое R1 (collision не происходит никогда)", spec_r1_strict()), ("ослабленное R1 (при исправном ультразвуке)", spec_r1_weak())):
        pr1 = product(P, all_specs + [r1], guards)
        a1, s1, rem1 = synthesize(pr1)
        sup1 = shrink(pr1, a1)
        nd = sum(1 for i, x in enumerate(sup1["nodes"]) if sup1["marked"][i] and P.states[x[0]][iM] == "DONE")
        out(f"{label}: произведение {len(pr1['nodes'])} состояний; итерации: " + "; ".join(f"{s['it']}: управляемость {s['ctrl']}, блокировка {s['block']}, недостижимость {s['unreach']}" for s in s1)
            + f"; итог: {len(sup1['nodes'])} состояний, маркированных {sum(sup1['marked'])}, из них DONE {nd}; начальное состояние {'удалено' if not a1[0] else 'сохранено'}")
        if label.startswith("строгое"):
            x = 0
            for e in ("start", "c_go_pick", "us_blind", "collision"):
                f = [(ee, y) for ee, y in pr1["succ"][x] if ee == e]
                if not f:
                    out(f"  цепочка: событие {e} отсутствует в произведении")
                    break
                x = f[0][1]
                out(f"  цепочка: {e} -> {descr(P, pr1['nodes'][x])}; состояние {'удалено (итерация %d, %s)' % rem1[x] if x in rem1 else 'сохранено'}")
            en = {e for e, _ in sup1["succ"][0]}
            reach_cmds = sorted({e for i in range(len(sup1["nodes"])) for e, _ in sup1["succ"][i] if e in CTRL})
            out("  управляемые события, остающиеся в супервизоре: " + ", ".join(reach_cmds))
    out("")

    # ---------------------------------------------------------------- 4.7 ограничительность
    out("== Ограничительность монолитного супервизора ==")
    dis, by = {}, {}
    for i, x in enumerate(mono["nodes"]):
        en = {e for e, _ in mono["succ"][i]}
        for e, _ in P.succ[x[0]]:
            if e in CTRL and e not in en:
                dis[e] = dis.get(e, 0) + 1
                who = [k for k in SPEC_ORDER if e in (S[k].alphabet | S[k].alpha) and (x[1 + SPEC_ORDER.index(k)], e) not in S[k].trans]
                if e in guards and not guards[e](P.states[x[0]]):
                    who.append("E3")
                for w in who:
                    by[(e, w)] = by.get((e, w), 0) + 1
    out("управляемое событие; состояний, где объект разрешает, а супервизор запрещает; кем запрещено (число состояний)")
    for e in sorted(CTRL):
        who = "; ".join(f"{w}: {v}" for (ee, w), v in sorted(by.items()) if ee == e)
        out(f"  {e}; {dis.get(e, 0)}; {who or '—'}")
    plant_tr = sum(len(P.succ[x[0]]) for x in mono["nodes"])
    out(f"переходов объекта в состояниях супервизора: {plant_tr}; разрешено супервизором: {n_trans(mono)}; запрещено {plant_tr - n_trans(mono)} ({100 * (plant_tr - n_trans(mono)) / plant_tr:.1f} %)")
    tr = bfs_trace(mono, lambda i: mono["marked"][i] and P.states[mono["nodes"][i][0]][iM] == "DONE")
    out(f"кратчайшая успешная миссия под надзором: {len(tr)} событий")
    out("  " + " ".join(tr))
    trf = bfs_trace(mono, lambda i: mono["marked"][i] and P.states[mono["nodes"][i][0]][iM] == "FAIL")
    out(f"кратчайшая неуспешная миссия под надзором: {len(trf)} событий: " + " ".join(trf))
    out("")

    # ---------------------------------------------------------------- сценарии
    out("== Сценарии восстановления S1–S9 под надзором ==")
    pick = ["start", "c_go_pick", "at_pick", "c_arm_to_pre", "pre_done", "c_arm_approach", "appr_done"]
    retry = ["c_open", "opened", "c_arm_to_pre", "pre_done", "c_arm_approach", "appr_done", "c_close"]
    to_unload = ["c_arm_carry", "carry_done", "c_go_unload", "at_unload", "c_arm_to_place", "place_done"]
    scen = [
        ("S1", pick + ["c_close", "grasp_miss"] + retry + ["grasp_ok"]),
        ("S2", pick + ["c_close", "grasp_miss"] + retry + ["grasp_miss"] + retry + ["grasp_miss", "c_open", "opened", "c_arm_carry", "carry_done", "mission_failed"]),
        ("S3", pick + ["c_close", "grasp_ok"] + to_unload + ["c_open", "placed_bad", "c_close", "regrasp_ok", "c_open", "placed", "c_arm_carry", "carry_done", "mission_done"]),
        ("S4", pick + ["c_close", "grasp_ok", "item_lost", "c_open", "opened", "c_arm_carry", "carry_done", "mission_failed"]),
        ("S5", ["start", "c_go_pick", "obstacle_appears", "c_stop", "obstacle_cleared", "c_go_pick", "at_pick"]),
        ("S6", ["start", "c_go_pick", "estop_lost", "estop_restored", "c_go_pick", "at_pick"]),
        ("S7", ["start", "c_go_pick", "at_pick", "c_arm_to_pre", "arm_fault", "c_arm_carry", "carry_done"]),
        ("S8", ["start", "c_go_pick", "deadline", "c_stop", "mission_failed"]),
        ("S9", ["start", "us_blind", "c_go_pick", "collision", "mission_failed"]),
    ]
    neg = [
        ("N1 (рука уходит при раскрытии пальцев)", pick + ["c_close", "grasp_ok"] + to_unload + ["c_open", "c_arm_carry"]),
        ("N2 (платформа едет при движении руки)", ["start", "c_go_pick", "at_pick", "c_arm_to_pre", "c_go_unload"]),
        ("N3 (четвёртая попытка захвата)", pick + ["c_close", "grasp_miss"] + retry + ["grasp_miss"] + retry + ["grasp_miss", "c_open", "opened", "c_arm_to_pre", "pre_done", "c_arm_approach"]),
        ("N4 (движение при потере разрешения)", ["start", "c_go_pick", "estop_lost", "c_go_pick"]),
        ("N5 (mission_done без выгрузки)", ["start", "mission_done"]),
        ("N6 (mission_failed без причины)", ["start", "mission_failed"]),
        ("N7 (платформа едет после срока)", ["start", "deadline", "c_go_pick"]),
        ("N8 (движение после столкновения)", ["start", "us_blind", "c_go_pick", "collision", "c_go_pick"]),
    ]

    def run(evs):
        x = 0
        for k, e in enumerate(evs):
            nx = [y for ee, y in mono["succ"][x] if ee == e]
            if not nx:
                return k, x
            x = nx[0]
        return len(evs), x
    for name, evs in scen:
        k, _ = run(evs)
        out(f"  {name}: {'принимается под надзором' if k == len(evs) else 'НЕ принимается: событие %s (шаг %d)' % (evs[k], k + 1)}")
    for name, evs in neg:
        k, _ = run(evs)
        out(f"  {name}: " + (f"последнее событие {evs[-1]} отклонено (шаг {k + 1})" if k == len(evs) - 1 else ("ПРИНИМАЕТСЯ (ошибка)" if k == len(evs) else f"отклонено раньше: {evs[k]}")))
    out("")

    # ---------------------------------------------------------------- экспорт
    out("== Экспорт ==")
    ev_list = sorted(EVENTS)
    ev_id = {e: i for i, e in enumerate(ev_list)}
    rows = []
    for i in range(len(mono["nodes"])):
        row = []
        for e, j in mono["succ"][i]:
            row += [ev_id[e], j]
        rows.append(row)
    meta = {"format": "states[i] = [e0, n0, e1, n1, ...]: событие (индекс в events) и номер следующего состояния; управляемость — по списку controllable",
            "events": ev_list, "controllable": sorted(CTRL), "init": 0,
            "marked": [i for i, m in enumerate(mono["marked"]) if m], "specs": SPEC_ORDER + ["E3"], "states": rows}
    path = os.path.join(HERE, "supervisor.json")
    with open(path, "w", encoding="utf8") as f:
        json.dump(meta, f, ensure_ascii=False, separators=(",", ":"))
    out(f"supervisor.json: {len(mono['nodes'])} состояний, {n_trans(mono)} переходов, {os.path.getsize(path) / 1e6:.2f} МБ")
    with open(os.path.join(HERE, "supervisor_вывод.txt"), "w", encoding="utf8") as f:
        f.write("\n".join(lines) + "\n")
    try:
        from specs_fig import draw_specs
        draw_specs(S, os.path.join(HERE, "..", "..", "figures", "fig_specs.png"))
    except ImportError as err:
        print("рисунок рис. 5 не построен:", err, file=sys.stderr)


if __name__ == "__main__":
    main()
