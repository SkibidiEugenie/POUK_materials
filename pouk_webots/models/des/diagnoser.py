"""Раздел 5 (этап 2б): наблюдатель и диагностируемость необнаружимого отказа ультразвука (us_blind) под супервизором раздела 4.
Ненаблюдаемые события: us_blind (отказ), collision. Запуск: python diagnoser.py   (стандартная библиотека; время около минуты).
Вывод: diagnoser_вывод.txt.
Две модели: «исходная» (раздел 3 + спецификации E0…E10) и «с самопроверкой» (добавлены наблюдаемые us_check_ok / us_check_fail и спецификация E10:
команда движения платформы разрешена только после us_check_ok)."""
import os
import sys
from collections import deque

import automata
import supervisor as sv
from automata import Aut, build_plant
from des import HERE

UNOBS = {"us_blind", "collision"}
FAULT = "us_blind"
# события среды и «ожидания»: цикл только из них не продвигает миссию
ENV = {"cam_lost", "cam_restored", "estop_lost", "estop_restored", "obstacle_appears", "obstacle_cleared", "us_lost", "us_restored", "c_stop", "c_go_pick", "c_go_unload"}


def plant_with_check():
    auts = build_plant(2)
    V = next(a for a in auts if a.short == "V")
    for c in ("CAM_OK", "CAM_LOST"):
        V.loop([f"{c}/US_CLEAR", f"{c}/US_OBSTACLE"], "us_check_ok", "самопроверка пройдена")
        V.loop([f"{c}/US_BLIND"], "us_check_fail", "самопроверка выявила залипание")
    automata.EVENTS["us_check_ok"] = (False, True, "—", "расстояние ультразвука совпало с ожидаемым по карте (допущение, 6.4)")
    automata.EVENTS["us_check_fail"] = (False, True, "—", "расстояние не совпало с ожидаемым по карте (допущение, 6.4)")
    sv.UNC.update({"us_check_ok", "us_check_fail"})
    return auts


def spec_selfcheck():
    t = {("CHK0", "us_check_ok"): "CHK1", ("CHK0", "us_check_fail"): "CHKF", ("CHK1", "us_check_ok"): "CHK1",
         ("CHK1", "us_check_fail"): "CHKF", ("CHKF", "us_check_fail"): "CHKF",
         ("CHK1", "c_go_pick"): "CHK0", ("CHK1", "c_go_unload"): "CHK0"}
    return sv.spec("Самопроверка перед движением", "E11", ["CHK0", "CHK1", "CHKF"], "CHK0", {e for (_, e) in t}, t, req="R1 (конструкция)")


def supervised(P, specs, guards):
    pr = sv.product(P, specs, guards)
    alive, stats, _ = sv.synthesize(pr)
    return sv.shrink(pr, alive), stats


def closure(sup, P, subset, label):
    """Замыкание по ненаблюдаемым событиям. Элемент подмножества: (состояние, метка отказа)."""
    seen = set(subset)
    stack = list(subset)
    while stack:
        x, l = stack.pop()
        for e, y in sup["succ"][x]:
            if e in UNOBS:
                z = (y, 1 if (l or e == FAULT) else 0) if label else (y, 0)
                if z not in seen:
                    seen.add(z)
                    stack.append(z)
    return frozenset(seen)


def diag(sup, P, label):
    """Подмножественное построение: наблюдатель (label=False) или диагностер (label=True)."""
    start = closure(sup, P, {(0, 0)}, label)
    ids = {start: 0}
    order = [start]
    parent = {0: None}
    edges = 0
    q = 0
    while q < len(order):
        S = order[q]
        q += 1
        by = {}
        for x, l in S:
            for e, y in sup["succ"][x]:
                if e not in UNOBS:
                    by.setdefault(e, set()).add((y, l))
        for e, nxt in by.items():
            T = closure(sup, P, nxt, label)
            edges += 1
            if T not in ids:
                ids[T] = len(order)
                order.append(T)
                parent[ids[T]] = (ids[S], e)
    diag.parent = parent
    return order, edges


def verifier(sup, P, limit=4_000_000):
    """Пара (нормальная трасса, трасса с отказом). Фаза 0 — трассы совпадают; us_blind переводит вторую в фазу 1.
    Возвращает: число состояний фазы 1, список нетривиальных сильно связных компонент (множества событий внутри),
    кратчайшую трассу до первой из них."""
    iV = P.idx["V"]
    # фаза 0: состояния (x, x); фаза 1: (x1, x2)
    init = (0, 0, 0)
    nodes = {init: 0}
    order = [init]
    succ = []
    q = 0
    while q < len(order):
        a, b, ph = order[q]
        q += 1
        out = []

        def add(e, y):
            j = nodes.get(y)
            if j is None:
                j = len(order)
                nodes[y] = j
                order.append(y)
            out.append((e, j))
        if ph == 0:
            for e, y in sup["succ"][a]:
                if e == FAULT:
                    add(e, (a, y, 1))                      # вторая трасса отказала, первая нет
                elif e not in UNOBS:
                    add(e, (y, y, 0))
        else:
            e2 = {}
            for e, y in sup["succ"][b]:
                if e == "collision":
                    add(e, (a, y, 1))
                elif e not in UNOBS:
                    e2.setdefault(e, []).append(y)
            for e, y in sup["succ"][a]:
                if e not in UNOBS:
                    for y2 in e2.get(e, []):
                        add(e, (y, y2, 1))
        succ.append(out)
        if len(order) > limit:
            raise RuntimeError("слишком много состояний верификатора")
    n = len(order)
    # сильно связные компоненты фазы 1 (итеративный алгоритм Тарьяна)
    idx = [-1] * n
    low = [0] * n
    onst = [False] * n
    comp = [-1] * n
    st, counter, ncomp = [], 0, 0
    comps = []
    for r in range(n):
        if idx[r] != -1 or order[r][2] != 1:
            continue
        work = [(r, 0)]
        idx[r] = low[r] = counter
        counter += 1
        st.append(r)
        onst[r] = True
        while work:
            v, i = work[-1]
            if i < len(succ[v]):
                work[-1] = (v, i + 1)
                w = succ[v][i][1]
                if idx[w] == -1:
                    idx[w] = low[w] = counter
                    counter += 1
                    st.append(w)
                    onst[w] = True
                    work.append((w, 0))
                elif onst[w]:
                    low[v] = min(low[v], idx[w])
            else:
                work.pop()
                if work:
                    u = work[-1][0]
                    low[u] = min(low[u], low[v])
                if low[v] == idx[v]:
                    members = []
                    while True:
                        w = st.pop()
                        onst[w] = False
                        comp[w] = ncomp
                        members.append(w)
                        if w == v:
                            break
                    ncomp += 1
                    comps.append(members)
    nontrivial = []
    for members in comps:
        ms = set(members)
        evs = set()
        for v in members:
            for e, w in succ[v]:
                if w in ms:
                    evs.add(e)
        if evs:
            nontrivial.append((members, evs))
    # кратчайшая трасса до первой нетривиальной компоненты
    target = set(v for members, _ in nontrivial for v in members)
    trace = None
    prev = {0: None}
    dq = deque([0])
    while dq:
        v = dq.popleft()
        if v in target:
            tr = []
            while prev[v] is not None:
                u, e = prev[v]
                tr.append(e)
                v = u
            trace = list(reversed(tr))
            break
        for e, w in succ[v]:
            if w not in prev:
                prev[w] = (v, e)
                dq.append(w)
    n1 = sum(1 for x in order if x[2] == 1)
    return n1, nontrivial, trace


def estimate(sup, P, trace):
    """Оценка состояния после наблюдаемой трассы: множество (P, A, V, метка отказа)."""
    cur = closure(sup, P, {(0, 0)}, True)
    for e in trace:
        nxt = set()
        for x, l in cur:
            for ee, y in sup["succ"][x]:
                if ee == e:
                    nxt.add((y, l))
        if not nxt:
            return None
        cur = closure(sup, P, nxt, True)
    iP, iA, iV = P.idx["P"], P.idx["A"], P.idx["V"]
    res = {}
    for x, l in cur:
        st = P.states[sup["nodes"][x][0]]
        res.setdefault((st[iP], st[iA], st[iV], "отказ" if l else "норма"), 0)
        res[(st[iP], st[iA], st[iV], "отказ" if l else "норма")] += 1
    return len(cur), sorted(res)


TRACES = [
    ["start", "c_go_pick", "at_pick"],
    ["start", "c_go_pick", "obstacle_appears", "c_stop"],
    ["start", "c_go_pick", "mission_failed"],
]
TRACES_CHECK = [["start", "us_check_ok", "c_go_pick", "at_pick"], ["start", "us_check_fail"], ["start", "us_check_ok", "c_go_pick", "mission_failed"]]


def analyse(label, P, specs, guards, out):
    sup, stats = supervised(P, specs, guards)
    iP, iV = P.idx["P"], P.idx["V"]
    out(f"--- {label} ---")
    out(f"супервизор: {len(sup['nodes'])} состояний, {sv.n_trans(sup)} переходов; удалено за синтез (управляемость, блокировка, недостижимость): {sv.totals(stats)}")
    blind = [i for i, x in enumerate(sup["nodes"]) if P.states[x[0]][iV].endswith("US_BLIND")]
    out(f"состояний с отказом (V=US_BLIND): {len(blind)}")
    # где при отказе разрешено движение платформы из состояния покоя
    still = [i for i in blind if not P.states[sup["nodes"][i][0]][iP].startswith("MOVING")]
    go = [i for i in still if any(e in ("c_go_pick", "c_go_unload") for e, _ in sup["succ"][i])]
    out(f"из них платформа не движется: {len(still)}; в них разрешено c_go_pick/c_go_unload: {len(go)}")
    if "E11" in label:
        dist = {}
        for i in go:
            k = sup["nodes"][i][-1]
            dist[k] = dist.get(k, 0) + 1
        out("  разбивка этих состояний по E11: " + ", ".join(f"{k}: {v}" for k, v in sorted(dist.items())))
    colls = sum(1 for i in range(len(sup["nodes"])) for e, _ in sup["succ"][i] if e == "collision")
    out(f"переходов collision в супервизоре: {colls}")
    obs, eo = diag(sup, P, False)
    out(f"наблюдатель: {len(obs)} состояний, {eo} переходов; максимальный размер подмножества {max(len(s) for s in obs)}")
    multi = sum(1 for s_ in obs if len({x for x, _ in s_}) > 1)
    out(f"  из них с неопределённостью (в подмножестве больше одного состояния): {multi}")
    dg, ed = diag(sup, P, True)
    cn = sum(1 for s in dg if all(l == 0 for _, l in s))
    cf = sum(1 for s in dg if all(l == 1 for _, l in s))
    cu = len(dg) - cn - cf
    out(f"диагностер: {len(dg)} состояний, {ed} переходов; нормальных {cn}, отказных (достоверно) {cf}, неопределённых {cu}")
    par = diag.parent
    first = next((i for i, s in enumerate(dg) if all(l == 1 for _, l in s)), None)
    if first is not None:
        tr, v = [], first
        while par[v] is not None:
            v, e = par[v][0], par[v][1]
            tr.append(e)
        out(f"  кратчайшая наблюдаемая трасса, по которой отказ определён достоверно ({len(tr)} событий): " + " ".join(reversed(tr)))
    # состав достоверно отказных состояний по последнему наблюдаемому событию
    lastev = {}
    for i, s in enumerate(dg):
        if i and all(l == 1 for _, l in s):
            e = par[i][1]
            lastev[e] = lastev.get(e, 0) + 1
    out("  последнее наблюдаемое событие в достоверно отказных состояниях диагностера: " + ", ".join(f"{e}: {n}" for e, n in sorted(lastev.items(), key=lambda kv: -kv[1])[:8]))
    for tr in (TRACES_CHECK if "E11" in label else TRACES):
        r = estimate(sup, P, tr)
        out("  оценка после " + " ".join(tr) + ": " + ("трасса невозможна" if r is None else f"{r[0]} пар (состояние, метка): " + "; ".join("/".join(k) for k in r[1])))
    n1, comps, trace = verifier(sup, P)
    out(f"верификатор: состояний фазы отказа {n1}; нетривиальных сильно связных компонент {len(comps)}")
    if comps:
        allev = set().union(*(e for _, e in comps))
        prog = sorted(allev - ENV)
        out(f"  события внутри циклов: {', '.join(sorted(allev))}")
        out(f"  события циклов, не относящиеся к среде/ожиданию: {', '.join(prog) if prog else 'нет'}")
        out(f"  размер наибольшей компоненты: {max(len(m) for m, _ in comps)}")
        out(f"  кратчайшая трасса до цикла ({len(trace)} событий): " + " ".join(trace))
    else:
        out("  неопределённых циклов нет: отказ диагностируем")
    return {"sup": sup, "diag": len(dg), "obs": len(obs), "uncertain": cu, "comps": comps}


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    lines = []

    def out(s=""):
        print(s)
        lines.append(s)
    out("Раздел 5: наблюдатель и диагностируемость us_blind под супервизором раздела 4")
    out(f"Ненаблюдаемые события: {', '.join(sorted(UNOBS))}; отказ: {FAULT}")
    out("")
    P = sv.Plant()
    S = sv.make_specs()
    analyse("исходная модель", P, [S[k] for k in sv.SPEC_ORDER], sv.done_guard(P.idx), out)
    out("")
    P2 = sv.Plant(plant_with_check())
    out(f"модель с самопроверкой: объект {len(P2.states)} состояний, {sum(len(v) for v in P2.succ)} переходов")
    S2 = sv.make_specs()
    analyse("с самопроверкой (E11)", P2, [S2[k] for k in sv.SPEC_ORDER] + [spec_selfcheck()], sv.done_guard(P2.idx), out)
    with open(os.path.join(HERE, "diagnoser_вывод.txt"), "w", encoding="utf8") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
