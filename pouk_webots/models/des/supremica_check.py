"""Сверка собственной реализации (des.py, supervisor.py) с Supremica/Waters (разделы 3.8, 4.4, 4.5).

Что делает:
  1) берёт автоматы объекта (automata.py) и спецификации (supervisor.py), пишет их в текстовые файлы supremica/cases/*.txt;
  2) запускает SupremicaCheck.java: программа собирает из файлов модель Waters (ProductDESProxy) и вызывает
     MonolithicSynthesizer, MonolithicConflictChecker и MonolithicSynchronousProductBuilder из Supremica.jar;
  3) считает те же числа своей реализацией и печатает таблицу «своя / Supremica»; расхождение помечается словом РАСХОЖДЕНИЕ.

Запуск (нужен JDK 11+ и Supremica.jar с библиотеками из дистрибутива Supremica):
    python supremica_check.py --cp "путь/к/Supremica.jar"
Если задать переменную SUPREMICA_CP, ключ --cp не нужен. Вывод также пишется в supremica_вывод.txt.
Опция --only-export только записывает файлы supremica/cases/*.txt (для запуска Java вручную).
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import time

import supervisor as sv
from automata import EVENTS, Aut, build_plant
from des import compose, HERE

CASES = os.path.join(HERE, "supremica", "cases")


def aut_lines(a, kind, alpha=None):
    """Автомат -> строки файла. Состояния нумеруются s0, s1, ... в порядке a.states; alpha — алфавит (для спецификаций)."""
    alpha = sorted(alpha if alpha is not None else a.alphabet)
    nm = {s: f"s{i}" for i, s in enumerate(a.states)}
    out = [f"aut {a.short} {kind}", "alpha " + " ".join(alpha)]
    for s in a.states:
        out.append(f"state {nm[s]}" + (" init" if s == a.init else "") + (" marked" if s in a.marked else ""))
    for (s, e), d in a.trans.items():
        out.append(f"tr {nm[s]} {e} {nm[d]}")
    out.append("end")
    return out


def state_spec_aut(plant):
    """E3 как автомат: копия композиции P, A, G, I; mission_done разрешено только в сочетании AT_UNLOAD, Q0, OPEN, ON_TABLE."""
    sub = [a for a in plant if a.short in ("P", "A", "G", "I")]
    init, graph = compose(sub)
    names = {x: f"q{i}" for i, x in enumerate(graph)}
    ok = lambda x: x[0] == "AT_UNLOAD" and x[1] == "Q0" and x[2] == "OPEN" and x[3] == "ON_TABLE"   # порядок sub: P, A, G, I
    idx = {a.short: i for i, a in enumerate(sub)}
    ok = lambda x: (x[idx["P"]], x[idx["A"]], x[idx["G"]], x[idx["I"]]) == ("AT_UNLOAD", "Q0", "OPEN", "ON_TABLE")
    a = Aut("Запрет mission_done вне выгрузки", "E3", list(names.values()), names[init], list(names.values()))
    alpha = set()
    for x, outs in graph.items():
        for e, y in outs:
            if e == "mission_done" and not ok(x):
                continue
            a.trans[(names[x], e)] = names[y]
            alpha.add(e)
    a.alpha = alpha | {"mission_done"}
    return a


def write_case(name, op, plant, specs):
    """Файл случая: события с видом (C/U), автоматы объекта, спецификации. specs — список Aut."""
    os.makedirs(CASES, exist_ok=True)
    lines = [f"op {op}"]
    used = set()
    for a in plant:
        used |= a.alphabet
    for s in specs:
        used |= s.alphabet | getattr(s, "alpha", set())
    for e in sorted(used):
        lines.append(f"event {e} {'C' if EVENTS[e][0] else 'U'}")
    for a in plant:
        lines += aut_lines(a, "PLANT")
    for s in specs:
        lines += aut_lines(s, "SPEC", s.alphabet | getattr(s, "alpha", set()))
    with open(os.path.join(CASES, name + ".txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def own_synth(P, specs, guards=None):
    pr = sv.product(P, specs, guards or {})
    alive, stats, _ = sv.synthesize(pr)
    sup = sv.shrink(pr, alive)
    return len(sup["nodes"]), sv.n_trans(sup), sum(sup["marked"]), sup


def same_graph(own, path):
    """Сравнение двух детерминированных автоматов от начального состояния: совпадают наборы разрешённых событий и маркировка
    в каждой паре состояний, соответствие состояний взаимно однозначно. Возвращает (совпадают, число пар)."""
    ws, wtr, winit = {}, {}, None
    with open(path, encoding="utf-8") as f:
        for line in f:
            t = line.split()
            if t[0] == "state":
                ws[t[1]] = "marked" in t[2:]
                if "init" in t[2:]:
                    winit = t[1]
            elif t[0] == "tr":
                wtr.setdefault(t[1], {})[t[2]] = t[3]
    if winit is None or len(ws) != len(own["nodes"]):
        return False, 0
    f_map, b_map, q = {0: winit}, {winit: 0}, [0]
    k = 0
    while k < len(q):
        x = q[k]
        k += 1
        w = f_map[x]
        oe = {}
        for e, y in own["succ"][x]:
            oe[e] = y
        we = wtr.get(w, {})
        if set(oe) != set(we) or bool(own["marked"][x]) != ws[w]:
            return False, k
        for e, y in oe.items():
            v = we[e]
            if y in f_map:
                if f_map[y] != v:
                    return False, k
            elif v in b_map:
                return False, k
            else:
                f_map[y], b_map[v] = v, y
                q.append(y)
    return len(f_map) == len(ws), len(f_map)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cp", default=os.environ.get("SUPREMICA_CP", ""), help="classpath: Supremica.jar и библиотеки (разделитель — как в ОС)")
    ap.add_argument("--java", default=shutil.which("java") or "java")
    ap.add_argument("--only-export", action="store_true")
    args = ap.parse_args()
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    log = []

    def out(s=""):
        print(s)
        log.append(s)

    t0 = time.time()
    P1, P2 = sv.Plant(build_plant(1)), sv.Plant(build_plant(2))
    guards = sv.done_guard(P2.idx)
    S = sv.make_specs(True)
    E3 = state_spec_aut(P2.auts)
    S1 = sv.make_specs(False, with_e9=False)

    # ---- случаи: (имя, операция, автоматы объекта, спецификации, ожидание по своей реализации)
    cases, expect = [], {}

    def add(name, op, plant, specs, exp, sup=None):
        write_case(name, op, plant, specs)
        if sup is not None:
            exp = dict(exp, sup=sup)
        cases.append(name)
        expect[name] = exp

    # 1-2. объект: неблокируемость и синтез «только неблокируемость»
    for tag, P in (("v1", P1), ("v2", P2)):
        init, graph = compose(P.auts)
        from des import blocking, shortest_trace
        bl, _ = blocking(P.auts, init, graph)
        tr = shortest_trace(init, graph, bl) if bl else None
        add(f"plant_{tag}_conflict", "conflict", P.auts, [], {"nonblocking": not bl, "trace_len": len(tr) if tr else 0})
        n, t, m, sp_ = own_synth(P, [])
        add(f"plant_{tag}_synth", "synth", P.auts, [], {"states": n, "transitions": t, "marked": m}, sup=sp_)
    add("plant_v2_product", "product", P2.auts, [], {"states": len(P2.states), "transitions": sum(len(v) for v in P2.succ)})

    # 3. монолитный синтез E0..E10 + E3
    allsp = [S[k] for k in sv.SPEC_ORDER]
    n, t, m, sp_ = own_synth(P2, allsp, guards)
    add("mono_final", "synth", P2.auts, allsp + [E3], {"states": n, "transitions": t, "marked": m}, sup=sp_)

    # 4. каждая спецификация отдельно (модульный синтез)
    for k in sv.SPEC_ORDER + ["E3"]:
        sp = [S[k]] if k != "E3" else []
        n, t, m, sp_ = own_synth(P2, sp, guards if k == "E3" else {})
        add(f"spec_{k}", "synth", P2.auts, [S[k]] if k != "E3" else [E3], {"states": n, "transitions": t, "marked": m}, sup=sp_)

    # 5. первая версия E2: монолитный синтез E0..E8 + E3 и модульный набор
    s1 = list(S1.values())
    n, t, m, sp_ = own_synth(P2, s1, guards)
    add("mono_e2v1", "synth", P2.auts, s1 + [E3], {"states": n, "transitions": t, "marked": m}, sup=sp_)
    mods1 = sv.modular(P2, S1, guards)
    j1 = sv.joint(P2, S1, guards, mods1)
    bs = set(j1["blocking"])
    tr1 = sv.bfs_trace(j1, lambda i: i in bs)
    add("modular_e2v1", "modular", P2.auts, s1 + [E3],
        {"nonblocking": not bs, "trace_len": len(tr1) if tr1 else 0, "joint_states": len(j1["nodes"]), "joint_transitions": sum(len(v) for v in j1["succ"])})
    # 6. итоговый набор модулей
    mods = sv.modular(P2, S, guards)
    jn = sv.joint(P2, S, guards, mods)
    add("modular_final", "modular", P2.auts, allsp + [E3],
        {"nonblocking": not jn["blocking"], "trace_len": 0, "joint_states": len(jn["nodes"]), "joint_transitions": sum(len(v) for v in jn["succ"])})
    # 7. пары E2(v1) + E0, E2(v1) + E5
    for k in ("E0", "E5"):
        n, t, m, sp_ = own_synth(P2, [S1["E2"], S1[k]], {})
        add(f"pair_E2v1_{k}", "synth", P2.auts, [S1["E2"], S1[k]], {"states": n, "transitions": t, "marked": m}, sup=sp_)
    # 8. строгое R1
    r1 = sv.spec_r1_strict()
    n, t, m, sp_ = own_synth(P2, [r1], {})
    add("r1_strict", "synth", P2.auts, [r1], {"states": n, "transitions": t, "marked": m}, sup=sp_)
    for tag, r in (("strict", sv.spec_r1_strict()), ("weak", sv.spec_r1_weak())):
        n, t, m, sp_ = own_synth(P2, allsp + [r], guards)
        add(f"mono_r1_{tag}", "synth", P2.auts, allsp + [E3, r], {"states": n, "transitions": t, "marked": m}, sup=sp_)
    out(f"Файлов случаев записано: {len(cases)} (папка {CASES}); свои расчёты: {time.time() - t0:.0f} с")
    if args.only_export:
        return
    if not args.cp:
        out("Не задан classpath Supremica (--cp или SUPREMICA_CP); файлы случаев записаны, запуск Java пропущен.")
        return
    java_src = os.path.join(HERE, "SupremicaCheck.java")
    files = [os.path.join(CASES, c + ".txt") for c in cases]
    cmd = [args.java, "-Xmx3g", "-cp", args.cp, java_src] + files
    t1 = time.time()
    dump = tempfile.mkdtemp(prefix="supremica_dump_")
    env = dict(os.environ, SUPREMICA_DUMP=dump)
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", env=env)
    out(f"Supremica: {time.time() - t1:.0f} с; код возврата {res.returncode}")
    if res.returncode:
        out(res.stderr[-3000:])
        return
    got = {}
    for line in res.stdout.splitlines():
        parts = line.split()
        if len(parts) < 2:
            continue
        kv = dict(p.split("=", 1) for p in parts[2:] if "=" in p)
        got.setdefault(parts[1], []).append((parts[0], kv))
    bad = 0

    def cmp(label, mine, theirs):
        nonlocal bad
        same = str(mine) == str(theirs)
        bad += 0 if same else 1
        out(f"  {label}: своя {mine}; Supremica {theirs}; {'совпадает' if same else 'РАСХОЖДЕНИЕ'}")

    out("")
    for c in cases:
        ex = expect[c]
        if c.startswith("modular_"):
            continue
        out(f"== {c} ==")
        r = got.get(c, [])
        if not r:
            out("  результата нет")
            bad += 1
            continue
        kv = r[0][1]
        if "states" in ex and r[0][0] == "synth":
            cmp("состояний супервизора", ex["states"], kv.get("states"))
            cmp("переходов", ex["transitions"], kv.get("transitions"))
            cmp("маркированных", ex["marked"], kv.get("marked"))
            dp = os.path.join(dump, c + ".sup.txt")
            if "sup" in ex and os.path.exists(dp):
                ok, k = same_graph(ex["sup"], dp)
                bad += 0 if ok else 1
                out(f"  графы совпадают с точностью до переименования состояний (обход от начального, {k} пар): {'да' if ok else 'РАСХОЖДЕНИЕ'}")
            elif "sup" in ex and ex["states"]:
                out("  выгрузка супервизора не найдена, сравнение графов пропущено")
        elif r[0][0] == "product":
            cmp("состояний произведения", ex["states"], kv.get("states"))
            cmp("переходов произведения", ex["transitions"], kv.get("transitions"))
        elif r[0][0] == "conflict":
            cmp("неблокирующая", ex["nonblocking"], kv.get("nonblocking") == "true")
            if not ex["nonblocking"]:
                cmp("длина кратчайшей трассы в блокировку", ex["trace_len"], kv.get("trace_len"))
    # модульные случаи: последние две строки — неконфликтность и произведение супервизоров
    for c in ("modular_e2v1", "modular_final"):
        ex = expect[c]
        out(f"== {c} (набор модульных супервизоров) ==")
        conf = [x for x in got.get(c + ":sups", []) if x[0] == "conflict"]
        prod = [x for x in got.get(c + ":joint", []) if x[0] == "product"]
        if conf:
            cmp("неблокирующая совместная работа", ex["nonblocking"], conf[0][1].get("nonblocking") == "true")
            if not ex["nonblocking"]:
                cmp("длина кратчайшей трассы в блокировку", ex["trace_len"], conf[0][1].get("trace_len"))
        if prod:
            cmp("состояний совместной работы", ex["joint_states"], prod[0][1].get("states"))
            cmp("переходов совместной работы", ex["joint_transitions"], prod[0][1].get("transitions"))
    # контроль чувствительности сравнения графов: в своём супервизоре удаляется один переход — сравнение обязано дать «нет»
    dp = os.path.join(dump, "mono_final.sup.txt")
    if os.path.exists(dp):
        own = expect["mono_final"]["sup"]
        x = max(range(len(own["succ"])), key=lambda i: len(own["succ"][i]))
        cut = {"nodes": own["nodes"], "marked": own["marked"], "succ": [list(v) for v in own["succ"]]}
        cut["succ"][x] = cut["succ"][x][:-1]
        ok_cut, _ = same_graph(cut, dp)
        out("")
        out(f"контроль: с удалённым одним переходом в своём супервизоре графы {'совпали (контроль не пройден)' if ok_cut else 'не совпадают (контроль пройден)'}")
        bad += 1 if ok_cut else 0
    out("")
    out(f"Итог: расхождений {bad}")
    with open(os.path.join(HERE, "supremica_вывод.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(log) + "\n")
        f.write("\n--- сырой вывод Supremica ---\n" + res.stdout)
    shutil.rmtree(dump, ignore_errors=True)


if __name__ == "__main__":
    main()
