"""Рис. 5: автоматы спецификаций E0…E9 (раздел 4). Вызывается из supervisor.py.
Петли на состоянии подписаны под рамкой; E3 — запрет комбинации, автомата не имеет."""
import math
import textwrap

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

LAYOUT = {   # положения состояний в панели [-1, 1]
    "E0": {"W": (-0.8, 0), "S": (0, 0), "END": (0.8, 0)},
    "E1": {"FREE": (0, 0.7), "BUSY_P": (-1.1, -0.55), "BUSY_A": (1.1, -0.55)},
    "E2": {"h0p0": (-0.8, 0.5), "h0p1": (0.8, 0.5), "h1p0": (-0.8, -0.5), "h1p1": (0.8, -0.5)},
    "E4": {"OK": (-0.5, 0), "LOST": (0.5, 0)},
    "E5": {"RUN": (-0.5, 0), "LATE": (0.5, 0)},
    "E6": {"T0": (-1.05, 0), "T1": (-0.35, 0), "T2": (0.35, 0), "T3": (1.05, 0)},
    "E7": {"N0": (-1.05, 0), "N1": (-0.35, 0), "N2": (0.35, 0), "CAUSE": (1.05, 0)},
    "E8": {"NO": (-0.8, 0.5), "GO": (0.8, 0.5), "NX": (-0.8, -0.5), "GX": (0.8, -0.5)},
    "E9": {"FREE": (-0.5, 0), "BUSY": (0.5, 0)},
    "E10": {"OK": (-0.5, 0), "HIT": (0.5, 0)},
}
ORDER = ["E0", "E1", "E2", "E4", "E5", "E6", "E7", "E8", "E9", "E10"]


ARM = {"c_arm_to_pre", "c_arm_approach", "c_arm_carry", "c_arm_to_place"}
DONE = {"pre_done", "appr_done", "carry_done", "place_done"}


def shorten(evs):
    evs = list(evs)
    for grp, name in ((ARM, "c_arm_* (4)"), (DONE, "*_done (4)"), ({"c_go_pick", "c_go_unload"}, "c_go_*")):
        if grp <= set(evs):
            evs = [e for e in evs if e not in grp] + [name]
    return evs


def wrap(evs, w):
    return "\n".join(textwrap.wrap(", ".join(evs), w, break_long_words=False))


def draw_one(ax, k, s):
    pos = LAYOUT[k]
    ax.set_xlim(-1.6, 1.6)
    ax.set_ylim(-1.0, 1.0)
    ax.axis("off")
    groups, loops, notes = {}, {}, []
    for (a, e), b in s.trans.items():
        if a == b:
            loops.setdefault(a, []).append(e)
        elif k == "E6" and b == "T0":
            continue
        elif k == "E7" and b == "CAUSE" and (a != "N2" or e != "grasp_miss"):
            continue
        else:
            groups.setdefault((a, b), []).append(e)
    if k == "E6":
        notes.append("grasp_ok: T1, T2, T3 -> T0")
    if k == "E7":
        notes.append("N0, N1, N2 -> CAUSE: deadline, collision, item_lost, item_fell, dropped_on_release")
    both = {(a, b) for (a, b) in groups if (b, a) in groups}
    for (a, b), evs in groups.items():
        (x1, y1), (x2, y2) = pos[a], pos[b]
        dx, dy = x2 - x1, y2 - y1
        rad = 0.3 if (a, b) in both else 0.0
        ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
                    arrowprops=dict(arrowstyle="-|>", color="#333", lw=1.1, shrinkA=17, shrinkB=17,
                                    connectionstyle=f"arc3,rad={rad}"))
        ox, oy = rad * dy, -rad * dx
        mx, my = (x1 + x2) / 2 + 0.5 * ox, (y1 + y2) / 2 - 0.5 * rad * dx * 1.0
        if rad == 0:
            oy = 0.01
            if abs(dy) < 1e-9:
                my += 0.17
        ha = "left" if ox > 0.05 else "right" if ox < -0.05 else "center"
        va = "bottom" if oy > 0.05 else "top" if oy < -0.05 else ("bottom" if abs(dx) > abs(dy) else "center")
        ax.text(mx + (0.04 if ha == "left" else -0.07 if ha == "right" else 0), my, wrap(shorten(evs), (10 if k == "E1" else 18) if ha != "center" else (14 if abs(dx) < 0.8 else 26)),
                fontsize=7.0, ha=ha, va=va, bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.85))
    for n, (x, y) in pos.items():
        init = (n == s.init)
        ax.add_patch(plt.Circle((x, y), 0.14, fc="#dfe9f7" if init else "white", ec="#1f4e8c", lw=2.0 if init else 1.2, zorder=3))
        ax.text(x, y, n, fontsize=7.5, ha="center", va="center", zorder=4)
        if init:
            ax.annotate("", xy=(x - 0.15, y), xytext=(x - 0.36, y), arrowprops=dict(arrowstyle="-|>", color="#1f4e8c"), zorder=2)
    ax.set_title(f"{k}. {s.name}", fontsize=9.5, loc="left")
    txt = [wrap(shorten(e), 70).replace("\n", " ") and f"{n}: {', '.join(shorten(e))}" for n, e in loops.items()]
    note = "петли: " + "; ".join(txt) if txt else ""
    if notes:
        note = (note + "\n" if note else "") + "; ".join(notes)
    if note:
        ax.text(-1.6, -1.0, "\n".join(textwrap.fill(p, 80, break_long_words=False) for p in note.split("\n")), fontsize=6.8, ha="left", va="bottom", color="#444")


def draw_specs(S, path):
    fig, axes = plt.subplots(4, 3, figsize=(16, 16.5))
    for ax, k in zip(axes.flat, ORDER):
        draw_one(ax, k, S[k])
    for ax in list(axes.flat)[len(ORDER):]:
        ax.axis("off")
    fig.suptitle("Рис. 5. Автоматы спецификаций E0–E2, E4–E10 (E3 — запрет mission_done вне сочетания P=AT_UNLOAD, A=Q0, G=OPEN, I=ON_TABLE)", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(path, dpi=130)
    plt.close(fig)
