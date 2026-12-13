"""Рис. 6: архитектура контроллера с супервизором (раздел 4.8). Запуск: python architecture_fig.py"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

HERE = os.path.dirname(os.path.abspath(__file__))


def box(ax, x, y, w, h, text, fc="#eef3fb", ec="#1f4e8c", fs=9, bold=False):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08", fc=fc, ec=ec, lw=1.4))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs, fontweight="bold" if bold else "normal")


def arrow(ax, p, q, text="", dy=0.12, ha="center", color="#333"):
    ax.annotate("", xy=q, xytext=p, arrowprops=dict(arrowstyle="-|>", color=color, lw=1.3))
    if text:
        ax.text((p[0] + q[0]) / 2, (p[1] + q[1]) / 2 + dy, text, ha=ha, va="bottom", fontsize=8,
                bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.9))


def main():
    fig, ax = plt.subplots(figsize=(13, 5.9))
    ax.set_xlim(0, 13)
    ax.set_ylim(0.2, 6.0)
    ax.axis("off")
    # Webots
    box(ax, 0.2, 0.4, 2.2, 5.4, "", fc="#f6f6f6", ec="#777")
    ax.text(1.3, 5.55, "Сцена Webots", ha="center", fontsize=9.5, fontweight="bold")
    box(ax, 0.4, 3.9, 1.8, 1.2, "датчики:\nпальцев, суставов,\nультразвук, камера,\nэталонные координаты", fs=8)
    box(ax, 0.4, 0.6, 1.8, 1.4, "исполнители:\nколёса wheel1…4,\nсуставы руки,\nпальцы", fs=8)
    # контроллер
    box(ax, 3.0, 0.4, 9.8, 5.4, "", fc="#fcfcfc", ec="#999")
    ax.text(7.9, 5.55, "Контроллер миссии (шаг 32 мс)", ha="center", fontsize=9.5, fontweight="bold")
    box(ax, 3.3, 3.9, 2.4, 1.2, "Генератор событий\n(пороги, допуски 2.4,\nтаймеры обнаружения 2.2)", fs=8.5)
    box(ax, 6.2, 3.9, 3.0, 1.2, "Супервизор\nsupervisor.json: 43 448 состояний\nallowed(e) / observe(e)", fc="#fff2d9", ec="#b26a00", fs=8.5, bold=True)
    box(ax, 9.9, 3.9, 2.6, 1.2, "Журнал\nотклонённых команд,\nсобытий вне модели", fs=8.5)
    box(ax, 3.3, 1.9, 2.8, 1.3, "Планировщик миссии\n(автомат transitions:\nнавыки и повторы)", fs=8.5)
    box(ax, 6.9, 1.9, 2.5, 1.3, "Навыки:\nDriveTo, GraspItem,\nUnloadToTable", fs=8.5)
    box(ax, 9.9, 1.9, 2.6, 1.3, "Драйверы:\nскорости колёс, ik_num,\nsetPosition пальцев", fs=8.5)
    arrow(ax, (2.2, 4.5), (3.3, 4.5), "показания")
    arrow(ax, (5.7, 4.5), (6.2, 4.5), "события")
    arrow(ax, (9.2, 4.5), (9.9, 4.5), "")
    arrow(ax, (4.7, 3.9), (4.7, 3.2), "")
    arrow(ax, (5.2, 3.2), (6.7, 3.9), "команда?", dy=0.0)
    arrow(ax, (7.7, 3.9), (7.9, 3.2), "")
    ax.text(8.0, 3.45, "разрешено", fontsize=8, ha="left")
    arrow(ax, (9.4, 2.55), (9.9, 2.55), "")
    ax.plot([11.2, 11.2], [1.9, 1.0], color="#333", lw=1.3)
    arrow(ax, (11.2, 1.0), (2.2, 1.0), "команды колёсам, руке и пальцам (только после allowed())", dy=0.05)
    ax.text(7.9, 0.5, "Несовпадение с моделью: observe(e) = False, остановка и исход MISSION_FAILED (TIMEOUT)", ha="center", fontsize=8, color="#8a1c1c")
    ax.set_title("Рис. 6. Архитектура контроллера с супервизором (раздел 4.8)", fontsize=11)
    fig.savefig(os.path.join(HERE, "..", "..", "figures", "fig_architecture.png"), dpi=130, bbox_inches="tight")


if __name__ == "__main__":
    main()
