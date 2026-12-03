"""Matplotlib charts (palette: validated reference categorical palette,
light mode; text in neutral inks, thin marks, recessive grid)."""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
TEXT, TEXT2, GRID, AXIS = "#191919", "#666666", "#e9e9e9", "#bdbdbd"
CRIT = "#d03238"


def style(ax, title=None, sub=None):
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    for k, sp in ax.spines.items():
        if k in ("top", "right"):
            sp.set_visible(False)
        else:
            sp.set_color(AXIS)
    ax.tick_params(colors=TEXT2, labelsize=8.5)
    ax.xaxis.label.set_color(TEXT2)
    ax.yaxis.label.set_color(TEXT2)
    if title:
        ax.set_title(title, loc="left", fontsize=11, color=TEXT, weight="bold", pad=16 if sub else 8)
    if sub:
        ax.text(0, 1.015, sub, transform=ax.transAxes, fontsize=8.5, color=TEXT2, va="bottom")


