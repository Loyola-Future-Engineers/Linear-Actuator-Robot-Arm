"""2-D technical drawings generated from the 3-D model:

* general arrangement (elevation closed + open overlay, plan, end section,
  dimensions, part callouts, title block)
* printed-part sheet (two orthographic silhouettes per PLA part + extents)
* 1:1 girder templates (tiled US-Letter PDF) to glue the trusses on
"""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages
from scipy.spatial import ConvexHull

from .geometry import apply
from .style import TEXT, TEXT2

DIM = "#333333"


def _proj(ax, design, s, axes, depth_axis, depth_sign=1, alpha=1.0, outline_only=False, ls="-", parts=None,
          lw=0.35, fixture=True):
    items = []
    for p, T in design.parts_at(s):
        if parts is not None and p not in parts:
            continue
        if p.kind == "fixture" and not fixture:
            continue
        m = p.mesh_at(T)
        items.append((depth_sign * m.center_mass[depth_axis], p, m))
    items.sort(key=lambda t: t[0])
    for _, p, m in items:
        V = m.vertices[:, axes]
        col = (0.88, 0.88, 0.86) if p.kind == "fixture" else p.rgb
        if not outline_only:
            tris = V[m.faces]
            for t in tris[:: max(1, len(tris) // 400)] if len(tris) > 2000 else tris:
                ax.fill(t[:, 0], t[:, 1], color=col, lw=0.15, ec=col, alpha=alpha)
        try:
            h = ConvexHull(V)
            hv = V[h.vertices]
            ax.plot(np.r_[hv[:, 0], hv[0, 0]], np.r_[hv[:, 1], hv[0, 1]], color="#2b2b2b" if not outline_only else "#888888",
                    lw=lw, ls=ls, alpha=0.9)
        except Exception:
            pass


def dim_h(ax, x0, x1, y, text, off=0, fs=7):
    ax.annotate("", (x0, y), (x1, y), arrowprops=dict(arrowstyle="<->", color=DIM, lw=0.6, shrinkA=0, shrinkB=0))
    ax.text((x0 + x1) / 2, y + off, text, ha="center", va="bottom", fontsize=fs, color=DIM,
            bbox=dict(fc="white", ec="none", pad=0.3))


def dim_v(ax, x, y0, y1, text, fs=7):
    ax.annotate("", (x, y0), (x, y1), arrowprops=dict(arrowstyle="<->", color=DIM, lw=0.6, shrinkA=0, shrinkB=0))
    ax.text(x, (y0 + y1) / 2, text, ha="center", va="center", fontsize=fs, color=DIM, rotation=90,
            bbox=dict(fc="white", ec="none", pad=0.3))


def general_arrangement(model, path):
    """Mounting layout: plan view and side elevation of the vehicle with key dimensions and a part key."""
    fig = plt.figure(figsize=(16.5, 10.5), dpi=110)
    gs = fig.add_gridspec(2, 2, width_ratios=[2.2, 1.0], wspace=0.06, hspace=0.12, left=0.03, right=0.98, top=0.92, bottom=0.08)
    axP = fig.add_subplot(gs[0, 0]); axS = fig.add_subplot(gs[1, 0]); axK = fig.add_subplot(gs[:, 1])
    vis = [p for p in model.parts if p.category != "shell"]
    _proj(axP, model, 0.0, [0, 1], 2, 1, parts=vis)
    _proj(axS, model, 0.0, [0, 2], 1, -1)
    d = model.d
    V = np.vstack([p.mesh.vertices for p in model.parts])
    lo, hi = V.min(0), V.max(0)
    for ax in (axP, axS):
        ax.set_aspect("equal"); ax.axis("off")
    axP.set_title("PLAN, shell removed (PROVISIONAL chassis dimensions - measure before fitting)", loc="left", fontsize=9, color=TEXT)
    axS.set_title("SIDE ELEVATION with the teardrop shell, lowered 8 mm", loc="left", fontsize=9, color=TEXT)
    dim_h(axP, -d["wheelbase"] / 2, d["wheelbase"] / 2, lo[1] - 10, f"wheelbase {d['wheelbase']:.0f} (provisional)")
    dim_v(axP, hi[0] + 10, -d["track"] / 2, d["track"] / 2, f"track {d['track']:.0f}")
    dim_h(axS, lo[0], hi[0], hi[2] + 8, f"length {hi[0] - lo[0]:.0f}")
    dim_v(axS, hi[0] + 10, 0, hi[2], f"height {hi[2]:.0f}")
    for p in model.parts:
        if p.kind == "pla":
            c = p.mesh.center_mass
            axP.annotate(f"{p.pid}\n({c[0]:.0f}, {c[1]:.0f})", (c[0], c[1]), xytext=(c[0] + 12, c[1] + 18), fontsize=6.5,
                         arrowprops=dict(arrowstyle="-", lw=0.5, color="#666"))
    axK.axis("off")
    seen = {}
    for p in model.parts:
        seen.setdefault(p.pid, p)
    groups = [("PRINTED (this repo)", "pla"), ("COMMERCIAL UPGRADE PARTS", "commercial"), ("BODY SHELL", "shell"),
              ("STOCK / REFERENCE (provisional)", "stock"), ("TYRES", "tire")]
    y = 1.0
    for lab, kind in groups:
        items = [f"{pid}  {p.desc[:52]}" for pid, p in seen.items() if p.kind == kind]
        if not items:
            continue
        axK.text(0, y, lab, fontsize=8.5, weight="bold", color=TEXT, va="top")
        axK.text(0, y - 0.025, "\n".join(items), fontsize=6.8, family="monospace", color=TEXT, va="top")
        y -= 0.05 + 0.019 * len(items)
    axK.text(0, 0.02, "Coordinates of printed parts: (x forward, y left) from the\nchassis centre, mm.  All chassis values provisional.", fontsize=7, color=TEXT2)
    fig.text(0.03, 0.955, f"MOUNTING LAYOUT - {model.title[:90]}", fontsize=13, weight="bold", color=TEXT)
    fig.savefig(path, facecolor="white")
    plt.close(fig)


def pla_sheet(design, path):
    uniq = []
    for p in design.parts:
        if p.kind == "pla" and p.pid not in [q.pid for q in uniq]:
            uniq.append(p)
    if not uniq:
        return False
    n = len(uniq)
    cols = 4
    rows = int(np.ceil(n / cols))
    fig, axes = plt.subplots(rows, cols * 2, figsize=(16, 2.6 * rows + 0.8), dpi=110)
    axes = np.atleast_2d(axes)
    for k in range(rows * cols):
        a1, a2 = axes[k // cols, 2 * (k % cols)], axes[k // cols, 2 * (k % cols) + 1]
        a1.axis("off"); a2.axis("off")
        if k >= n:
            continue
        p = uniq[k]
        m = p.local_mesh
        for ax, ix, iy, lab in ((a1, 0, 2, "front (X-Z)"), (a2, 0, 1, "top (X-Y)")):
            V = m.vertices[:, [ix, iy]]
            for t in V[m.faces]:
                ax.fill(t[:, 0], t[:, 1], color=p.rgb, lw=0.1, ec=p.rgb)
            ax.set_aspect("equal")
            lo, hi = V.min(0), V.max(0)
            ax.set_xlim(lo[0] - 6, hi[0] + 6); ax.set_ylim(lo[1] - 9, hi[1] + 6)
            ax.text(lo[0], lo[1] - 7, f"{hi[0] - lo[0]:.1f} x {hi[1] - lo[1]:.1f}", fontsize=6.5, color=TEXT2)
            ax.set_title(f"{p.pid} {lab}" if ax is a1 else lab, fontsize=7.5, color=TEXT, loc="left")
        ext = np.sort(m.extents)[::-1]
        a1.text(0.0, -0.18, f"{p.desc}; bbox {ext[0]:.0f}x{ext[1]:.0f}x{ext[2]:.0f} mm", transform=a1.transAxes,
                fontsize=6.5, color=TEXT2)
    fig.suptitle(f"{design.title}: printed parts, overall dimensions in mm", x=0.01, ha="left",
                 fontsize=12, weight="bold", color=TEXT)
    fig.tight_layout()
    fig.savefig(path, facecolor="white")
    plt.close(fig)
    return True


