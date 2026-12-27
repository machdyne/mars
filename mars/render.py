"""Render the copper of a board to PNG (for reviews and the docs).

    python3 -m mars.render BOARD OUT.png [x0 x1 y0 y1]
"""

import sys

from .board import Board

COLORS = {"F.Cu": "#c83434", "In1.Cu": "#7f7f7f", "In2.Cu": "#c8a034", "In3.Cu": "#34a0c8", "B.Cu": "#3464c8"}


def render(board, out, window=None, title=None, nets=None, layers=None, dpi=200):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as MPoly, Circle
    b = board if isinstance(board, Board) else Board(board)
    fig, ax = plt.subplots(figsize=(10, 10 * ((window[3] - window[2]) / (window[1] - window[0])) if window else 8))
    ax.set_facecolor("#101010")
    order = [l for l in reversed(b.copper)]
    for ly in order:
        if layers and ly not in layers:
            continue
        col = COLORS.get(ly, "#888888")
        for p in b.pads:
            if ly in p.layers:
                g = p.geom
                for gg in getattr(g, "geoms", [g]):
                    ax.add_patch(MPoly(list(gg.exterior.coords), closed=True, fc=col, ec="none", alpha=0.45))
        for t in b.tracks:
            if t.layer != ly or (nets and t.net not in nets):
                continue
            g = t.geom().buffer(t.width / 2, 8)
            ax.add_patch(MPoly(list(g.exterior.coords), closed=True, fc=col, ec="none", alpha=0.85))
    for v in b.vias:
        if nets and v.net not in nets:
            continue
        ax.add_patch(Circle((v.x, v.y), v.size / 2, fc="#d0d0d0", ec="none"))
        ax.add_patch(Circle((v.x, v.y), v.drill / 2, fc="#101010", ec="none"))
    if b.outline is not None:
        x, y = b.outline.exterior.xy
        ax.plot(x, y, color="#e0e000", lw=0.8)
    if window:
        ax.set_xlim(window[0], window[1])
        ax.set_ylim(window[3], window[2])
    else:
        x0, y0, x1, y1 = b.outline.bounds if b.outline is not None else (0, 0, 100, 100)
        ax.set_xlim(x0, x1)
        ax.set_ylim(y1, y0)
    ax.set_aspect("equal")
    ax.tick_params(colors="#888888", labelsize=7)
    if title:
        ax.set_title(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(out, dpi=dpi)
    plt.close(fig)


if __name__ == "__main__":
    w = tuple(map(float, sys.argv[3:7])) if len(sys.argv) >= 7 else None
    render(sys.argv[1], sys.argv[2], w)
