"""Lid sticker at 1:1 for the BusPill case (needs matplotlib).

python aufkleber.py OUTDIR            -> SVG and an A4 PDF
python aufkleber.py OUTDIR Deckel.stl -> also check.png: the real lid outline in red on top
Coordinates are the board frame of the CAD model, in mm.
"""
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

plt.rcParams.update({"font.family": "Arial", "svg.fonttype": "path", "pdf.fonttype": 42})
BG, FG, DIM = "#14202b", "#ffffff", "#9fb3c4"
RED, BLK, ORG, GRN, BLU, VIO, GRY, TEAL = "#d8433b", "#000000", "#e08a1e", "#3f9d58", "#2f7fd0", "#8a5cc9", "#4a5b69", "#1c9aa0"


class Sticker:
    def __init__(s, ax, x0, y0, x1, y1, r=2.2, ox=0, oy=0):
        s.ax, s.ox, s.oy = ax, ox, oy
        s.box(x0, y0, x1, y1, BG, r)

    def box(s, x0, y0, x1, y1, color, r=0.0):
        s.ax.add_patch(FancyBboxPatch((x0 + r + s.ox, y0 + r + s.oy), x1 - x0 - 2 * r, y1 - y0 - 2 * r,
                                      boxstyle=f"round,pad={r}" if r else "square,pad=0", fc=color, ec="none", lw=0))

    def cut(s, x0, y0, x1, y1):  # white = cut away
        s.box(x0, y0, x1, y1, "white")

    def text(s, x, y, t, cap=1.5, color=FG, ha="center", bold=True, rot=0):  # cap = capital height in mm
        s.ax.text(x + s.ox, y + s.oy - (0 if rot else cap / 2), t, fontsize=cap / 0.716 * 72 / 25.4, color=color, ha=ha,
                  va="center" if rot else "baseline", rotation=rot, rotation_mode="anchor" if not rot else "default",
                  fontweight="bold" if bold else "normal")

    def pill(s, x0, x1, y, t, color, cap=1.4, h=2.1):
        s.box(x0, y - h / 2, x1, y + h / 2, color, 0.5)
        s.text((x0 + x1) / 2, y, t, cap)


def sticker(ax, ox=0, oy=0):
    s = Sticker(ax, -1.9, -1.9, 24.76, 61.24, ox=ox, oy=oy)
    # right row: pin n (1 = B12) at y = 2.54 n; the slot shows 6 (PA9) to 20 (3V3)
    pins = [("TX", "A9", GRN), ("RX", "A10", GRN), None, None, ("CS", "A15", BLU), ("SCK", "B3", BLU), ("MISO", "B4", BLU),
            ("MOSI*", "B5", BLU), ("SCL", "B6", VIO), ("SDA", "B7", VIO), ("EN", "B8", TEAL), ("IO0", "B9", TEAL),
            ("5V", "", RED), ("GND", "", BLK), ("3V3", "", ORG)]
    for k, p in enumerate(pins):
        y = 2.54 * (6 + k)
        if p:
            s.pill(13.3 if y < 20.5 else 11.3, 16.9, y, p[0], p[2], 1.25)
            s.text(22.85, y, p[1], 1.2, DIM)
        else:
            s.text(22.85, y, "USB", 1.0, GRY)
    s.cut(17.15, 13.45, 20.95, 52.59)
    s.cut(1.91, 36.3, 5.71, 42.44)
    s.cut(4.0, 8.45, 12.95, 19.85)
    s.cut(2.71, 1.0, 4.91, 52.4); s.cut(17.95, 1.0, 20.15, 14.4)  # narrow slits: unused pins
    s.pill(6.1, 10.7, 40.64, "PA0*", GRY, 1.25); s.pill(6.1, 10.7, 38.1, "PA1*", GRY, 1.25)
    s.text(8.4, 43.7, "ADC", 1.4, FG, "center")
    s.text(8.75, 6.9, "BOOT", 1.3, DIM); s.text(11.43, 0.6, "USB", 1.6)
    s.text(11.43, 4.5, "300 Bd = Menü", 1.05, DIM, bold=False); s.text(11.43, 2.8, "Ctrl+X = zurück", 1.05, DIM, bold=False)
    s.text(7.9, 48.8, "* max.", 1.3, "#ff8a80"); s.text(7.9, 46.6, "3,3 V", 1.3, "#ff8a80")
    s.text(0.4, 28.2, "UART", 2.2, FG, rot=90); s.text(6.2, 28.2, "I²C · SPI · ADC", 1.5, "#5cc8ff", rot=90)
    s.text(11.43, 54.6, "BusPill", 2.4)
    for x, t in zip((7.62, 10.16, 12.7, 15.24), ("GND", "CLK", "DIO", "3V3")):
        s.text(x, 58.9, t, 1.15, DIM, rot=90)


def sheet(w, h):
    fig = plt.figure(figsize=(w / 25.4, h / 25.4))
    ax = fig.add_axes([0, 0, 1, 1]); ax.axis("off")
    return fig, ax


def outline(ax, stl, height, x0, ytop, ox=0, oy=0):
    import numpy as np
    b = open(stl, "rb").read()
    v = np.frombuffer(b, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), -1, 84)["v"].astype(float)
    for t in v[(v[..., 2].min(1) < height) & (v[..., 2].max(1) > height)]:
        p = [a + (c - a) * (height - a[2]) / (c[2] - a[2]) for a, c in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0]))
             if (a[2] - height) * (c[2] - height) < 0]
        if len(p) == 2:
            ax.plot([q[0] + x0 + ox for q in p], [ytop - q[1] + oy for q in p], color="red", lw=0.7)


if __name__ == "__main__":
    out = sys.argv[1]
    fig, ax = sheet(26.66, 63.14); sticker(ax); ax.set(xlim=(-1.9, 24.76), ylim=(-1.9, 61.24))
    fig.savefig(f"{out}/Aufkleber-BusPill.svg"); plt.close(fig)
    fig, ax = sheet(210, 297)
    for ox in (45, 90, 135):
        for oy in (180, 95):
            sticker(ax, ox, oy)
    ax.plot([55, 155], [60, 60], "k", lw=0.8)
    for x in (55, 155): ax.plot([x, x], [58, 62], "k", lw=0.8)
    ax.text(105, 53, "Kontrollmass: genau 100 mm. In Originalgrösse drucken (100 %, nicht «An Seite anpassen»).\n"
            "Weisse Felder ausschneiden.", ha="center", va="top", fontsize=9)
    ax.set(xlim=(0, 210), ylim=(0, 297)); fig.savefig(f"{out}/Aufkleber-A4.pdf"); plt.close(fig)
    if len(sys.argv) > 2:
        fig, ax = sheet(37, 73); sticker(ax, 5, 5)
        outline(ax, sys.argv[2], 1.0, -2.9, 62.24, 5, 5)
        ax.set(xlim=(0, 37), ylim=(0, 73)); fig.savefig(f"{out}/check.png", dpi=330)
