"""Make the printable A4 sheet with the four ArUco markers (docs/aruco_markers_16mm.pdf).

Usage:  python analysis/make_marker_sheet.py [output.pdf]
Markers: OpenCV DICT_4X4_50, IDs 0-3, black square 16 mm, 3 mm white margin (22 mm cut-out).
"""
import sys

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

OUT = sys.argv[1] if len(sys.argv) > 1 else "docs/aruco_markers_16mm.pdf"
W, H = 210.0, 297.0                      # A4 in mm
SIDE, CUT = 16.0, 22.0                   # black square and cut-out (mm)
DARK, GREY = "#1b2733", "#5a6672"

fig = plt.figure(figsize=(W / 25.4, H / 25.4))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W); ax.set_ylim(0, H); ax.set_aspect("equal"); ax.axis("off")


def text(x, y, s, size=9, weight="normal", color=DARK, **kw):
    ax.text(x, y, s, fontsize=size, fontweight=weight, color=color, family="DejaVu Sans", va="baseline", **kw)


text(20, 270, "BALL & PLATE", 10, "bold")
text(20, 257, "Markers for the plate", 20, "bold")
text(20, 246, "Print on A4 at 100 % (no scaling) on matte white paper. Check the scale bar at the bottom.", 9)
text(20, 240, "Black square 16 mm, cut-out 22 mm with a 3 mm white margin on each side.", 9)

aruco = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
labels = {0: "ID 0  /  TOP LEFT", 1: "ID 1  /  TOP RIGHT", 3: "ID 3  /  BOTTOM LEFT", 2: "ID 2  /  BOTTOM RIGHT"}
centres = {0: (55, 205), 1: (155, 205), 3: (55, 160), 2: (155, 160)}
for mid, (cx, cy) in centres.items():
    img = cv2.aruco.generateImageMarker(aruco, mid, 6 * 20)
    ax.imshow(img, cmap="gray", vmin=0, vmax=255, interpolation="nearest",
              extent=(cx - SIDE / 2, cx + SIDE / 2, cy - SIDE / 2, cy + SIDE / 2), zorder=2)
    text(cx - CUT / 2 - 3, cy + CUT / 2 + 4, labels[mid], 8.5, "bold")
    # crop marks at the corners of the 22 mm cut-out
    h = CUT / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = cx + sx * h, cy + sy * h
            ax.plot([x, x + sx * 3], [y, y], color="k", lw=0.4)
            ax.plot([x, x], [y, y + sy * 3], color="k", lw=0.4)
ax.set_xlim(0, W); ax.set_ylim(0, H)

text(20, 120, "Position seen by the camera", 13, "bold")
text(20, 113, "Top view, with the Arduino at the bottom", 8.5, color=GREY)
ax.add_patch(Rectangle((32, 45), 55, 55, fill=True, fc="#eef2f6", ec=GREY, lw=0.8))
for mid, (x, y) in {0: (26, 94), 1: (87, 94), 3: (26, 45), 2: (87, 45)}.items():
    ax.add_patch(Rectangle((x, y), 6, 6, fc="white", ec=GREY, lw=0.8))
    text(x + 3, y + 1.8, str(mid), 7, "bold", ha="center")
text(59.5, 37, "Arduino", 8.5, "bold", color=GREY, ha="center")
steps = ["Cut along the marks, keeping the white margin.",
         "Rest the tab on the top edge of the holder.",
         "Push the stop against both sides of the corner.",
         "Use holder A for IDs 1 and 3, B for IDs 0 and 2.",
         "Check all four markers in the live view.",
         "Glue only after a dry fit, without tape on top",
         "(clear tape reflects the light)."]
for i, s in enumerate(steps):
    text(100, 96 - 7 * i, s, 8.5)

ax.plot([20, 70], [22, 22], color="k", lw=0.6)
ax.plot([20, 20], [20.5, 23.5], color="k", lw=0.6); ax.plot([70, 70], [20.5, 23.5], color="k", lw=0.6)
text(75, 21, "This line must measure 50 mm.", 8.5)
text(20, 10, "OpenCV ArUco DICT_4X4_50  /  IDs 0-3", 7.5, color=GREY)

fig.savefig(OUT)
print("saved", OUT)
