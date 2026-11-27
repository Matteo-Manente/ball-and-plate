"""Capture one webcam frame with the detected markers and ball drawn on it (no servo commands).

Usage:  python -B analysis/capture_frame.py [output_folder] [seconds]
Saves <stamp>_raw.jpg (as seen by the camera, rotated) and <stamp>_annotated.jpg.
"""
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bp.config import load  # noqa: E402
from bp.vision import CameraSource, Detector  # noqa: E402

out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("log")
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
cfg = load()
cam = CameraSource(cfg.camera).start()
det = Detector(cfg.geometry, cfg.estimation.marker_filter, cfg.estimation.marker_jump_px)
best, n, n4, nb = None, 0, 0, 0
t0 = time.time()
try:
    while time.time() - t0 < seconds:
        f = cam.next(1.0)
        if f is None:
            continue
        img, t = f
        o = det.process(img, t)
        n += 1
        n4 += len(o.markers_seen) == 4
        nb += o.pos_mm is not None
        if len(o.markers_seen) == 4:
            best = (img.copy(), o)
finally:
    cam.close()
print(f"frames {n}, with 4 markers {n4}, with ball {nb}")
if best is None:
    sys.exit("No frame with all four markers")
img, o = best
stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
out_dir.mkdir(parents=True, exist_ok=True)
cv2.imwrite(str(out_dir / f"{stamp}_raw.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])

ann = img.copy()
green, cyan, white = (80, 200, 60), (255, 220, 40), (245, 245, 245)
C = o.centers_px
pts = np.int32([C[i] for i in range(4)])
cv2.polylines(ann, [pts], True, green, 3, cv2.LINE_AA)
for i in range(4):
    x, y = int(C[i][0]), int(C[i][1])
    cv2.circle(ann, (x, y), 6, green, -1, cv2.LINE_AA)
    label = f"ID {i}"
    (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 1.0, 2)
    dx = -tw - 75 if i in (0, 3) else 75
    cv2.putText(ann, label, (x + dx, y + th // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 6, cv2.LINE_AA)
    cv2.putText(ann, label, (x + dx, y + th // 2), cv2.FONT_HERSHEY_SIMPLEX, 1.0, green, 2, cv2.LINE_AA)
# plate centre (target) from the homography of the marker centres
w, h = cfg.geometry.marker_width_mm / 2, cfg.geometry.marker_height_mm / 2
H = cv2.getPerspectiveTransform(np.float32([[-w, h], [w, h], [w, -h], [-w, -h]]), np.float32(pts))
c = cv2.perspectiveTransform(np.float32([[[0, 0]]]), H)[0, 0]
cv2.drawMarker(ann, (int(c[0]), int(c[1])), white, cv2.MARKER_CROSS, 40, 2, cv2.LINE_AA)
if o.ball_px:
    b = (int(o.ball_px[0]), int(o.ball_px[1]))
    cv2.circle(ann, b, int(o.diameter_px / 2) + 4, cyan, 3, cv2.LINE_AA)
    txt = f"ball ({o.pos_mm[0]:+.1f}, {o.pos_mm[1]:+.1f}) mm"
    org = (b[0] + int(o.diameter_px / 2) + 20, b[1] + 10)
    cv2.putText(ann, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 6, cv2.LINE_AA)
    cv2.putText(ann, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 1.0, cyan, 2, cv2.LINE_AA)
cv2.imwrite(str(out_dir / f"{stamp}_annotated.jpg"), ann, [cv2.IMWRITE_JPEG_QUALITY, 95])
print("saved", out_dir / f"{stamp}_raw.jpg", "and", out_dir / f"{stamp}_annotated.jpg",
      "| ball", o.pos_mm, "| markers", o.markers_seen, "| brightness", round(float(img.mean()), 1))
