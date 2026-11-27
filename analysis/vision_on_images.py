"""Offline test of the detection on saved images (already rotated). Read only.

Usage:  python -B analysis/vision_on_images.py image1.jpg [image2.jpg ...]
"""
import sys, time
from pathlib import Path
sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
from bp.config import load
from bp.vision import Detector
cfg = load()
for f in sys.argv[1:]:
    img = cv2.imread(f)
    det = Detector(cfg.geometry)
    for k in range(3):   # several passes: the first uses the full search, the next ones the patches
        o = det.process(img, time.perf_counter())
    pos = f"({o.pos_mm[0]:+6.1f}, {o.pos_mm[1]:+6.1f}) mm" if o.pos_mm else "ball not found"
    print(f"{Path(f).name:50s} markers={o.markers_seen} inferred={o.markers_inferred} {pos} source={o.ball_source} {o.processing_ms:.1f} ms")
