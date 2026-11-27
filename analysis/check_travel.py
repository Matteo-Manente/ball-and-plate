"""Check the mechanical travel beyond the normal limits, before enabling the unstick mode.

Moves one servo at a time in 20 us steps up to centre +- (limit_us + extra), while the other stays at the
EEPROM centre. At each step it measures the real tilt from the markers. If the tilt stops growing
(push rods at the end of travel, or a collision), it stops and goes back.
Plate WITHOUT the ball, power supply on, someone watching the mechanism.
Usage:  python -B analysis/check_travel.py [extra_us]      (default 80)
"""
import sys
import time
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bp.arduino import Arduino  # noqa: E402
from bp.config import load  # noqa: E402
from bp.vision import CameraSource, Detector  # noqa: E402

extra = float(sys.argv[1]) if len(sys.argv) > 1 else 80.0
cfg = load()
cam = CameraSource(cfg.camera).start()
det = Detector(cfg.geometry, 1.0, 25)
ard = Arduino(cfg.port).open()
c = ard.center


def tilt(us, duration=0.8):
    """Hold the command and return the mean tilt (px) measured from the markers: X from h, Y from w."""
    t0 = time.time(); H, W = [], []
    while time.time() - t0 < duration:
        f = cam.next(1.0)
        if not f:
            continue
        ard.set(*us)
        o = det.process(*f)
        if time.time() - t0 < 0.4 or len(o.markers_seen) != 4:
            continue
        C = o.centers_px
        H.append((C[3][1] - C[0][1]) - (C[2][1] - C[1][1]))
        W.append((C[1][0] - C[0][0]) - (C[2][0] - C[3][0]))
    return (np.mean(H) if H else np.nan), (np.mean(W) if W else np.nan)


try:
    ard.arm_direct()
    for axis, ax in ((0, cfg.x), (1, cfg.y)):
        lim = ax.limit_us + extra
        for direction in (+1, -1):
            prev = None
            ok = True
            for d in np.arange(0, lim + 1, 20):
                us = list(c); us[axis] = int(c[axis] + direction * d)
                h, w = tilt(us)
                value = h if axis == 0 else w
                note = ""
                if prev is not None and d > ax.limit_us - 20:
                    step = abs(value - prev)
                    note = f"  (+{step:.1f} px)"
                    if step < 0.8:          # about 2.5-3 px are expected over 20 us
                        note += "  <-- the tilt is not growing: possible end of travel"
                        ok = False
                print(f"CH{axis} {us[axis]:5d} us (centre {direction * d:+4.0f}): tilt {value:6.1f} px{note}")
                prev = value
                if not ok:
                    break
            reached = int(d)
            for r in range(reached, -1, -20):              # gradual return to the centre
                us = list(c); us[axis] = int(c[axis] + direction * r); ard.set(*us); time.sleep(0.05)
            print(f"CH{axis} direction {'+' if direction > 0 else '-'}: {'travel OK' if ok else 'STOPPED'} up to {direction * reached:+d} us\n")
finally:
    ard.stop(center_first=True, destination=c)
    ard.close()
    cam.close()
