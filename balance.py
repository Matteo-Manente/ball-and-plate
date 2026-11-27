"""Ball & Plate — balancing program (vision + control + Arduino in a single process).

PREVIEW (default): webcam and controller running, NO commands to the servos.
    python balance.py
ACTIVE: drives the servos through the BallPlateBalance firmware (ARM DIRECT).
    python balance.py --active
    (up to 60 s; the run ends earlier once the ball has stayed within 3 mm of the centre for 2 s)

Other options:
    --source monitor       read positions from the earlier marker monitor (http://127.0.0.1:8877) instead of the webcam
    --target X Y           point to hold, in mm from the centre (x right, y towards markers 0/1)
    --circle R T           the ball follows a circle of radius R mm, one lap every T seconds
    --wait-radius R        arm at once with the plate level, start when the ball rests at least R mm from the centre
    --on-sight             arm at once with the plate level, start as soon as the ball appears on the plate
    --no-window            no video preview
    --duration T           maximum length of the run in seconds (default 60)
    --until-settled S      the run ends early as soon as the ball has stayed within 3 mm of the target for S s
                           (default 2: on unless --fixed-duration)
    --fixed-duration       always run for the whole --duration (for comparing configurations)
    --record               also save what the vision sees (same view as the window) to log/<run>_vision.mp4
Stop: Q or ESC in the window, or Ctrl+C. On exit the plate returns level and the servos are switched off.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.dont_write_bytecode = True
import cv2
import numpy as np

from bp.config import as_dict, load
from bp.controller import Controller

HERE = Path(__file__).resolve().parent


# --------------------------------------------------------------------------- sources

class WebcamSource:
    def __init__(self, cfg):
        from bp.vision import CameraSource, Detector
        self.cam = CameraSource(cfg.camera).start()
        self.det = Detector(cfg.geometry, cfg.estimation.marker_filter, cfg.estimation.marker_jump_px)
        self.last_img = None

    def next(self):
        r = self.cam.next(timeout=0.5)
        if r is None:
            return None
        img, t = r
        obs = self.det.process(img, t)
        self.last_img = img
        return obs

    def close(self):
        self.cam.close()


class MonitorSource:
    """Reads positions from the marker monitor already running (read only, over HTTP)."""

    def __init__(self, cfg, url="http://127.0.0.1:8877/status"):
        import urllib.request
        from bp.vision import Observation
        self._req = urllib.request
        self._Obs = Observation
        self.url = url
        self.frame = -1
        self.last_img = None
        w, h = cfg.geometry.marker_width_mm / 2, cfg.geometry.marker_height_mm / 2
        self.plane = np.float32([[-w, h], [w, h], [w, -h], [-w, -h]])
        self.off = cfg.geometry.target_offset_mm

    def next(self):
        t0 = time.perf_counter()
        with self._req.urlopen(f"{self.url}?after={self.frame}", timeout=0.5) as r:
            s = json.loads(r.read())
        if s.get("stopped"):
            return None
        self.frame = s.get("frames", -1)
        centers = s.get("tracking_centers_px") or {}
        ball = s.get("ball")
        pos = None
        if ball and len(centers) == 4:
            src = np.float32([centers[str(i)] for i in range(4)])
            H = cv2.getPerspectiveTransform(src, self.plane)
            p = cv2.perspectiveTransform(np.float32([[ball["center_px"]]]), H)[0, 0]
            pos = (float(p[0]) - self.off[0], float(p[1]) - self.off[1])
        t = s.get("received_monotonic") or t0
        return self._Obs(t=t, markers_seen=s.get("ids", []), markers_inferred=s.get("inferred_ids", []),
                         centers_px={int(k): v for k, v in centers.items()} or None,
                         ball_px=tuple(ball["center_px"]) if ball else None,
                         diameter_px=ball["diameter_px"] if ball else None,
                         ball_source=ball.get("source") if ball else None,
                         pos_mm=pos, processing_ms=s.get("pipeline_ms", 0.0))

    def close(self):
        pass


# --------------------------------------------------------------------------- preview

class Preview:
    """OpenCV window in a separate thread, refreshed at ~15 fps, so it does not slow down the control."""

    def __init__(self):
        self.lock = threading.Lock()
        self.data = None
        self.stop_requested = threading.Event()
        self.done = threading.Event()
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def update(self, img, obs, text):
        with self.lock:
            self.data = (img, obs, text)

    def _run(self):
        from bp.vision import draw
        cv2.namedWindow("Ball & Plate", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Ball & Plate", 960, 540)
        while not self.done.is_set():
            with self.lock:
                d, self.data = self.data, None
            if d is not None:
                img, obs, text = d
                vis = draw(img.copy(), obs, text)
                cv2.imshow("Ball & Plate", cv2.resize(vis, (960, 540), interpolation=cv2.INTER_AREA))
            k = cv2.waitKey(60) & 0xFF
            if k in (ord("q"), ord("Q"), 27):
                self.stop_requested.set()
            try:
                if cv2.getWindowProperty("Ball & Plate", cv2.WND_PROP_VISIBLE) < 1:
                    self.stop_requested.set()
            except cv2.error:
                self.stop_requested.set()
        cv2.destroyAllWindows()

    def close(self):
        self.done.set()
        self.t.join(timeout=2)


class Recorder:
    """Saves the annotated camera view to an MP4 file, in a separate thread so it does not slow down the
    control. Frames are dropped (never queued without limit) if encoding falls behind."""

    def __init__(self, path, fps=30, size=(1280, 720)):
        import queue
        self.path, self.size, self.fps = path, size, fps
        self.q = queue.Queue(maxsize=30)
        self.trail = []                  # recent ball positions in pixels
        self.written = self.dropped = 0
        self.t = threading.Thread(target=self._run, daemon=True)
        self.t.start()

    def add(self, img, obs, text):
        try:
            self.q.put_nowait((img, obs, text))
        except Exception:  # noqa: BLE001  (queue full)
            self.dropped += 1

    def _run(self):
        from bp.vision import draw
        out = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*"mp4v"), self.fps, self.size)
        while True:
            item = self.q.get()
            if item is None:
                break
            img, obs, text = item
            vis = draw(img.copy(), obs, text)
            # trail of the last second of ball positions
            self.trail.append(tuple(int(v) for v in obs.ball_px) if obs.ball_px else None)
            self.trail = self.trail[-30:]
            pts = [p for p in self.trail if p is not None]
            for a, b in zip(pts, pts[1:]):
                cv2.line(vis, a, b, (255, 240, 30), 2)
            out.write(cv2.resize(vis, self.size, interpolation=cv2.INTER_AREA))
            self.written += 1
        out.release()

    def close(self):
        self.q.put(None)
        self.t.join(timeout=10)
        print(f"  vision video: {self.path.relative_to(HERE).as_posix()} ({self.written} frames, {self.dropped} dropped)")


# --------------------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--active", action="store_true", help="really drive the servos")
    ap.add_argument("--duration", type=float, default=60.0, help="maximum length of the run (s)")
    ap.add_argument("--config")
    ap.add_argument("--port")
    ap.add_argument("--source", choices=["webcam", "monitor"], default="webcam")
    ap.add_argument("--target", nargs=2, type=float, metavar=("X", "Y"), default=(0.0, 0.0))
    ap.add_argument("--circle", nargs=2, type=float, metavar=("R", "T"))
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--until-settled", type=float, default=2.0, metavar="S",
                    help="end the run early as soon as the ball has stayed within 3 mm of the target for S seconds "
                         "(default 2)")
    ap.add_argument("--fixed-duration", action="store_true",
                    help="do not end early: always run for the whole --duration (for comparing configurations)")
    ap.add_argument("--record", action="store_true",
                    help="save what the vision sees (annotated, as in the window) to log/<run>_vision.mp4")
    ap.add_argument("--wait-radius", type=float, metavar="R",
                    help="arm at once with the plate level and start when the ball rests at least R mm from the centre")
    ap.add_argument("--on-sight", action="store_true",
                    help="arm at once with the plate level and start as soon as the ball appears on the plate, "
                         "even if it is moving (e.g. thrown or rolled in)")
    args = ap.parse_args()
    if args.fixed_duration or args.circle:     # a moving target is followed for the whole duration
        args.until_settled = 0.0

    cfg = load(args.config)
    if args.port:
        cfg.port = args.port
    duration = min(args.duration, cfg.safety.max_duration_s)

    ard = None
    if args.active:
        from bp.arduino import Arduino
        print(f"Connecting to Arduino on {cfg.port}...")
        ard = Arduino(cfg.port).open()
        print(f"  firmware ready, EEPROM centre {ard.center}")
    center = ard.center if ard else (1535, 1205)
    ctl = Controller(cfg, eeprom_center=center)

    print("Starting vision...")
    src = WebcamSource(cfg) if args.source == "webcam" else MonitorSource(cfg)
    window = None if (args.no_window or args.source == "monitor") else Preview()

    log_dir = HERE / "log"
    log_dir.mkdir(exist_ok=True)
    name = datetime.now().strftime("%Y%m%d_%H%M%S") + ("_active" if args.active else "_preview")
    f_log = open(log_dir / f"{name}.jsonl", "w", encoding="utf-8")
    f_log.write(json.dumps({"type": "header", "config": as_dict(cfg), "args": vars(args), "center": center}) + "\n")
    recorder = Recorder(log_dir / f"{name}_vision.mp4", fps=cfg.camera.fps) if args.record else None

    def show(obs, text):
        """Send the latest frame to the preview window and to the video recorder."""
        if src.last_img is None:
            return
        if window:
            window.update(src.last_img, obs, text)
        if recorder:
            recorder.add(src.last_img, obs, text)

    reason = "duration reached"
    stats = dict(frames=0, with_ball=0, commands=0, latencies=[], radii=[])
    try:
        # 1) wait for stable markers and ball before arming
        t_lim = time.perf_counter() + 15
        consecutive = 0
        while consecutive < 10:
            if time.perf_counter() > t_lim:
                raise RuntimeError("Ball or markers not visible: check framing and lighting")
            obs = src.next()
            if obs is None:
                continue
            reference_ok = len(obs.markers_seen) + len(obs.markers_inferred) == 4
            waiting = args.wait_radius or args.on_sight
            ready = reference_ok if waiting else (obs.pos_mm is not None and reference_ok)
            consecutive = consecutive + 1 if ready else 0
            show(obs, "Waiting for the ball...")
            if window and window.stop_requested.is_set():
                raise KeyboardInterrupt
        print((f"Ball seen at ({obs.pos_mm[0]:+.1f}, {obs.pos_mm[1]:+.1f}) mm. " if obs.pos_mm else "Markers seen. ")
              + ("Arming the servos (ARM DIRECT)." if ard else "PREVIEW: no commands to the servos."))
        if ard:
            ard.arm_direct()
        if args.on_sight:
            # Plate level until the ball appears on the plate (3 frames in a row), moving or not.
            print("Plate level: put, roll or throw the ball onto the plate (max 90 s).")
            level = tuple(int(round(u)) for u in ctl.level())
            t_lim = time.perf_counter() + 90
            seen = 0
            while seen < 3:
                if time.perf_counter() > t_lim:
                    raise RuntimeError("timed out waiting for the ball")
                obs = src.next()
                if ard:
                    ard.set(*level)
                if window and window.stop_requested.is_set():
                    raise KeyboardInterrupt
                if obs is None:
                    continue
                show(obs, "Put the ball on the plate")
                inside = obs.pos_mm is not None and max(map(abs, obs.pos_mm)) < cfg.geometry.exit_radius_mm
                seen = seen + 1 if inside else 0
            print(f"Start from ({obs.pos_mm[0]:+.1f}, {obs.pos_mm[1]:+.1f}) mm, r = {math.hypot(*obs.pos_mm):.1f} mm")
        elif args.wait_radius:
            # Plate level until the ball rests far from the centre.
            R = args.wait_radius
            print(f"Plate level: place the ball at least {R:.0f} mm from the centre and let it rest (max 90 s).")
            level = tuple(int(round(u)) for u in ctl.level())
            t_lim = time.perf_counter() + 90
            history = []
            while True:
                if time.perf_counter() > t_lim:
                    raise RuntimeError("timed out waiting for the ball far from the centre")
                obs = src.next()
                if ard:
                    ard.set(*level)
                if window and window.stop_requested.is_set():
                    raise KeyboardInterrupt
                if obs is None:
                    continue
                p = obs.pos_mm
                show(obs, f"Place the ball at >= {R:.0f} mm\n" + (f"r = {math.hypot(*p):5.1f} mm" if p else "ball not seen"))
                if obs.pos_mm is None:
                    history.clear(); continue
                history.append(obs.pos_mm)
                history = history[-15:]   # 0.5 s
                if len(history) == 15:
                    q = np.array(history)
                    still = np.ptp(q, axis=0).max() < 1.5
                    if still and math.hypot(*q.mean(axis=0)) >= R:
                        print(f"Start from ({q[-1,0]:+.1f}, {q[-1,1]:+.1f}) mm, r = {math.hypot(*q[-1]):.1f} mm")
                        break
        t_start = time.perf_counter()
        t_last_ball = t_start
        # Closing phase: once the duration has elapsed, keep balancing (max 5 s) until the ball has rested
        # near the target for 0.3 s. (Run 28: switching the dither off in this phase did not make it stop.)
        t_closing, settled = None, 0
        t_inside = None          # --until-settled: since when the ball has been within 3 mm of the target
        stop_now = False
        while True:
            obs = src.next()
            now = time.perf_counter()
            el = now - t_start
            if el > duration:
                if t_closing is None:
                    t_closing = now
                if settled >= 10 or now - t_closing > 5.0:
                    if settled < 10:
                        reason = "duration reached (ball not at rest in the centre)"
                    break
            if window and window.stop_requested.is_set():
                reason = "stop requested (key)"
                break
            if obs is None:
                if now - t_last_ball > cfg.safety.ball_lost_stop_s:
                    reason = "no frames from the vision"
                    break
                continue
            stats["frames"] += 1
            # target (fixed or circle)
            if args.circle:
                R, T = args.circle
                w = 2 * math.pi / T
                ctl.target = (args.target[0] + R * math.cos(w * el), args.target[1] + R * math.sin(w * el))
            else:
                ctl.target = tuple(args.target)
            if obs.pos_mm is not None:
                stats["with_ball"] += 1
                t_last_ball = now
                r = max(abs(obs.pos_mm[0]), abs(obs.pos_mm[1]))
                if r > cfg.geometry.exit_radius_mm:
                    reason = f"ball off the plate ({obs.pos_mm[0]:+.0f}, {obs.pos_mm[1]:+.0f}) mm"
                    break
                out = ctl.step(obs.t, obs.pos_mm, time.perf_counter())
                pwm = out.pwm
            else:
                lost = now - t_last_ball
                if lost > cfg.safety.ball_lost_stop_s:
                    reason = "ball lost"
                    break
                # no track yet (e.g. first frame after --on-sight misses the ball): hold the plate level
                if lost > cfg.safety.ball_lost_level_s or ctl.kf[0].x is None:
                    pwm, out = tuple(int(round(u)) for u in ctl.level()), None
                    ctl.reset()
                else:
                    out = ctl.step(obs.t, None, time.perf_counter())
                    pwm = out.pwm
            t_cmd = time.perf_counter()
            if ard:
                ard.set(*pwm)
                err = ard.recent_errors(t_cmd - 0.5)
                if err:
                    reason = "firmware error: " + err[-1]
                    break
                if not ard.armed:
                    reason = "firmware disarmed"
                    break
            stats["commands"] += 1
            if out is not None and t_closing is not None:
                e = math.hypot(out.estimate[0] - ctl.target[0], out.estimate[1] - ctl.target[1])
                v = math.hypot(out.estimate[2], out.estimate[3])
                settled = settled + 1 if (e < 3.0 and v < 8.0) else 0
            if args.until_settled and out is not None and t_closing is None:
                e = math.hypot(out.estimate[0] - ctl.target[0], out.estimate[1] - ctl.target[1])
                t_inside = (el if t_inside is None else t_inside) if e < 3.0 else None
                if t_inside is not None and el - t_inside >= args.until_settled:
                    stats["settled_after_s"] = round(t_inside, 1)
                    reason = f"ball settled in the centre (within 3 mm from {t_inside:.1f} s)"
                    stop_now = True      # the record of this frame is still written, then the loop ends
            lat = (t_cmd - obs.t) * 1000
            stats["latencies"].append(lat)
            if obs.pos_mm is not None and el <= duration:     # the closing phase is not in the statistics
                stats["radii"].append((el, math.hypot(obs.pos_mm[0] - ctl.target[0], obs.pos_mm[1] - ctl.target[1])))
            rec = {"t": round(el, 4), "t_frame": obs.t, "pos": obs.pos_mm, "markers": obs.markers_seen,
                   "inferred": obs.markers_inferred, "source": obs.ball_source, "target": ctl.target,
                   "pwm": pwm, "applied": ard.applied if ard else None, "lat_ms": round(lat, 1),
                   "vis_ms": round(obs.processing_ms, 1),
                   "centers_px": {k: [round(v[0], 2), round(v[1], 2)] for k, v in obs.centers_px.items()} if obs.centers_px else None}
            if out is not None:
                rec.update(estimate=[round(v, 3) for v in out.estimate], pred=[round(v, 3) for v in out.predicted],
                           acc=[round(v, 1) for v in out.accel], integ=[round(v, 2) for v in out.integral],
                           rejected=out.measurement_rejected)
            f_log.write(json.dumps(rec) + "\n")
            p = obs.pos_mm
            show(obs, f"{'ACTIVE' if ard else 'PREVIEW'}  t={el:4.1f}s  lat={lat:4.0f}ms\n"
                      + (f"ball ({p[0]:+6.1f},{p[1]:+6.1f}) mm  r={math.hypot(*p):5.1f}" if p else "ball NOT seen")
                      + f"\nPWM {pwm[0]} / {pwm[1]}")
            if stop_now:
                break
    except KeyboardInterrupt:
        reason = "stop requested (Ctrl+C)"
    except Exception as e:  # noqa: BLE001
        reason = f"error: {e}"
        raise
    finally:
        if ard:
            # Gentle return to the learned level position (level + integral). NOT the mean of the recent
            # commands: it also contains the proportional push towards the target (run 24: 20 us on Y with
            # the ball at 1.6 mm), and with the plate still that push makes the ball roll away.
            dest = ctl.level()
            # The webcam keeps recording during the ramp and for 3 s after the servos are switched off,
            # to see whether the plate settles or the ball moves again (records with "phase": "end").
            t_end = time.perf_counter()
            th = threading.Thread(target=ard.stop, kwargs=dict(center_first=True, destination=dest))
            th.start()
            t_off = None
            try:
                while True:
                    if t_off is None and not th.is_alive():
                        t_off = time.perf_counter()
                    if t_off is not None and time.perf_counter() - t_off > 3.0:
                        break
                    if time.perf_counter() - t_end > 10:
                        break
                    o = src.next()
                    if o is None:
                        continue
                    show(o, "Run finished: plate back to level" if t_off is None else "Servos off")
                    f_log.write(json.dumps({
                        "phase": "end", "t_end": round(time.perf_counter() - t_end, 3),
                        "servos_off": t_off is not None, "pos": o.pos_mm, "markers": o.markers_seen,
                        "applied": ard.applied, "destination": [round(d, 1) for d in dest],
                        "centers_px": {k: [round(v[0], 2), round(v[1], 2)] for k, v in o.centers_px.items()}
                        if o.centers_px else None}) + "\n")
            except Exception as e:  # noqa: BLE001
                print("final observation interrupted:", e)
            th.join(timeout=6)
            ard.close()
        src.close()
        if window:
            window.close()
        if recorder:
            recorder.close()
        lat = np.array(stats.pop("latencies") or [0])
        radii = np.array(stats.pop("radii") or [(0, 0)])
        summary = dict(stats, reason=reason,
                       latency_ms_median=round(float(np.median(lat)), 1),
                       latency_ms_p95=round(float(np.percentile(lat, 95)), 1))
        if len(radii) > 1:
            t_fin = radii[-1, 0]
            last = radii[radii[:, 0] > t_fin - 10, 1]
            summary.update(initial_error_mm=round(float(radii[0, 1]), 2), final_error_mm=round(float(radii[-1, 1]), 2),
                           median_error_last10s_mm=round(float(np.median(last)), 2),
                           max_error_last10s_mm=round(float(last.max()), 2),
                           share_within_2mm_last10s=round(float(np.mean(last <= 2.0)), 3))
        f_log.write(json.dumps({"type": "summary", **summary}) + "\n")
        f_log.close()
        print("\n=== End of run:", reason)
        for k, v in summary.items():
            print(f"  {k}: {v}")
        print(f"  log: log/{name}.jsonl")


if __name__ == "__main__":
    main()
