"""Vision: AUKEY PC-LM1E capture, ArUco markers 0-3 and orange ball.

The detection algorithms come from the earlier marker-verification tool of this project,
reorganised into a class, with an added direct conversion to millimetres on the marker plane.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

EXPECTED_IDS = {0, 1, 2, 3}
MARKER_UNIT_RECT = np.float32([[-1, -1], [1, -1], [1, 1], [-1, 1]])
BALL_SEARCH_EXTENT = np.float32([.93, 1.11])
BALL_MASK_KERNEL = np.ones((5, 5), np.uint8)


# --------------------------------------------------------------------------- capture

class CameraSource:
    """Frames from the webcam. Uses FFmpeg (MJPEG, no buffering) if available, otherwise DirectShow.

    Always returns the newest available frame (older ones are dropped)."""

    def __init__(self, cam_cfg):
        self.cfg = cam_cfg
        self.stop = threading.Event()
        self._cond = threading.Condition()
        self._latest = None          # (jpeg bytes | frame, t_received)
        self._seq = 0
        self._finished = False
        self._proc = None
        self._cap = None
        self.format = None
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _find_camera(self):
        from cv2_enumerate_cameras import enumerate_cameras
        cams = [c for c in enumerate_cameras(cv2.CAP_DSHOW) if self.cfg.vid_pid in c.path.lower()]
        if self.cfg.index >= 0:
            return next((c for c in enumerate_cameras(cv2.CAP_DSHOW) if c.index == self.cfg.index), None)
        if len(cams) != 1:
            raise RuntimeError(f"Webcam {self.cfg.vid_pid} not found uniquely ({len(cams)} found)")
        return cams[0]

    def start(self):
        self.camera = self._find_camera()
        self._thread.start()
        return self

    def _ffmpeg(self):
        exe = os.environ.get("BALL_PLATE_FFMPEG") or shutil.which("ffmpeg")
        if not exe and Path(self.cfg.ffmpeg).is_file():
            exe = self.cfg.ffmpeg
        return exe

    def _run(self):
        try:
            exe = self._ffmpeg()
            if exe:
                ctl = cv2.VideoCapture(self.camera.index, cv2.CAP_DSHOW)
                try:
                    ctl.set(cv2.CAP_PROP_EXPOSURE, self.cfg.exposure)
                finally:
                    ctl.release()
                self._run_ffmpeg(exe)
            else:
                self._run_dshow()
        finally:
            with self._cond:
                self._finished = True
                self._cond.notify_all()

    def _run_ffmpeg(self, exe):
        self.format = "MJPEG"
        args = [exe, "-hide_banner", "-loglevel", "error", "-nostdin",
                "-fflags", "nobuffer", "-probesize", "32768", "-fpsprobesize", "1",
                "-f", "dshow", "-video_size", f"{self.cfg.width}x{self.cfg.height}",
                "-framerate", str(self.cfg.fps), "-vcodec", "mjpeg",
                "-i", "video=@device_pnp_" + self.camera.path, "-map", "0:v:0",
                "-c:v", "copy", "-flush_packets", "1", "-f", "mpjpeg", "pipe:1"]
        self._proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                      creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        stream = self._proc.stdout
        while not self.stop.is_set():
            packet = _read_mjpeg(stream)
            if packet is None:
                break
            with self._cond:
                self._latest = (packet, time.perf_counter())
                self._seq += 1
                self._cond.notify_all()
        if self._proc.poll() is None:
            self._proc.terminate()

    def _run_dshow(self):
        self.format = "DirectShow"
        cap = cv2.VideoCapture(self.camera.index, cv2.CAP_DSHOW)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg.height)
        cap.set(cv2.CAP_PROP_FPS, self.cfg.fps)
        cap.set(cv2.CAP_PROP_EXPOSURE, self.cfg.exposure)
        try:
            while not self.stop.is_set():
                ok, frame = cap.read()
                if not ok:
                    break
                with self._cond:
                    self._latest = (frame, time.perf_counter())
                    self._seq += 1
                    self._cond.notify_all()
        finally:
            cap.release()

    def next(self, timeout=0.5):
        """Wait for a new frame. Returns (BGR image, t_received) or None."""
        with self._cond:
            self._cond.wait_for(lambda: self._latest is not None or self._finished, timeout=timeout)
            if self._latest is None:
                return None
            data, t = self._latest
            self._latest = None
        if isinstance(data, (bytes, bytearray)):
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        else:
            img = data
        if img is None:
            return None
        if self.cfg.rotate_180:
            img = cv2.rotate(img, cv2.ROTATE_180)
        return img, t

    def close(self):
        self.stop.set()
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
        self._thread.join(timeout=3)


def _read_mjpeg(stream):
    for line in iter(stream.readline, b""):
        if line.lower().startswith(b"content-length:"):
            length = int(line.split(b":", 1)[1])
            for header in iter(stream.readline, b""):
                if not header.strip():
                    data = stream.read(length)
                    return data if len(data) == length else None
    return None


# --------------------------------------------------------------------------- detection

@dataclass
class Observation:
    t: float                      # time the frame was received (perf_counter)
    markers_seen: list
    markers_inferred: list
    centers_px: dict | None       # centres of the 4 markers used as reference
    ball_px: tuple | None
    diameter_px: float | None
    ball_source: str | None
    pos_mm: tuple | None          # ball position on the plate (x right, y up), mm
    processing_ms: float


class Detector:
    def __init__(self, geom, marker_filter=1.0, marker_jump_px=25.0):
        self.geom = geom
        self.marker_filter = marker_filter
        self.marker_jump_px = marker_jump_px
        self._filtered_centers = None
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
        self.contrast = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(4, 4))
        self.last_corners = {}
        self.reference = {}
        self.prev_ball = None
        self.prev_ball_t = 0.0
        w, h = geom.marker_width_mm / 2, geom.marker_height_mm / 2
        # order of IDs 0,1,2,3 = top-left, top-right, bottom-right, bottom-left; y upwards
        self.plane_mm = np.float32([[-w, h], [w, h], [w, -h], [-w, -h]])
        # Reference of the 4 markers saved between runs: it is used to rebuild a marker covered by the
        # ball even if all four were never visible at start-up.
        self.reference_file = Path(__file__).resolve().parents[1] / "log" / "marker_reference.json"
        self._reference_saved_t = 0.0
        try:
            data = json.loads(self.reference_file.read_text(encoding="utf-8"))
            self.reference = {int(k): np.float32(v).reshape(1, 4, 2) for k, v in data.items()}
            self.last_corners = dict(self.reference)
        except (OSError, ValueError):
            pass

    def _save_reference(self):
        if time.perf_counter() - self._reference_saved_t < 5:
            return
        self._reference_saved_t = time.perf_counter()
        try:
            self.reference_file.parent.mkdir(exist_ok=True)
            self.reference_file.write_text(json.dumps(
                {str(k): v.reshape(4, 2).tolist() for k, v in self.reference.items()}), encoding="utf-8")
        except OSError:
            pass

    def process(self, img, t) -> Observation:
        t0 = time.perf_counter()
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        found = _detect_marker_tiles(gray, self.detector, self.last_corners)
        if found.keys() != EXPECTED_IDS:
            corners, ids, _ = self.detector.detectMarkers(gray)
            found = dict(zip(ids.flatten().tolist(), corners)) if ids is not None else {}
            for mid in EXPECTED_IDS - found.keys():
                prev = self.last_corners.get(mid)
                if prev is not None:
                    pts = _detect_local_marker(gray, self.detector, mid, prev, self.contrast)
                    if pts is not None:
                        found[mid] = pts
        observed = {i: p for i, p in found.items() if i in EXPECTED_IDS}
        self.last_corners.update(observed)
        if observed.keys() == EXPECTED_IDS:
            self.reference = observed
            self._save_reference()
        corners = _tracking_corners(observed, self.reference)
        inferred = sorted(corners.keys() - observed.keys())
        centers = {i: p.reshape(4, 2).mean(axis=0) for i, p in corners.items()}
        if not centers and len(observed) == 3:
            # No reference available: missing centre from the parallelogram (0-1-2-3 in a loop).
            c = {i: p.reshape(4, 2).mean(axis=0) for i, p in observed.items()}
            m = next(iter(EXPECTED_IDS - c.keys()))
            c[m] = c[(m + 1) % 4] + c[(m + 3) % 4] - c[(m + 2) % 4]
            centers = c
            inferred = [m]
        ball = None
        if centers.keys() == EXPECTED_IDS:
            ball = _detect_ball(img, centers, self.prev_ball, t - self.prev_ball_t)
            if ball and not ball.get("local_recovery"):
                self.prev_ball, self.prev_ball_t = ball, t
        pos = None
        if centers.keys() == EXPECTED_IDS:
            # Exponential average of the marker centres (the plate tilts slowly, noise does not).
            raw = np.float32([centers[i] for i in range(4)])
            f = self._filtered_centers
            if f is None or np.abs(raw - f).max() > self.marker_jump_px:
                self._filtered_centers = raw
            else:
                self._filtered_centers = f + self.marker_filter * (raw - f)
        if ball is not None:
            src = self._filtered_centers
            H = cv2.getPerspectiveTransform(src, self.plane_mm)
            p = cv2.perspectiveTransform(np.float32([[ball["center_px"]]]), H)[0, 0]
            pos = (float(p[0]) - self.geom.target_offset_mm[0], float(p[1]) - self.geom.target_offset_mm[1])
        return Observation(
            t=t, markers_seen=sorted(observed), markers_inferred=inferred,
            centers_px={i: c.tolist() for i, c in centers.items()} if centers else None,
            ball_px=tuple(ball["center_px"]) if ball else None,
            diameter_px=ball["diameter_px"] if ball else None,
            ball_source=ball.get("source") if ball else None,
            pos_mm=pos, processing_ms=(time.perf_counter() - t0) * 1000)


def draw(img, obs: Observation, text=""):
    """Preview: markers, plate centre, ball, status text."""
    if obs.centers_px and len(obs.centers_px) == 4:
        pts = np.int32([obs.centers_px[i] for i in range(4)])
        cv2.polylines(img, [pts], True, (0, 200, 0), 2)
        shape = np.float32([obs.centers_px[i] for i in range(4)])
        P = cv2.getPerspectiveTransform(MARKER_UNIT_RECT, shape)
        c = cv2.perspectiveTransform(np.zeros((1, 1, 2), np.float32), P)[0, 0]
        cv2.drawMarker(img, (int(c[0]), int(c[1])), (235, 235, 235), cv2.MARKER_CROSS, 30, 2)
    if obs.ball_px:
        c = (int(obs.ball_px[0]), int(obs.ball_px[1]))
        cv2.circle(img, c, int(obs.diameter_px / 2), (255, 240, 30), 3)
    for i, line in enumerate(text.split("\n")):
        cv2.putText(img, line, (25, 55 + 45 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 0), 6)
        cv2.putText(img, line, (25, 55 + 45 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 2)
    return img


# ---- detection helpers (from the earlier marker-verification tool, logic unchanged) --------------

def _detect_local_marker(gray, detector, marker_id, previous, contrast=None):
    x, y, w, h = cv2.boundingRect(previous.reshape(-1, 2))
    margin = max(w, h)
    left, top = max(0, x - margin), max(0, y - margin)
    crop = gray[top:y + h + margin, left:x + w + margin]
    result, ids, _ = detector.detectMarkers(crop)
    if contrast is not None and (ids is None or marker_id not in ids):
        result, ids, _ = detector.detectMarkers(contrast.apply(crop))
    if ids is not None:
        match = np.flatnonzero(ids.flatten() == marker_id)
        if match.size:
            return result[match[0]] + np.float32([left, top])
    return None


def _detect_marker_tiles(gray, detector, previous):
    patch_size, cell_size = 144, 160
    height, width = gray.shape
    if min(height, width) < patch_size or previous.keys() != EXPECTED_IDS:
        return {}
    mosaic = np.full((2 * cell_size, 2 * cell_size), 127, np.uint8)
    padding = (cell_size - patch_size) // 2
    origins = {}
    for marker_id in range(4):
        px, py = np.rint(previous[marker_id].reshape(4, 2).mean(axis=0)).astype(int)
        left = max(0, min(width - patch_size, px - patch_size // 2))
        top = max(0, min(height - patch_size, py - patch_size // 2))
        paste_x = cell_size * (marker_id % 2) + padding
        paste_y = cell_size * (marker_id // 2) + padding
        origins[marker_id] = (left, top, paste_x, paste_y)
        mosaic[paste_y:paste_y + patch_size, paste_x:paste_x + patch_size] = gray[top:top + patch_size, left:left + patch_size]
    points, ids, _ = detector.detectMarkers(mosaic)
    if ids is None:
        return {}
    found = {}
    for marker_id, quad in zip(ids.flatten().tolist(), points):
        if marker_id not in origins:
            continue
        left, top, paste_x, paste_y = origins[marker_id]
        local = quad.reshape(4, 2) - np.float32([paste_x, paste_y])
        if np.any(local < 3) or np.any(local >= patch_size - 3):
            continue
        absolute = local + np.float32([left, top])
        if np.max(np.linalg.norm(absolute - previous[marker_id].reshape(4, 2), axis=1)) <= 24:
            found[marker_id] = absolute.reshape(1, 4, 2)
    return found


def _tracking_corners(observed, reference):
    if observed.keys() == EXPECTED_IDS:
        return observed
    if len(observed) != 3 or reference.keys() != EXPECTED_IDS:
        return {}
    ids = sorted(observed)
    previous = np.vstack([reference[i].reshape(4, 2) for i in ids])
    current = np.vstack([observed[i].reshape(4, 2) for i in ids])
    transform, inliers = cv2.findHomography(previous, current, cv2.RANSAC, 3.0)
    if transform is None or inliers is None or np.any(inliers.reshape(3, 4).sum(axis=1) < 3):
        return {}
    missing = next(iter(EXPECTED_IDS - observed.keys()))
    estimated = cv2.perspectiveTransform(reference[missing].reshape(1, 4, 2), transform)
    quad = estimated.reshape(4, 2)
    if not np.isfinite(quad).all() or not cv2.isContourConvex(quad):
        return {}
    visible_area = np.median([cv2.contourArea(p.reshape(4, 2)) for p in observed.values()])
    if not .5 * visible_area <= cv2.contourArea(quad) <= 2 * visible_area:
        return {}
    return {**observed, missing: estimated}


def _contour_centers(mask, interior, x, y, diameter_min, diameter_max, use_hull=False):
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, BALL_MASK_KERNEL)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    matches = []
    for contour in contours:
        outline = cv2.convexHull(contour) if use_hull else contour
        (_, _), (width, height), _ = cv2.minAreaRect(outline)
        diameter = (width + height) / 2
        if not diameter_min <= diameter <= diameter_max or min(width, height) < .75 * max(width, height):
            continue
        area = cv2.contourArea(outline)
        perimeter = cv2.arcLength(outline, True)
        min_roundness = .88 if use_hull else .72
        if 4 * np.pi * area < min_roundness * perimeter ** 2:
            continue
        if use_hull and cv2.contourArea(contour) < .85 * area:
            continue
        moments = cv2.moments(outline)
        center = (x + moments['m10'] / area, y + moments['m01'] / area)
        if cv2.pointPolygonTest(interior, center, False) >= 0:
            matches.append((center, diameter))
    return matches


def _ball_position(match):
    center, diameter = match
    return {'center_px': [round(v, 2) for v in center], 'diameter_px': round(diameter, 2)}


def _ball_neighborhood(image, prior, age, x=0, y=0):
    if prior is None or not 0 < age <= .16:
        return None
    px, py = prior['center_px']
    diameter = prior['diameter_px']
    travel = 10 + 800 * age
    extent = int(np.ceil(.63 * diameter + travel + 3))
    left, top = max(0, round(px) - x - extent), max(0, round(py) - y - extent)
    right = min(image.shape[1], round(px) - x + extent)
    bottom = min(image.shape[0], round(py) - y + extent)
    if right <= left or bottom <= top:
        return None
    return image[top:bottom, left:right], x + left, y + top, travel


def _near_ball_from_mask(mask, interior, x, y, prior, travel, diameter_min, diameter_max):
    px, py = prior['center_px']
    diameter = prior['diameter_px']
    matches = _contour_centers(mask, interior, x, y, max(diameter_min, .80 * diameter),
                               min(diameter_max, 1.22 * diameter), use_hull=True)
    nearby = [m for m in matches if (m[0][0] - px) ** 2 + (m[0][1] - py) ** 2 <= travel ** 2]
    if len(nearby) == 1:
        return _ball_position(nearby[0])
    return None


def _consistent_orange_ball(hsv, interior, x, y, prior, travel, diameter_min, diameter_max):
    candidates = []
    for lower in ((2, 48, 73), (0, 34, 68)):
        mask = cv2.inRange(hsv, lower, (26, 255, 255))
        if prior is not None:
            match = _near_ball_from_mask(mask, interior, x, y, prior, travel, diameter_min, diameter_max)
        else:
            cs = _contour_centers(mask, interior, x, y, diameter_min, diameter_max, use_hull=True)
            match = _ball_position(cs[0]) if len(cs) == 1 else None
        if match is None:
            return None
        candidates.append(match)
    first, second = candidates
    cd = sum((a - b) ** 2 for a, b in zip(first['center_px'], second['center_px']))
    dd = abs(first['diameter_px'] - second['diameter_px'])
    if cd <= 2.0 ** 2 and dd <= .05 * first['diameter_px']:
        return {**first, 'source': 'orange-consistent'}
    return None


def _detect_ball(image, centers, prior=None, age=0.0):
    plate = np.float32([centers[i] for i in range(4)])
    if not cv2.isContourConvex(plate):
        return None
    transform = cv2.getPerspectiveTransform(MARKER_UNIT_RECT, plate)
    interior = cv2.perspectiveTransform((MARKER_UNIT_RECT * BALL_SEARCH_EXTENT)[None], transform)[0]
    marker_span = min(np.linalg.norm(plate - np.roll(plate, -1, axis=0), axis=1))
    diameter_min, diameter_max = .11 * marker_span, .28 * marker_span
    local = _ball_neighborhood(image, prior, age)
    if local is not None:
        region, left, top, travel = local
        hsv = cv2.cvtColor(region, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (3, 65, 80), (22, 255, 255))
        result = _near_ball_from_mask(mask, interior, left, top, prior, travel, diameter_min, diameter_max)
        if result is not None:
            return {**result, 'source': 'orange-local'}
        result = _consistent_orange_ball(hsv, interior, left, top, prior, travel, diameter_min, diameter_max)
        if result is not None:
            return result
    pad = int(np.ceil(diameter_max / 2)) + 4
    left, top, width, height = cv2.boundingRect(interior)
    x, y = max(left - pad, 0), max(top - pad, 0)
    right, bottom = min(left + width + pad, image.shape[1]), min(top + height + pad, image.shape[0])
    if right <= x or bottom <= y:
        return None
    crop = image[y:bottom, x:right]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    orange_mask = cv2.inRange(hsv, (3, 65, 80), (22, 255, 255))
    orange = _contour_centers(orange_mask, interior, x, y, diameter_min, diameter_max, use_hull=True)
    if len(orange) == 1:
        return {**_ball_position(orange[0]), 'source': 'orange'}
    if local is None:
        result = _consistent_orange_ball(hsv, interior, x, y, None, 0, diameter_min, diameter_max)
        if result is not None:
            return result
    local = _ball_neighborhood(hsv, prior, age, x, y)
    if local is not None:
        region, left, top, travel = local
        mask = cv2.inRange(region, (0, 32, 68), (30, 255, 255))
        recovered = _near_ball_from_mask(mask, interior, left, top, prior, travel, diameter_min, diameter_max)
        if recovered is not None:
            return {**recovered, 'local_recovery': True, 'source': 'orange-recovery'}
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    bright = _contour_centers(cv2.inRange(gray, 170, 255), interior, x, y, diameter_min, diameter_max)
    if len(bright) == 1:
        return {**_ball_position(bright[0]), 'source': 'bright'}
    return None
