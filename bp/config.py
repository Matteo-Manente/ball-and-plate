"""System parameters. Defaults are defined here; config.json can override any of them."""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field, fields, is_dataclass
from pathlib import Path


@dataclass
class Geometry:
    # Distance between the centres of the ArUco markers (mm): ID0 top-left, ID1 top-right,
    # ID2 bottom-right, ID3 bottom-left.
    marker_width_mm: float = 234.0
    marker_height_mm: float = 186.0
    # Half side of the square beyond which the ball is considered off the plate (mm from the centre).
    # The plate has 200 x 200 mm of usable surface; because of parallax a ball in a corner appears at
    # about (+-92, +-93).
    exit_radius_mm: float = 110.0
    # Target shift (mm) to compensate a constant offset of the vision, if any.
    target_offset_mm: tuple = (0.0, 0.0)


@dataclass
class Axis:
    # Ball acceleration per microsecond of servo pulse (mm/s^2 per us), signed, in plate coordinates
    # (x to the right, y towards the top of the image = side of markers 0/1).
    gain: float = -2.3
    # Pulse width at which the plate is level "for the ball" (initial guess; the integral corrects it).
    pwm_level: float = 1540.0
    # Maximum excursion allowed to the controller around the EEPROM centre (us).
    limit_us: float = 100.0
    # Absolute maximum excursion, unstick mode included (mechanical travel checked with
    # analysis/check_travel.py).
    limit_max_us: float = 150.0


@dataclass
class Control:
    # Total delay between a command and the observed acceleration (s), used by the predictor.
    actuation_delay_s: float = 0.075
    # PID on the desired acceleration: a = -kp*e - kd*v - ki*int(e)
    kp: float = 9.0       # 1/s^2
    kd: float = 5.0       # 1/s
    ki: float = 3.0       # 1/s^3
    integral_zone_mm: float = 40.0
    integral_max_mm_s2: float = 60.0    # maximum contribution of the integral (mm/s^2)
    # The integrals grow only while the total (Kalman) ball speed is below this (mm/s), so a throw or a
    # large transient does not wind them up. 0 = off.
    integral_max_speed_mm_s: float = 0.0
    accel_max_mm_s2: float = 260.0      # saturation of the requested acceleration
    # Dead band: below this error (mm) the integral does not grow
    deadband_mm: float = 1.0
    # Optional vibration to overcome static friction (amplitude in us, 0 = off)
    dither_us: float = 0.0
    dither_hz: float = 0.0              # 0 = sign alternates every frame (15 Hz at 30 fps)
    # Maximum command change per frame (us), so the push rods are not jerked
    max_step_us: float = 60.0
    # Friction compensation (dead zone of the surface): when the ball is almost still away from the
    # target, this acceleration towards the target is added at once instead of waiting for the
    # integral to build up. 0 = off.
    friction_comp_mm_s2: float = 0.0
    friction_still_speed_mm_s: float = 5.0  # above this speed the compensation fades out
    friction_ramp_mm: float = 2.0           # beyond the dead band it grows from 0 to the maximum over these mm
    # Unstick: if the ball is still far from the target (e.g. stuck near the edge), the command may go
    # beyond limit_us by up to unstick_extra_us, added gradually; as soon as the ball moves, the normal
    # limits apply again. 0 = off. limit_us + unstick_extra_us must stay within the firmware limit
    # (DIRECT_LIMIT) and the verified mechanical travel.
    unstick_extra_us: float = 0.0
    unstick_ramp_us_s: float = 150.0        # rate at which the extra tilt grows
    unstick_distance_mm: float = 30.0       # only if the ball is farther than this from the target
    unstick_speed_mm_s: float = 10.0        # "still" = (Kalman) speed below this threshold
    # Maximum excursion accepted by the firmware in ARM DIRECT (DIRECT_LIMIT): beyond it SET is rejected.
    firmware_limit_us: float = 150.0


@dataclass
class Estimation:
    measurement_noise_mm: float = 0.25
    process_noise_mm_s2: float = 400.0
    outlier_threshold_mm: float = 12.0  # innovation beyond which a measurement is rejected
    model_trust: float = 0.8            # how much of the commanded acceleration to use in the prediction (0-1)
    # Filter (exponential average) on the marker centres used for the homography: in poor light a
    # noisy marker makes the whole ball position shake. 1 = no filter.
    marker_filter: float = 0.2
    marker_jump_px: float = 25.0        # beyond this jump the filter restarts (plate or camera moved)


@dataclass
class Safety:
    max_duration_s: float = 120.0
    ball_lost_level_s: float = 0.30     # after this time without the ball: plate level
    ball_lost_stop_s: float = 2.0       # after this time: end of the run


@dataclass
class Camera:
    index: int = -1                      # -1: look for the AUKEY PC-LM1E by VID/PID
    vid_pid: str = "vid_0c45&pid_636d"
    width: int = 1920
    height: int = 1080
    fps: int = 30
    exposure: int = -6
    rotate_180: bool = True
    ffmpeg: str = r"C:\Program Files\ANSYS Inc\ANSYS Student\v252\tp\ffmpeg\7.1.0\winx64\ffmpeg.exe"


@dataclass
class Config:
    port: str = "COM4"
    geometry: Geometry = field(default_factory=Geometry)
    x: Axis = field(default_factory=lambda: Axis(gain=-2.3, pwm_level=1540.0, limit_us=100.0))
    y: Axis = field(default_factory=lambda: Axis(gain=-1.1, pwm_level=1215.0, limit_us=120.0))
    control: Control = field(default_factory=Control)
    estimation: Estimation = field(default_factory=Estimation)
    safety: Safety = field(default_factory=Safety)
    camera: Camera = field(default_factory=Camera)


def _apply(obj, values: dict):
    for f in fields(obj):
        if f.name not in values:
            continue
        v = values[f.name]
        cur = getattr(obj, f.name)
        if is_dataclass(cur) and isinstance(v, dict):
            _apply(cur, v)
        elif isinstance(cur, tuple):
            setattr(obj, f.name, tuple(v))
        else:
            setattr(obj, f.name, type(cur)(v) if cur is not None else v)


def load(path: str | Path | None = None) -> Config:
    cfg = Config()
    if path is None:
        path = Path(__file__).resolve().parents[1] / "config.json"
    path = Path(path)
    if path.exists():
        _apply(cfg, json.loads(path.read_text(encoding="utf-8-sig")))
    return cfg


def as_dict(cfg: Config) -> dict:
    return asdict(cfg)
