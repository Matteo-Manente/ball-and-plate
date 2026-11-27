# Ball & Plate — vision-based balancing of a ball on a tilting plate

A two-axis balancing machine. A webcam tracks an orange ping-pong ball on a plate that two hobby servos
can tilt. Software running on a PC estimates the ball's position and velocity and moves the servos to bring the ball to the
centre of the plate and hold it there.

The project covers the whole chain: mechanical design and 3D printing, electronics, Arduino firmware,
computer vision, state estimation, system identification and feedback control.

<p align="center">
  <img src="docs/images/render_overview.png" width="48%" alt="CAD render of the machine">
  <img src="docs/images/camera_frame.jpg" width="48%" alt="Camera view with the four ArUco markers and the detected ball">
</p>

<!-- Video: add the link here when it is online, e.g. [▶ Watch the video (1 min)](https://youtu.be/...) -->

## Result

The ball is released 134 mm from the centre. It reaches the centre in about 2 s and is then held there:

<p align="center"><img src="docs/images/run30_response.png" width="80%" alt="Ball position, error and servo commands during a run"></p>

| Run 30 (best run, black cardboard surface) | |
|---|---|
| Time to reach the centre from 134 mm | ≈ 2 s |
| Median distance from target, last 10 s | **1.3 mm** |
| Maximum distance from target, last 10 s | 3.0 mm |
| Frames within 2 mm, last 10 s | 79 % |
| Delay from camera frame to servo command (median) | 11 ms |

Over repeated runs the median error varies between about 1.3 and 5 mm. The remaining limit is the
plate surface rather than the controller: a cardboard sheet glued on the plate is slightly wavy and has
small grooves at the tape joints, where the ball can stick.
The raw data of this run is in [`data/`](data/). The figure is produced by
[`analysis/plot_readme.py`](analysis/plot_readme.py).

## How it works

```mermaid
flowchart LR
    A[Webcam<br>1080p, 30 fps] --> B[Vision<br>ArUco markers + orange ball]
    B -->|ball position in mm| C[Kalman filter<br>position and velocity]
    C --> D[Smith predictor<br>compensates 0.1 s delay]
    D --> E[PID in acceleration<br>+ friction compensation]
    E -->|servo pulse widths| F[Arduino UNO<br>PCA9685]
    F --> G[2 × MG996R servos<br>tilt the plate]
    G -.->|the ball rolls| A
```

### Mechanics
- 210 × 210 mm plate (200 × 200 mm usable) on a **3D-printed two-axis gimbal (universal joint)**.
- Two MG996R servos, each with a lever and a push rod acting on the plate 75 mm from the gimbal axis.
- The camera sits on a portal above the plate. Four ArUco markers on printed side holders mark the plate.
- Designed in SolidWorks over many revisions (v01 → v023).

<p align="center">
  <img src="docs/images/render_gimbal.png" width="32%" alt="Exploded view of the 3D-printed gimbal">
  <img src="docs/images/render_actuation.png" width="32%" alt="Actuation: servo, lever and push rod">
  <img src="docs/images/render_exploded.png" width="32%" alt="Exploded view of the whole machine">
</p>

### Vision ([`bp/vision.py`](bp/vision.py))
- **Acquisition:** MJPEG frames are read through FFmpeg with no buffering, and only the newest frame
  is kept. For control, a fresh frame matters more than a high frame rate.
- **Plate reference:** four ArUco markers (DICT_4X4_50, 16 mm) at the corners of a 234 × 186 mm
  rectangle.
  - **Fast tracking:** they are searched in small patches around their previous positions,
    combined into one mosaic image.
  - **Covered marker:** if the ball covers one marker, it is rebuilt from the other three with a
    homography.
- **Ball:** a colour threshold in HSV space, then contour checks on size (relative to the marker spacing)
  and roundness. The search starts near the last known position and widens only if needed. The
  centre is computed with sub-pixel accuracy from image moments.
- **Pixels → millimetres:** a perspective transform (homography) from the four marker centres maps the
  ball onto the plate's own coordinate frame. Because the markers move with the plate, this also
  corrects for the plate's tilt and for a camera that is not perfectly overhead.

### Model and control ([`bp/controller.py`](bp/controller.py))
- **System identification:** from logged runs, each axis follows
  `p̈ = G · (u(t − τ) − u_eq)`, with G ≈ −2.05 and −1.75 mm/s² per µs of servo pulse and a total
  delay τ ≈ 0.1 s ([`analysis/`](analysis/)).
- **Kalman filter (per axis):** smooths the measured position, estimates the velocity and rejects
  outliers.
- **Smith predictor:** predicts where the ball will be when the new command actually takes effect,
  using the commands already sent.
- **PID in the acceleration domain:** the controller asks for an acceleration and converts it to a
  servo command with the identified gain. Both axes then behave the same, even though one servo
  linkage is about half as effective as the other. The integral term learns the true level position
  of the plate during the run.
- **Friction handling:**
  - **Friction compensation:** a small extra push towards the target when the ball is almost still.
  - **Unstick mode:** a temporary, ramped extra tilt when the ball is stuck far from the target.
  - **Dither:** an 8 µs alternating component that breaks static friction.
- **Smooth commands:** a slew-rate limit of 30 µs per frame.
- **Tuning:** the gains were first tuned in a simulator ([`simulate.py`](simulate.py)) that models delays,
  servo backlash, static friction and camera noise. They were then refined on the real machine.

### Firmware and safety ([`firmware/`](firmware/BallPlateBalance/BallPlateBalance.ino))
- **Hardware:** an Arduino UNO drives the servos through a PCA9685 PWM board over a simple text
  protocol (115200 baud).
- **Command limits:** commands are applied immediately but rate-limited, and anything beyond ±250 µs
  from the stored level position is rejected.
- **Watchdog:** with no commands for 300 ms the plate returns level, and after 1.5 s the servo outputs
  are switched off.
- **Testing:** [`test_firmware.py`](test_firmware.py) checks the firmware's limits and
  watchdog.

## What I learned from the hardware

Most of the improvements came from finding physical causes rather than from changing gains:

- **Reflections:** the clear tape over the markers caused glare that made them disappear at certain
  tilt angles. Markers printed on matte paper and fixed with double-sided tape solved it.
- **Lighting:** a strong lamp directly above the plate created a bright hotspot that hid the ball's
  colour. Diffuse light from the side works best.
- **Surface:** a soft, wavy cardboard surface creates a ±40 µs "dead zone" where the ball does not
  move, and differences from run to run. Gluing the whole sheet down and flattening a raised tape
  joint gave the best runs. A hard, flat matte surface is the next step.
- **Ending a run:** the servos hold their position after the pulses stop, so the final tilt decides
  whether the ball stays still. The run now ends only when the ball has settled at the centre, with
  the plate at the learned level position.
- **Jerky commands:** fast command changes made the plate vibrate and the ball harder to hold.
  Smoother commands (slew-rate limit) worked better.

The full lab notebook of every run is in [`docs/lab_notebook.md`](docs/lab_notebook.md).

## Repository layout

| Path | Content |
|---|---|
| `balance.py` | Main program: vision → estimation → control → serial, in one process |
| `bp/` | Modules: `vision.py`, `controller.py`, `arduino.py`, `config.py` |
| `config.json` | Tuned parameters (override the defaults in `bp/config.py`) |
| `simulate.py` | Simulator used for tuning |
| `test_firmware.py` | Bench test of the firmware (servo power off) |
| `analysis/` | System identification, tuning and plotting scripts |
| `firmware/` | Arduino UNO firmware |
| `data/` | Log of the run shown above (one JSON line per camera frame) |
| `docs/images/` | Renders and figures |
| `docs/lab_notebook.md` | Record of every run and design decision |
| `docs/aruco_markers_16mm.pdf` | Printable sheet with the four markers |

## Running it

Tested on Windows 11 with Python 3.14.

```powershell
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python balance.py                          # preview: camera and controller, servos NOT moved
.venv\Scripts\python balance.py --active --duration 30   # active run (needs the firmware and servo power)
```

Other options: `--circle R T` makes the ball follow a circle of radius R mm, completing one lap every
T seconds. `--target X Y` holds the ball at another point. `--wait-radius R` arms the servos with the
plate level and starts when the ball rests at least R mm from the centre. FFmpeg is optional: set
`BALL_PLATE_FFMPEG` to its path, or the program falls back to OpenCV's DirectShow capture.

## How it was built

I built and tested the machine and directed its design. I worked with AI assistants (OpenAI Codex and
Anthropic Claude) on the software and on parts of the CAD work. My role was the concept, 3D printing
and assembly, the experiments, and deciding what to try next from what the hardware actually did. Several of the
key fixes above came from observing the real system. The project taught me how important it is to
verify a model's suggestions against the physical machine.

## License

Code: MIT. CAD files, images and data: CC BY 4.0. See [LICENSE](LICENSE).
