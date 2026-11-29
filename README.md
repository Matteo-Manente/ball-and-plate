# Ball & Plate — vision-based balancing of a ball on a tilting plate

A two-axis balancing machine. A webcam tracks an orange ping-pong ball on a plate that two hobby servos
can tilt. Software running on a PC estimates the ball's position and
velocity and moves the servos to bring the ball to the centre of the plate and hold it there.
The whole structure is 3D printed: only the servos, the electronics, the webcam, the push rods, the ball
joints and the screws are bought parts.

The project covers the whole chain: mechanical design and 3D printing, electronics, Arduino firmware,
computer vision, state estimation, system identification and feedback control.

<p align="center">
  <img src="docs/images/demo_side_by_side.gif" width="96%" alt="The ball is rolled onto the plate and brought to rest in the centre; left: the machine, right: what the vision sees">
  <br><sub>Left: the machine. Right: what the vision sees (markers, plate centre, detected ball and its trail).
  The ball is rolled in about 100 mm from the centre and is at rest in the centre after 4.3 s.</sub>
</p>

<p align="center">
  <img src="docs/images/render_overview.png" width="48%" alt="CAD render of the machine">
  <img src="docs/images/camera_frame.jpg" width="48%" alt="Camera view with the four ArUco markers and the detected ball">
</p>

<!-- Video: add the link here when it is online, e.g. [▶ Watch the video (1 min)](https://youtu.be/...) -->

## Result

Two different tests answer two different questions. In both, the ball is rolled onto the plate,
already moving, and the control starts as soon as the camera sees it.

**Conditions:** orange ping-pong ball (40 mm) on a black matte cardboard sheet glued to the plate,
diffuse light from the side, delay from camera frame to servo command 11–15 ms (median).

### 1. Bringing the ball to rest — the clip at the top

*How fast does a ball rolled onto the plate come to rest in the centre?* The run ends by itself once
the ball has stayed within 3 mm of the centre for 2 s; then the plate returns level and the servos
are switched off. Current configuration ([`config.json`](config.json)).

| Run shown in the clip | |
|---|---|
| Start | rolled in ≈ 100 mm from the centre |
| Within 5 mm of the centre after | 3.7 s |
| At rest (within 3 mm for 2 s in a row) from | **4.3 s** |
| Distance from the centre after the servos are switched off | 1.1 mm |

<p align="center"><img src="docs/images/run_settle_response.png" width="80%" alt="Ball position, distance from target and servo commands during the run shown in the clip"></p>

**Repeatability:** in all 5 runs with this configuration (starts 54–100 mm from the centre) the ball
came to rest and the run ended by itself, after 4.3, 9.3, 12.2, 14.5 and 18.9 s (median 12.2 s). The
ball never left the plate. The clip shows the fastest run.

### 2. Holding the ball — a 60 s run

*Once the ball is in the centre, how precisely is it held there?* The run lasts a fixed 60 s
(`--fixed-duration`). This run used an earlier configuration: integral gain 1.5 instead of the current
3, and no pause of the integral while the ball moves fast. Gains, dither and limits were the same.

| 60 s run | |
|---|---|
| Start | rolled in ≈ 64 mm from the centre |
| Median distance from target, last 10 s | **1.2 mm** |
| Maximum distance from target, last 10 s | 2.9 mm |
| Frames within 2 mm, last 10 s | 89 % |

<p align="center"><img src="docs/images/run_hold60s_response.png" width="80%" alt="Ball position, distance from target and servo commands during the 60 s run"></p>

This is the best of the 60 s runs; over repeated runs the median distance in the last 10 s varies
between about 1.2 and 3 mm.

### What limits the result

The plate surface rather than the controller: the cardboard sheet is slightly wavy, and the ball tends
to stop in small hollows a few millimetres from the centre, so results vary from run to run. The light
matters too: when the daylight fades, the vision noise doubles and the plate starts to hunt.
The raw data of both runs is in [`data/`](data/). The figures are produced by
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
- **Fully 3D printed:** base, covers, camera portal and support, pylon, gimbal, plate, servo levers,
  plate mounts and marker holders are all printed parts, designed in SolidWorks.
- 210 × 210 mm plate (200 × 200 mm usable) on a **3D-printed two-axis gimbal (universal joint)**.
- Two MG996R servos, each with a lever and a push rod acting on the plate 75 mm from the gimbal axis.
- The camera sits on a portal above the plate. Four ArUco markers on printed side holders mark the plate.
- **CAD:** the complete SolidWorks model is in [`CAD/`](CAD/). Open `ball_and_plate.SLDASM`
  (SolidWorks 2025 or later). For other CAD programs, `ball_and_plate_step.zip` contains the whole
  assembly as a STEP file. The wiring part shows an indicative cable route.

<p align="center">
  <img src="docs/images/assembly.gif" width="70%" alt="The machine assembling itself from a fully exploded view">
  <br><sub>From the fully exploded view to the assembled machine (CAD).</sub>
</p>

<p align="center">
  <img src="docs/images/render_gimbal.png" width="48%" alt="Exploded view of the 3D-printed gimbal">
  <img src="docs/images/render_actuation.png" width="48%" alt="Actuation: two servos, one per axis, each with lever and push rod under the plate">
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
  of the plate during the run; it is paused while the ball moves faster than 50 mm/s, so a ball rolled
  onto the plate does not wind it up.
- **Friction handling:**
  - **Friction compensation:** a small extra push towards the target when the ball is almost still.
  - **Unstick mode:** a temporary, ramped extra tilt when the ball is stuck far from the target.
  - **Dither:** a 15 µs alternating component that breaks static friction. With 8 µs the ball often
    sat a few millimetres off the centre for 10–20 s.
- **Smooth commands:** a slew-rate limit of 30 µs per frame.
- **Tuning:** the gains were first tuned in a simulator ([`simulate.py`](simulate.py)) that models delays,
  servo backlash, static friction and camera noise. They were then refined on the real machine.

### Firmware and safety ([`firmware/`](firmware/BallPlateBalance/BallPlateBalance.ino))
- **Hardware:** the PC sends commands to an Arduino UNO over USB with a simple text protocol
  (115200 baud); the Arduino drives the servos through a PCA9685 PWM board.
- **Wiring:** the PCA9685 is connected to the Arduino by I²C (SDA → A4, SCL → A5) plus 5 V and ground.
  The servos get their own power from the DC jack, through the screw terminal of the PCA9685. The cables
  leave the Arduino compartment through a slot in its wall.

<p align="center">
  <img src="docs/images/render_electronics.png" width="80%" alt="Base without its covers: Arduino UNO, PCA9685 board, DC jack, the two servos and the wiring between them">
</p>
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
  colour. Diffuse light from the side works best. When the daylight fades, the position noise doubles
  and the controller turns it into plate motion, so the lamp stays on in the evening.
- **Surface:** a soft, wavy cardboard surface creates a ±40 µs "dead zone" where the ball does not
  move, and differences from run to run. Gluing the whole sheet down and flattening a raised tape
  joint gave the best runs. A hard, flat matte surface is the next step.
- **Ending a run:** the servos hold their position after the pulses stop, so the final tilt decides
  whether the ball stays still. A run now ends as soon as the ball has stayed within 3 mm of the
  centre for 2 s, with the plate at the learned level position.
- **Jerky commands:** large, fast command changes made the plate vibrate and the ball harder to hold,
  so the commands are slew-rate limited. A small, fast dither, on the other hand, helps.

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
| `CAD/` | Complete SolidWorks model (`ball_and_plate.SLDASM`) and the assembly as STEP (zipped) |
| `data/` | Logs of the runs shown above and of run 30 (one JSON line per camera frame) |
| `docs/images/` | Renders, figures and the demo clip |
| `docs/lab_notebook.md` | Record of every run and design decision |
| `docs/aruco_markers_16mm.pdf` | Printable sheet with the four markers |

## Running it

Tested on Windows 11 with Python 3.14.

```powershell
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python balance.py                          # preview: camera and controller, servos NOT moved
.venv\Scripts\python balance.py --active --on-sight      # active run (needs the firmware and servo power)
```

With `--on-sight` the plate is held level and the control starts as soon as the ball is rolled onto
it. A run lasts at most 60 s and ends by itself once the ball has stayed within 3 mm of the centre for
2 s (`--fixed-duration` always runs the whole `--duration`). `--record` saves the annotated camera
view to an MP4 file.

Other options: `--circle R T` makes the ball follow a circle of radius R mm, completing one lap every
T seconds. `--target X Y` holds the ball at another point. `--wait-radius R` arms the servos with the
plate level and starts when the ball rests at least R mm from the centre. FFmpeg is optional: set
`BALL_PLATE_FFMPEG` to its path, or the program falls back to OpenCV's DirectShow capture.

## How it was built

I designed the machine in SolidWorks, then 3D printed, assembled and wired it. I set up
the camera, the markers and the servos and tested the machine run by run: the result of each test
decided the next change, in the mechanics as well as in the software. I defined how the software should
work and developed it with AI assistants (OpenAI Codex and Anthropic Claude), which I used to write and
debug the code.

## License

Code: MIT. CAD files, images and data: CC BY 4.0. See [LICENSE](LICENSE).
