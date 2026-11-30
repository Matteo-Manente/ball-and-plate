# Lab notebook — balancing control

This is the working record of the balancing software: what was tried, what was measured and why each
change was made. The [README](../README.md) is the short summary.

The balancing software was rewritten from scratch in November 2026. The earlier version of the project,
developed with OpenAI Codex, lives in a separate folder and was left untouched. Its test logs and its
vision algorithms were only read, and the algorithms were copied here.

## What changed compared with the earlier version

| | Earlier version (Codex) | This version |
|---|---|---|
| Structure | Python server + PowerShell script (1776 lines, ~30 options) linked over HTTP | A single Python program: vision → estimation → control → serial |
| Firmware | `ARM FAST`: ramp of 6 µs every 20 ms (60 µs take 200 ms) | `ARM DIRECT`: SET applied at once, max step 60 µs / 20 ms |
| Model | Same gain on both axes, hand-set trims | Per-axis gains **identified from the logs**: CH0 −2.3 and CH1 −1.1 mm/s² per µs |
| Control | Many threshold rules (unsticking, pulses, refinements…) | Kalman filter + delay predictor + PID on acceleration |
| Level position | 32 µs trim written by hand | The integral term estimates it during the run |
| Watchdog | Switches the pulses off after 700 ms | After 300 ms the plate returns level, after 1.5 s it switches off |

## How to use it

All commands are run in PowerShell, in the project folder.

1. **Close any other program that uses the webcam or the COM4 port** (e.g. the earlier marker
   monitor or calibration panel).
2. **Upload the firmware** (only once), with the servo power supply off:
   ```
   & "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --upload -p COM4 --fqbn arduino:avr:uno firmware\BallPlateBalance
   ```
   Then check it with the servo power still off: `.venv\Scripts\python test_firmware.py`.
3. **Preview**: webcam and computations running, no commands to the servos.
   ```
   .venv\Scripts\python balance.py
   ```
4. **Active run**: power supply on, ball on the plate.
   ```
   .venv\Scripts\python balance.py --active --on-sight --record
   ```
   The program waits until it sees the markers, arms the servos with the plate level and starts as
   soon as the ball is on the plate. The run lasts at most 60 s (`--duration`) and ends earlier, by
   itself, once the ball has stayed within 3 mm of the centre for 2 s (`--until-settled S` changes the
   2 s; `--fixed-duration` always runs the whole duration, for comparing configurations). It also
   stops with Q/ESC in the window, with Ctrl+C, or if the ball leaves the plate or is no longer seen.
   On exit the plate returns level and the pulses are switched off. `--record` saves what the vision
   sees (markers, centre, ball and its trail, numbers) to `log/<run>_vision.mp4`.
5. **Plot of a run**: `.venv\Scripts\python analysis\plot_log.py log\<file>_active.jsonl`.

To start while the ball is still moving, use `--on-sight` instead of `--wait-radius`: the servos are
armed with the plate level and the control starts as soon as the ball is seen inside the plate for 3
frames in a row (about 0.1 s), even if it is rolling. Put it down or roll it in gently: a ball entering
at 350–550 mm/s crosses the plate in half a second and cannot be stopped.

Other options: `--target X Y` (mm), `--circle R T` (circular path), `--source monitor` (uses the
earlier marker monitor instead of the webcam), `--no-window`.

## Tuning (`config.json`)

Gains, level positions and delay were re-measured on runs with `ARM DIRECT`
(`analysis/identify_from_logs.py`). The earlier logs, recorded with the slow ramp, underestimated
the gain of CH1 (−1.1 instead of about −1.7).

The initial gains (kp 15, kd 6.5, ki 7) came from a grid search in the simulator
(`analysis/tune_gains.py`). In simulation, from 8 starting points up to 90 mm from the centre, the
ball gets within 2 mm in about 3.5 s. The RMS error is 0.4–0.7 mm with gain ±35 %, delay +40 ms, a slow
servo or a level position wrong by 15 µs, and 1.2 mm with double backlash and high friction.
**These are results of a model.** The real static friction of the ping-pong ball was the big unknown.

### Runs on the real plate, 23–24 November (30 s each, frame-to-command latency about 13 ms)

| Run | Configuration | Start | Median error, last 10 s | Within 2 mm |
|---|---|---|---|---|
| 1 | model from the earlier logs, kp15 kd6.5 ki7 | 14.7 mm | 1.71 mm (Y oscillates at 1 Hz) | 64 % |
| 2 | re-measured model, kp15 kd6.5 ki7 | 17.7 mm | 2.82 mm (slow drift from the integral) | 31 % |
| 3 | re-measured model, **kp18 kd7 ki3** | 21.5 mm | **1.46 mm** | **74 %** |
| 4 | kp18 kd7 ki3, start from far away | 62.5 mm | ~8 mm (ball stuck, then plate cleaned) | — |
| 5 | same, plate sanded, **evening with little light** | 60.2 mm | 4.75 mm (agitated commands) | 0 % |
| 6 | same + lamp + marker filter | 89.9 mm | 4.67 mm (sticks and breaks free in jerks) | 26 % |
| 7 | same + **dither 8 µs** (sign alternating every frame) | 84.1 mm | 3.44 mm (slides slowly to the centre, integrals at their limit of 60) | 5 % |
| 8 | as 7 (demonstration) | 101.5 mm | **0.90 mm** (max 1.34; still for 5 s at y = −70 with the plate at its limit, then to the centre) | **100 %** |
| 9 | 24/11, plate sanded again, integral max 60 | 81 mm | 4.0 mm (still for 13 s at y = −10, then a small ±3 mm circle) | 3 % |
| 10 | **integral max 150, Y limit ±150 µs** | 94.7 mm | 3.58 mm (arrives in 2 s without stopping, then slow drift ±5 mm) | 8 % |

Run 5: with little light (mean image brightness about 20/255) marker ID3 jittered by 2.5 px. Position
noise went from 0.08 to 0.22 mm and the commands changed by 30 µs per frame (8 µs in daylight). Since
then the marker centres are filtered (`estimation.marker_filter`). **Good diffuse light on the plate
is needed anyway**, without reflections on the ball.

Runs 7–10: the real tilt measured from the markers always follows the command in the same way, so the
push rods do not slip. The remaining limit is the plate surface.

**Centre (24/11):** with the ball resting on the physical centre of the plate (on a washer), the webcam
sees it at (+7.0, +2.4) mm from the centre of the markers. Possible causes are parallax (the centre
of the ball is 20 mm above the plane) or the marker positions. By choice the target stays at the
centre of the markers (`target_offset_mm` = 0). To use the physical centre, set `[7.0, 2.4]`.
To repeat the measurement: `python -B analysis/measure_center.py`.

### Cardboard surfaces, 24–25 November

| Run | Configuration | Start | Median error | Within 2 mm |
|---|---|---|---|---|
| 11 | 24/11, white cardboard on the plate | 93.7 mm | 3.14 mm (ball hard to see, noise at rest 1.1 mm) | 27 % |
| 12 | 25/11, **matte black cardboard** (noise at rest 0.03 mm) | 97.5 mm | 3.13 mm (at the centre in 2 s; still for 5 s at y = +9, then slow drift ±4 mm with the integral) | 16 % (73 % within 4 mm) |
| 13 | black, **kp24 kd8 ki1.5** | 94.3 mm | 3.09 mm from 10 s, **1.91 mm in the last 10 s** (slow approach, Y integral −135) | 28 % from 10 s, 53 % last 10 s (90 % within 4 mm) |
| 14 | black, kp24 kd8 ki1.5, **dither 15 µs** | 95.6 mm | **1.50 mm** from 10 s (1.62 last 10 s) | **70 %** from 10 s (95 % within 4 mm) |
| 15 | as 14, **cardboard glued** with double-sided tape; SolidWorks open (vision 11 ms instead of 2.6) | 115.2 mm | 3.66 mm from 10 s (at the centre in 1.5 s without stopping, then Y oscillates ±3–4 mm) | 15 % (58 % within 4 mm) |
| 16 | as 15, applications closed | 114.7 mm | 6.49 mm from 10 s | 5 % |

Runs 11–16: median error computed from t = 10 s to the end. With black cardboard the 90th percentile
drops from 6.2 to 4.6 mm.

Runs 12 and 13: the ball rests near the centre both with CH1 at 1230 µs and at 1145 µs. The markers
confirm that the plate really is tilted more in run 13: about 12 px of difference, consistent with
85 µs. So on cardboard the ball stays still even on a slope of about 140 mm/s², i.e. 0.8°. The cause is
the rolling resistance of the soft cardboard, or a dip in it. The "level position" therefore depends on
the side the ball comes from. A hard, smooth, matte black surface (plexiglass, or a plate painted matte
black) should greatly reduce this dead zone.

In runs 12–14 the ball ends near the centre with the commands below. The markers confirm the real tilt
each time, so the dead zone is about ±40 µs per axis.

| Axis | Mean command at the end of the run (runs 12–14) |
|---|---|
| CH0 | 1566 / 1554 / 1526 µs |
| CH1 | 1235 / 1146 / 1187 µs |

The level positions were set to the middle of this zone, so the integral starts from the centre and
has less to build up. The 15 µs dither helps a lot to free the ball. The command changes by about
30 µs per frame, almost all of it due to the dither.

**Reflections (runs 15–16).** Marker ID0 was lost in 75 % of the frames because of **the lamp reflecting
on the clear tape** over the markers, only at certain tilts (CH1 ≈ 1270 µs → 0 %). Vision time went
from 3 to 11 ms and the position was less accurate. On 25/11 the markers were reprinted on matte paper
and fixed with double-sided tape from below: now they are seen 100 % of the time over the whole travel.
Compared with run 14 they moved by at most 2.4 mm; the rectangle measures about 235 × 187 mm (0.5 %
larger) and the centre moved by (−0.3, +1.3) mm. No correction to `config.json` was needed.

| Run | Configuration | Start | Median error, last 10 s | Within 2 mm |
|---|---|---|---|---|
| 17 | new matte markers, daylight fading | **133.6 mm** (corner) | 2.22 mm | 42 % (92 % within 4 mm) |
| 18 | as 17, **side lamp** (noise 0.05 mm, no `orange-recovery`) | 133.2 mm (corner) | 3.08 mm from 10 s, 3.37 last 10 s | 23 % (81 % within 4 mm) |

Run 17: vision back at 2.8 ms, markers at 94–100 %. But the darker ball sometimes fails the tight
colour threshold and is found with the loose one (`orange-recovery`, 172 frames). The two centres differ
by about 3 mm, so the position noise went from 0.04 to 0.5 mm and the commands jumped by 90 µs.

Run 18: the vision is clean, but the ball arrives within about 10 mm in 1.5 s and then approaches
slowly, in about 8 s, while the integral grows to −90. The command that holds the ball changes with the
side it comes from: CH0 1509–1562, CH1 1179–1237 in runs 14–18. Even with the cardboard glued there is
a dead zone of about ±40 µs, due to the rolling resistance of the cardboard. The level positions are now
the mean of runs 14–18: x 1527, y 1205.

**Light:** a strong lamp perpendicular to the plate, i.e. from above like the webcam, makes a huge
reflection in the middle of the cardboard. The ball turns white and is no longer seen, and marker ID1
is washed out. **Side, diffuse** light is needed.

### Friction compensation (25/11)

Parameter `control.friction_comp_mm_s2`, now 60. When the ball is almost still away from the target,
the controller immediately adds 60 mm/s² towards the centre, i.e. about 30 µs on CH0 and 34 µs on CH1,
instead of waiting for the integral to build them up.
- The push grows from 0 to its maximum between 1 and 3 mm of error (`friction_ramp_mm` = 2).
- It fades out when the Kalman velocity exceeds 5 mm/s (`friction_still_speed_mm_s`).
- It uses the Kalman velocity and not the predicted one, because when the ball is stuck the predictor
  believes it is already moving.
- Like the dither, it is not fed to the predictor.

Simulated with `python -B analysis/friction_compensation_sim.py 0 60`. The plant simulates the
"cardboard": static friction 80 mm/s², rolling resistance 30 mm/s², true level position shifted by
±30 µs.

| Cardboard simulation | without | 60 mm/s² |
|---|---|---|
| First arrival within 3 mm (median) | 7.4 s | 2.0 s |
| Within 4 mm from 10 s on | 95 % | 100 % |
| Maximum error from 10 s on | 6.3 mm | 3.5 mm |
| Median error from 10 s on | 1.20 mm | 1.48 mm |

On a smooth plate nothing changes: median error 0.89 vs 0.94 mm.

Run 19 (compensation 60): not valid. The ball was placed at y = +90 mm, on the edge towards markers
0/1, and stayed there for 30 s with CH1 at its maximum (1355 µs). The markers confirm that the plate was
tilted. Meanwhile the X axis held it at x ≈ 0. The ball was probably in the step between the edge of
the cardboard and the frame: climbing a 0.1 mm step needs about 6°, while the plate reaches about 1.5°.
The ball must be placed **on the cardboard**, 60–75 mm from the centre.

Run 20 (compensation 60): ball again on the top side. It stayed still for 9 s at y ≈ 78–85 mm with
CH1 at its maximum, so there is a spot that holds it even on the cardboard, about 1–2 cm from the top
edge. The controller could not free it: after 9 s it was moved by hand. It rolled to the other side,
to y = −98, because the plate was tilted to its maximum. From there it reached the centre in 1.5 s.

| From 12.5 s to the end | Run 18 (no compensation) | Run 20 (compensation 60) |
|---|---|---|
| Median error | 3.11 mm | 2.62 mm |
| Within 2 mm | 25 % | 35 % |
| Within 4 mm | 79 % | 87 % |

An improvement, but small and on a single run. The Y integral still goes down to −60.

### Unstick mode (25/11)

Parameters `control.unstick_*`. If the ball is still (Kalman velocity below 10 mm/s) farther than
`unstick_distance_mm` from the target, the command may exceed `limit_us` by up to `unstick_extra_us`.
The increase is gradual, 150 µs/s. As soon as the ball moves, the normal limits apply again. Near the
centre the balancing stays "gentle". The extra part is not fed to the predictor.
`control.firmware_limit_us` prevents sending commands the firmware would reject.

In simulation a "trap" was added above y = 75 mm, needing 330 mm/s²:
- without unstick mode the ball stays there for 30 s;
- with 60–100 µs extra it gets within 5 mm in about 2 s, at most 9 s;
- the other starting points are unchanged.

To enable it:
1. upload the firmware with `DIRECT_LIMIT` = 250, with the servo power supply off;
2. check the travel with `python -B analysis/check_travel.py 80`, plate without the ball and someone watching;
3. set `unstick_extra_us` = 80 and `firmware_limit_us` = 250.

Run 21 (compensation 60 + unstick 80): start from the top-left corner, (−93, +91) mm, i.e. 130 mm.
The ball started at once, already within the normal limits, so the unstick mode was not needed. It got
within 5 mm in **2.0 s**. From 3.5 s on it stayed within 4 mm 99 % of the time, median error 2.22 mm.
In the last 10 s the median error was **1.99 mm**, within 2 mm 51 % of the time and within 4 mm 100 %.
The spot that held the ball (runs 19–20) was however nearer the middle of the top side, at x ≈ 0 and
y ≈ +80–90.

Run 22: start exactly from the spot of runs 19–20, at (+6, +91) mm. This time the ball started on its
own, with CH1 at 1339–1370 µs, almost the same tilt as in runs 19–20. So the spot does not always hold
the ball. It got within 5 mm in 1.7 s. In the last 10 s the median error is 2.12 mm, within 2 mm 47 %
of the time and within 4 mm 100 %. The unstick mode is still unverified on a truly stuck ball, but it
does no harm.

### End of the run (25/11)

After run 22 the ball moved at the end of the run. Two changes:
- the plate first went to the **mean of the commands of the last 2 s**, i.e. the tilt that really held
  the ball, instead of "level + integral" (in run 22 they differed by 12 µs on X) — reverted after run 24, see below;
- the webcam keeps recording during the ramp and for 3 s after the servos are switched off
  (records with `"phase": "end"`).

To see whether the plate settles or the ball rolls: `python -B analysis/end_of_run.py log/<file>.jsonl`.

Run 23, start (+92, +91) mm:
- **After the servos are switched off the plate does not move**: the tilt from the markers stays
  identical for 3 s. The ball moved by about 7 mm only because it was still moving at the end of the
  run, 4.8 mm from the centre. Since then, when the duration has elapsed, the program keeps balancing
  for at most 5 s until the ball rests (below 8 mm/s) within 3 mm for 0.3 s. Only then does it move the
  plate to the final position. The statistics exclude this phase.
- For 10 s the ball stayed at x = −10 mm with CH0 at its lower limit (1435 µs). The plate was level
  "for the ball" at about 1480 µs, so only 45 µs of push were left. So `x.limit_us` goes from 100 to
  150 µs. A new field `limit_max_us` (x 180, y 220) is the mechanically verified maximum, valid with
  the unstick mode too. The unstick mode now triggers beyond 8 mm (`unstick_distance_mm`).

Run 24: in the last 10 s **median error 1.42 mm, 70 % within 2 mm, 99 % within 4 mm**, the best with
the glued cardboard so far. At the end, however, the plate went to the mean of the commands of the last
second, and the ball rolled to the corner. That mean also contains the proportional push towards the
target: with the ball 1.6 mm below the centre it was about 20 µs on Y. With the plate still, that push
makes the ball roll away. The plate did not move: the tilt from the markers stayed constant.
So the final position went back to **level + integral** (`Controller.level()`), keeping the closing phase.

Run 25: at the end the ball **stayed still** at (−4.7, +2.4) mm for all 3 s. The balancing was worse,
though: 4.06 mm in the last 10 s. The ball stayed around x = −5 mm while the X integral went down to
−122, with CH0 at 1465 µs on average.

**Run-to-run variability on the glued cardboard** (runs 18–25, last 10 s):
- median error between 1.4 and 4.1 mm;
- the mean command that holds the ball in the centre varies by about 80 µs on CH0 (1465–1548) and on
  CH1 (1139–1221).

The markers confirm the real tilt every time: it is not the servos drifting, it is the surface.
Depending on the exact point where it stops, the ball "feels" different local slopes of the cardboard.
With this surface the typical result is a median error of about 2–3 mm. A hard, flat surface (matte
black plexiglass) remains the next step.

### Cardboard glued over the whole surface (25/11 evening)

| Run | Start | Within 5 mm after | Median, last 10 s | Within 2 mm | End of run |
|---|---|---|---|---|---|
| 26 | (−23, −94) | 5.5 s | 2.21 mm | 42 % | still at 1.7 mm |
| 27 | (−92, −95), 132 mm | 2.5 s | 1.88 mm | 56 % | rolled to the corner |
| 28 | (+66, −98) | 1.9 s | 5.09 mm | 4 % | rolled to the corner |

- The variability remains: in run 28 the Y axis entered a ±4 mm oscillation cycle, with CH1 going from
  one limit to the other. The unstick mode is not the cause: it never went beyond ±150 µs after the
  first 5 s.
- In run 28 the closing phase ran without dither, but the ball did not stop anyway; so the dither was
  put back in that phase too.
- **End of run:** the plate does not move after switch-off. Whether the ball stays still depends on
  where it is and on how much the plate is tilted at that moment. On this surface no fixed position
  guarantees it: the ball stays in the centre for sure only while the controller is active.

Run 29: **dither 0** and maximum step 30 µs per frame, to make the movements smoother.
- The command is much calmer: it changes by 6–9 µs per frame (median) instead of 30.
- On X the ball stayed at −0.2 mm on average, oscillating by only 4 mm in total.
- On Y it stayed for 25 s at y ≈ −7 mm, with CH1 at its limit (1055 µs) in 52 % of the frames and the Y
  integral saturated at −150. Free on X and stuck on Y: the sign of a **groove parallel to the X axis**,
  about 7 mm below the centre, towards markers 2/3. Probably the joint between two strips of
  double-sided tape. Median error 6.35 mm. At the end it stayed still.
- The unstick mode did not start because the ball was within 8 mm.
- Next configuration: dither 8 µs (half of before), maximum step 30 µs, unstick beyond 5 mm.

**Run 30 — the best so far.** Configuration: dither 8 µs, maximum step 30 µs, unstick beyond 5 mm.
The tape joint had been checked and pressed down.
- Start from the corner (+94, −95), i.e. 133 mm: within 5 mm in **2.0 s**.
- Last 10 s: **median error 1.31 mm, 79 % within 2 mm, 100 % within 4 mm, maximum 3.0 mm**.
- The command changes by 16 µs per frame (median), against 30 with a 15 µs dither: the plate moves
  more smoothly.
- The closing phase found the ball at rest in the centre after 3.6 s. At the end the ball moved by about
  8 mm and stayed there, without rolling away. The unstick mode was not needed.

Done on 25/11: firmware uploaded (test passed) and travel checked without the ball. CH0 is linear up
to ±180 µs, CH1 up to +220 and −230 µs, with no end of travel. The unstick mode is active with 80 µs.

### Integral gain and thrown starts (27/11)

Configuration of run 30 (kp 24, kd 8, ki 1.5), 30 s runs, statistics from `analysis/run_stats.py`.
In the simulator, with the ball starting at rest, doubling ki to 3 looked like a clear gain
(`analysis/compare_gains_sim.py`: median 0.92 mm and 91 % within 2 mm, against 1.45 mm and 75 %).

| Run | Change | Start | Median, last 10 s | Within 2 mm, last 10 s | Integral at the end (x, y) |
|---|---|---|---|---|---|
| 13:25 | none (reference) | at rest, `--wait-radius 60` | 1.50 mm | 72 % | +20, −25 mm/s² |
| 15:46 | ki 3 | thrown, `--on-sight` | 1.92 mm | 52 % | +93, −95 |
| 15:48 | ki 3, integral only within 10 mm | thrown | 2.08 mm | 45 % | +150 (limit), −90 |
| 15:52 | none (check) | thrown | **1.46 mm** | **77 %** | +12, −24 |
| 15:56 | integral paused above 80 mm/s | thrown | 3.63 mm | 23 % | −5, −147 (limit) |

- **ki 3 is worse on the real plate.** The integral grows to 100–150 mm/s² and stays there: the plate
  is held tilted by about 40–70 µs while the ball, held by the friction of the cardboard, stays 2–5 mm
  off the centre. The simulator, with the ball starting at rest, did not show this.
- **The level of the plate has not moved.** The check run with ki 1.5 gives the same integral and the
  same mean commands as in the morning (1533/1186 µs against 1536/1192 µs). So the large integrals
  come from ki 3, not from the mechanics.
- **Thrown starts work.** The ball enters at 37–110 mm from the centre, overshoots to about 95 mm on
  the other side and is within 5 mm after 2.5–4 s. Two throws that were too fast (350 and 550 mm/s)
  crossed the plate in 0.3–0.5 s and left it even with the servos at the limit.
- **Integral paused while the ball is fast** (`control.integral_max_speed_mm_s`, new, 0 = off). In
  run 15:52 the Y integral wound up to +45 during the throw and took about 12 s to come back to −25.
  The pause stops that, but in simulation (`analysis/compare_throw_sim.py`, 6 throws × 3 level
  errors) it brings no clear benefit, and in the real run 15:56 the ball stopped at y ≈ −5/−8 mm for
  20 s while the Y integral went to its limit. It is the same place as the groove of run 29, about
  7 mm below the centre. The pause stays off.
- **Conclusion:** `config.json` keeps ki 1.5. The spread between runs with the same configuration is
  as large as the effect of these changes, so one run is not enough to judge a small change. The
  surface (a hard, flat plate) still matters more than the gains.
- Fixes: `config.json` files saved by PowerShell with a BOM are now read correctly. With `--on-sight`,
  a first frame without the ball no longer stops the program: the plate stays level until it is seen.

### Filmed runs, dither and runs that end when the ball settles (27/11, late afternoon)

60 s runs filmed with the phone and recorded with `--record` (ball rolled in, `--on-sight`):

| Run | Change | Stable after | Median 3–10 / 10–20 / 20–40 / 40–60 s (mm) | Last 10 s |
|---|---|---|---|---|
| 16:02 | ki 1.5, dither 8 | 15 s | 4.31 / 2.52 / 1.58 / 1.37 | 1.21 mm, 92 % within 2 mm |
| 16:05 | same | — | 2.68 / 2.00 / 1.73 / 2.23 | 2.77 mm |
| 16:07 | same | — | 4.63 / 2.94 / 2.11 / 2.84 | 2.42 mm |
| 16:09 | dither 15 | 2 s | 2.06 / 1.50 / 1.23 / 1.13 | 1.15 mm, 89 % within 2 mm |
| 16:12 | dither 15 | 2 s | 1.19 / 1.86 / 1.86 / 1.24 | 1.28 mm |

- With dither 8 the integral needed 10–20 s to find the "level" for the ball, and that level changed
  from run to run (final X integral +133, +51, +8). With dither 15 the ball sticks less and the
  integrals stayed within ±25. The command changes by about 30 µs per frame instead of 16.
- **Light matters again.** Run 16:16 (same settings as 16:09/16:12, same commands on replay) oscillated
  by ±3–5 mm and never settled: position noise 0.14 mm and marker jitter 0.75 px against 0.07 mm and
  0.25–0.5 px, as the daylight faded. With the side lamp on, the noise went back to 0.07 mm.
- The recording thread costs nothing measurable during active runs (latency 12–13 ms).

**Runs that end when the ball settles** (the new default: within 3 mm for 2 s):

| Configuration | Ended after |
|---|---|
| ki 1.5, dither 15 | 32 s, 52 s (the second with `x.pwm_level` 1544) |
| ki 3, dither 15, integral paused above 80 mm/s | 8.6 s |
| **ki 3, dither 15, integral paused above 50 mm/s** | **12.2 s, 18.9 s** |
| ki 4.5, same | never (60 s): Y integral at its limit, the plate hunting |

- Moving `x.pwm_level` to the mean of the day (1544) did not help: in that run the X integral went the
  other way (−97). The level needed to hold the ball shifts by ±50 µs from run to run, so the integral
  must be fast enough to find it each time; ki 3 is the best compromise.
- The pause of the integral (`integral_max_speed_mm_s`) now uses the total ball speed: with the speed
  along each axis, a diagonal throw still wound up the X integral to +57 (it moved at only 40 mm/s
  along X).
- The ball tends to stop 2–5 mm from the centre, sometimes on one side and sometimes on the other: after
  many runs the cardboard probably has a small hollow at the centre.
- **`config.json` now has ki 3, dither 15 µs and `integral_max_speed_mm_s` 50.** A hard, flat surface
  is still the next real improvement.

With the new `config.json`: 16:36 ended after 14.5 s (start 87 mm). **16:37 is the best run of the day
and the one used for the video:** the ball rolled in 100 mm from the centre, was within 3 mm after
4.3 s and the run ended by itself 2 s later. After the servos were switched off the ball stayed at
(0.8, −0.7) mm. Log `20261127_163730_active.jsonl`, vision video `20261127_163730_active_vision_h264.mp4`.

## Troubleshooting

- If the **servos buzz or get hot** (the command changes by tens of µs every frame):
  `"estimation": {"process_noise_mm_s2": 200}` and `"control": {"dither_us": 5}`.
- If the ball **oscillates** around the centre: increase `kd` or reduce `kp`.
- If it **arrives slowly** or stops far away: increase `kp` or `ki`.
- If it stays **still off-centre** because of friction: increase `ki` or try `dither_us` = 4–6.
- `x.pwm_level` and `y.pwm_level` are initial guesses. The integral corrects them, but they are worth
  updating if `integ` stays large in the logs.

## Safety

- Normal excursion of the controller: CH0 ±150 µs (±100 until 25/11), CH1 ±150 µs around the EEPROM centre.
- With the unstick mode the command can reach CH0 ±180 µs and CH1 ±220 µs (`limit_max_us`), only
  with the ball still away from the centre.
- The firmware rejects anything beyond ±250 µs in `ARM DIRECT` anyway (since 25/11; ±150 µs before).
- Mechanical travel checked without the ball on 25/11 with `analysis/check_travel.py`: linear up to
  these values. If push rods or servos are changed, repeat the check before using the unstick mode.
