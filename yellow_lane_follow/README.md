# Yellow Lane Follow: Camera-Only Centre-Line Following for Rover1

A small rover that follows the **yellow dashed centre line** of an arena using only one forward-facing camera. No lidar, no map, no bird's-eye-view (BEV) transform and no neural network. The pipeline is a simple HSV colour threshold for yellow, a direct row-to-ground distance map, pure pursuit, and a small online learner that uses the IMU gyro to learn how the base actually turns. It runs on live camera frames only.

> **Where things stand:** The rover completes the full lap between the white boundaries at 0.10 m/s. At the sharpest bend, the body can still brush the inner white line on some runs. That is documented honestly in [Open Issues](#9-open-issues).

---

## 1. Overview

| Item | Detail |
|---|---|
| **Goal** | Follow only the yellow dashes, staying between the white boundary lines |
| **Platform** | Rover1, Raspberry Pi 5, ROS 2 Jazzy, output on `/cmd_vel` |
| **Sensors** | Intel RealSense D435I colour stream (640x480) and its IMU gyro (`/imu`) |
| **Software** | Python, OpenCV, NumPy, `rclpy`. Live camera frames only, no BEV, no network |
| **Arena** | Road about 50 cm wide, 4 tight right bends, driven clockwise |
| **Rover** | Body about 29 cm wide, so only about 10 cm of margin per side |
| **Speed tested** | 0.10 m/s |

Everything lives in one file, `yellow_follow.py`: a `Yellow` class (perception), a `Learner` class (online learning), a `command()` function (control), and a ROS 2 node around them. (An `--offline` image-replay mode exists in the file but was not used for any of the results here: all testing was on live frames.)

---

## 2. Background: Why a Yellow-Only Approach

My earlier drives (11 to 17) used a heavier pipeline: a BEV / perspective lane estimate with white-line clearance checks and a bend-turn routine triggered by landmarks (crossing, arrows). It was clean on the straight but unreliable at the bend:

- The BEV heading read about +4 degrees on a live straight, so bend triggers fired on the straight and steered the nose into the right line.
- In the bend, the perspective lane confidence dropped (0.73 to 0.30), so the heading signal was weak and the right front tyre touched the line.
- Several fixes (curve-out shift, shorter pursuit, landmark trigger) either oscillated or fired at the wrong place.

So I simplified: follow **only the yellow dashes**, from live frames, with a minimal pipeline whose every step shows up in the log. The rest of this README describes that version.

---

## 3. The Problem: Tight Bends and Early Turning

The first versions followed the dashes well on straights but failed at the bends. The rover **turned early**, and the body clipped the inner (right) white line.

### Why It Happened

- **Weak turn at the bend.** The aim point sits only about 5 cm past the first visible dash. The fitted line heads 35 to 52 degrees right, but the aim point moves only 7 to 15 cm sideways, so the rover steers as if the bend were about 6 degrees. Half of the command is then lost in the base.
- **Ripple.** As the nearest dash changes, the lookahead and the line heading jump every half second, so the turn rate swings between -0.05 and -0.23.
- **Camera blind zone.** The camera cannot see the ground closer than about **0.42 m**. The controller was steering toward a point about **0.47 to 0.6 m ahead**. At a bend, that point sits on the inside of the corner, so the rover cut it.
- **Very little line visible.** At a bend, only **5 to 25 cm** of a dash is in view, so the line fit gets weak (`fit1` or `fit0` in the logs).
- **Camera is not body centre.** The camera sits about 2.3 cm left of the body centre, and the wheel axle is behind the camera. Following the line with the camera means the body is off the line.
- **The base under-delivers turns.** The base only delivers about 55% of the commanded turn rate, so turns were weaker and later than commanded.

### Evidence from the Drive Logs

These numbers come from the real drive logs in `logs/` (drive 10 at 0.08 m/s, then the 0.10 m/s runs).

| Situation | What the log showed |
|---|---|
| **Straight** | `aim +2cm`, `alpha ≈ 0`, `w ≈ 0.00`. Centred, almost no steering needed |
| **Bend entry** | `span 5-10cm`, `aim +22 to +28cm`, `fit0/fit1`. Only a stub of dash visible |
| **Dash leaves view** | `HOLD (no yellow)`, then `SEARCH turning right`. The rover paused and spun in place |
| **Turn response** | Commanded `w -0.35`, delivered about `-0.19`. The base delivers 53 to 58% of the command |
| **Learner drift** | Bend shift `sh` crept from 0 to +7.8 cm over one lap |

*Figures: `figures/bend_problem_diagram.png` and `figures/overlay_bend.png` (add before publishing).*

---

## 4. How It Works: The Pipeline

### 4.1 Perception (`Yellow` class)
1. **HSV threshold (colour thresholding, not a neural segmentation).** The compressed live frame is converted to HSV. Yellow is `H 12-42, S >= 70, V >= 70`, then cleaned with a small open and close. The runs here used the full 640x480 frame (`--scale 1.0`).
2. **Horizon crop.** Everything above the horizon (walls, windows, cardboard) is zeroed, because it is never the road.
3. **Two blob filters.** Big blobs start a track on a real, near dash. Smaller blobs are accepted only to carry on the track to the thin far dashes in a bend. An optional dimmer threshold (`--s-far`) is limited to floor rows.
4. **Row-to-ground map (no BEV, no image warp).** For each image row, camera height `h` and tilt `p` give the forward distance and the pixels-per-metre, so a pixel column converts straight to a lateral distance in metres. Calibration: fx 607.6, cx 323.5, height 0.1565 m, tilt 0.4 degrees.
5. **Walk up the image.** Starting at the nearest valid row, the code follows the yellow run closest to the previous one. Dash gaps of up to `--gap` metres are bridged.
6. **Line fit.** A quadratic or linear fit of lateral position against distance, weighted toward near rows and smoothed over time. For a very short stub (a single dash or less) it uses a damped slope so one noisy dash cannot swing the aim.

### 4.2 Control (`command()`)
- **Pure pursuit** on a lookahead point on the fitted line: `w = -gain * v * 2 sin(alpha) / look`. Positive `w` is a left turn in ROS.
- **Bend detection from line heading.** When the line ahead leads to the right by more than `--bend-on` degrees, a bend factor ramps in (smoothed so it never flickers).
- **Speed reduction.** The rover slows in sharp corrections.
- **Outward shift.** In a bend the target is shifted toward the outer (left) side by `--bend-shift` plus the learned shift, so the inner corner stays off the white line.
- A **Stanley controller** (feed-forward curvature, heading error, cross-track error) is also implemented with `--controller stanley`. It was dropped: in simulation and on the rover it cut the inner corner.

### 4.3 Online Learner (`Learner` class, `--adapt`)
The rover learns while driving, with no fixed calibration run.
1. **Turn response.** It compares the turn rate it sent with the gyro it measured over a sliding window, and fits `gyro = gain x lowpass(command delayed by d)`. It picks the gyro axis itself. From this: yaw scale `= 1/gain` (clipped), and an "early-turn time" `T = delay + lag`.
2. **Lookahead from speed.** Lookahead is set to the blind-zone edge plus `speed x T`, so it follows the real response and the driving speed.
3. **Where the body really goes.** The line seen ahead is stored in a dead-reckoned frame (gyro yaw plus speed). When the body later reaches those points, the real cross-track error is known, which the camera could not see. In bends, the bend shift is nudged until that error is zero (capped by `--shift-max`).
4. **Body-frame aim (`--body-aim`).** In a bend, the controller steers on the remembered line a short way ahead of the *body* (wheelbase plus `speed x T`), not the camera view. The turn then begins when the body is at the bend.

### 4.4 Recovery and Safety
- **HOLD.** When the dash leaves view, keep the last turn (at least `--hold-w`) at 60% speed for up to `--hold` seconds.
- **SEARCH.** If still lost, turn in place toward the side where the line was last seen, for up to `--search` seconds. If it still isn't found, **STOP**.
- **Dry run by default.** Nothing is published without `--drive`.
- **Stale image guard.** If the newest frame is older than `--max-age`, the rover stops.
- **Ctrl-C and SIGTERM** send zero velocity for about 1.2 s so it really reaches the base.
- **Optional off-line stop** (`--max-cte`) for the Stanley mode.

---

## 5. What I Changed and Why

Each change targets one of the causes in section 3.

| Change | Flag(s) | Fixes |
|---|---|---|
| Camera offset compensation | `--target-offset 0.023` | Body, not camera, tracks the line |
| Body-frame aim in bends | `--body-aim` | Corner cutting and early turn |
| Online turn-response learner | `--adapt`, `--imu-topic /imu` | Base delivering only about 55% of commanded turns; hard-coded gains |
| Outward bend shift (capped) | `--bend-shift`, `--shift-max`, `--adapt-rate` | Body clipping the inner line |
| Hold, then search | `--hold`, `--search` | Line leaving the camera view in the blind zone |
| Speed-aware lookahead | via `--adapt` | Lookahead too short or long at different speeds |

**Why not BEV or a network:** The BEV pipeline in drives 11 to 17 lost the lane in the bend, which is exactly where it was needed. The direct row-to-ground map needs only the yellow pixels, runs in real time on the Pi, and each step can be read in the log.

---

## 6. Results

- The rover completes the **full lap** between the white lines at 0.10 m/s.
- On straights it holds within about **2 to 3 cm** of the centre line.
- Bends are taken with a firmer, earlier, body-aware turn instead of the old corner cutting.
- When the dash disappears, the rover recovers on its own.

### Latest Log: Recovery From an Off-Centre Start
The most recent drive (`--speed 0.10 --bend-shift 0.03 --adapt --body-aim`) started with the rover about 13 cm to the left of where it should be (`aim +13cm`, `alpha +13 deg`).

| Frames | Time | `aim` | Sent `w` |
|---|---|---|---|
| rx 32 (start) | 0 s | +13 cm | -0.27 |
| rx 64 | about 1.1 s | +6 cm | -0.08 |
| rx 100 | about 2.3 s | +2 cm | 0.00 |
| rx 120 to 190 | about 3 to 6 s | 0 to +1 cm | about +0.03 |

It steered smoothly back onto the line in about 2 s (about 0.25 m of travel) with no overshoot, then held within 1 cm. The line heading read about -5 degrees throughout the straight even with the aim at zero, which suggests a small camera yaw mounting offset (see Open Issues). This log was pasted truncated at rx 192, so it covers the start and the first straight only, not the bends.

### Full Run Log: Straights and Repeated Bend Events
A later run (about 6,500 frames, roughly 3.5 minutes, `--speed 0.10 --bend-shift 0.03 --adapt --body-aim`) covered long straights and several bends. The rover stayed between the white lines throughout.

**Straights.** After the start correction, `aim` held at +2 to +3 cm and the sent `w` stayed within about +/-0.01 for roughly 2,000 consecutive frames. Learned dynamics settled at gyro gain g about 0.55, delay d about 0.2 s, and w-scale about 1.8.

**Bends.** At every bend the dash leaves the camera view (blind zone), the log shows `HOLD`, and then either the line returns or the rover goes to `SEARCH`.

| Bend (frame) | Sent `w` during HOLD | Result |
|---|---|---|
| rx 834 | -0.32 (right) | Line back in about 0.3 s |
| rx 972, 1095, 1161 | -0.34 to -0.38 (right) | Line back in about 0.3 s |
| rx 1737 | **+0.42 (left, wrong way)** | HOLD timed out at 2.5 s, SEARCH turned right about 3 s |
| rx 4111 | **+0.43 (left)** | HOLD timed out, SEARCH about 3 s |
| rx 5175 | **+0.40 (left)** | HOLD timed out, SEARCH about 3 s |

Every HOLD that kept a right turn recovered within about half a second. Every HOLD that froze a left command ended in a SEARCH spin.

**Cause.** Just before the yellow disappears, the fitted line heading jumps from about 17 degrees to 35 to 40 degrees when a second dash enters the fit (the uneven-dash ripple). The controller then sends a left command (up to +0.74 at rx 5168) even though `aim` (+22 cm) calls for a right turn, and HOLD freezes that last command.

**Learner drift.** The learned shift `sh` climbed from 0 to +7.8 cm, mostly during HOLD frames when no line was visible. This run did not use `--shift-max 0.05 --adapt-rate 0.1`.

---

## 7. How to Run

### Dry Run First (publishes nothing)
From the rover, without `--drive`:

```bash
source ~/laneenv/bin/activate
python3 yellow_follow.py --adapt --body-aim --imu-topic /imu \
  --speed 0.10 --scale 1.0 --target-offset 0.023 \
  --bend-shift 0.08 --shift-max 0.05 --adapt-rate 0.1 \
  --tilt 0.4 --dmin 0.42 --dmax 1.2 --gap 0.5 \
  --save-dir ~/drives/dbg_$(date +%m%d_%H%M%S) --save-every 15
```

The code's built-in defaults (`--tilt 21.5`, `--target-offset 0.065`, `--dmin 0.18`, `--scale 0.5`) are from an earlier setup. Always pass the values above.

### Drive
Add `--drive` only after a clean dry run.

### Safety Notes
- Never run `--drive` and teleop together, because that means two `/cmd_vel` publishers.
- Keep a hand near the power switch. In one earlier 0.10 m/s run, Ctrl-C did not stop the rover and it hit the wall. Test that Ctrl-C stops the wheels with the rover lifted before driving.
- Start with the **body** (not the camera) centred on the yellow line, parallel to it, about 20 cm before bend 1.

---

## 8. Tuning Guide

| Symptom | Try |
|---|---|
| Body touches the **right (inner)** line at a bend | Raise `--bend-shift` in steps (0.03, 0.05, 0.08, 0.10) |
| Body touches the **left (outer)** line on a bend exit | Lower `--bend-shift` or `--shift-max` |
| Slowly increasing drift in bends over a lap | `--shift-max 0.05 --adapt-rate 0.1` |
| Touches a line on straights | Check the start position and `--target-offset` or `--yaw-bias` |
| Too many pauses at bends | Shorten `--hold` and `--search` |

---

## 9. Open Issues

- **Inner-line brushing at the sharpest bend.** Raising `--bend-shift` (0.03, then 0.05, then 0.08) reduces it, but has not removed it.
- **Pauses at bends.** Where the dash leaves the view, the rover holds and sometimes searches. In the full run, every SEARCH spin followed a HOLD that froze a wrong-way (left) command caused by the line-heading jump (see Results). *Planned:* during HOLD, turn right whenever the last `aim` was above +10 cm (clockwise lap), and steer through the blind zone along the remembered line. *Quick test without code:* `--hold 0.5 --search-w 0.3`.
- **Learner drift.** The learned shift climbed to +7.8 cm during HOLD and SEARCH in the full run. *Planned:* freeze learner updates while the line is not tracked.
- **Uneven dash spacing** gives a noisier line fit at bends.
- **Clockwise only.** Anticlockwise (left bends) is untested.
- **Short gyro calibration.** Gyro bias is measured over only about 1 second at start.
- **Constant heading offset.** The fitted line heading reads about -5 degrees on a straight while centred. Probably a camera yaw mounting error, to be measured and set with `--yaw-bias`.
- **Camera forward offset** (`--cam-fwd`) is not yet measured.

---

## 10. Repository Layout

```
yellow_lane_follow/
  README.md
  yellow_follow.py     Controller (ROS 2 node, live camera frames)
  logs/                Trimmed drive-log excerpts used as evidence
  figures/             Overlay frames and diagrams
  docs/                Calibration notes (intrinsics, tilt, camera offset)
```

*Raw bags, lab photos and model weights are not stored here, because the repository is public.*
