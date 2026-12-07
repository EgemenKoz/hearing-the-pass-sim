# Camera tracking (T8): one fixed phone camera

This is the offline measurement of the participant's path, which is where the primary measure B1
comes from. It needs no ROS and runs on the analysis laptop (Windows or Linux).

```
video/P003_block1.mp4 --calibrate.py--> P003_block1_calibration.json   (homography, error in cm)
                      --track_video.py--> P003_block1_person_track.csv (t_video, x, y, confidence)
data/P003/events.csv  --sync.py-------> data/P003/person_track_log.csv (t_ros, x, y, confidence)
```

Install:

- `pip install opencv-python numpy scipy pyyaml`
- `pip install mediapipe` (needed only for `track_video.py`)
- ffmpeg with ffprobe on PATH, for `sync.py --video` (Windows: `winget install ffmpeg`; Ubuntu:
  `sudo apt install ffmpeg`).

Coordinates are in the corridor frame (`docs/INTERFACES.md` §1):

- x runs along the walking direction, with x = 0 at the start line and x = 5 at the goal line.
- y runs across the corridor: y = 0 on the centre line, +y is the participant's left, and the
  walls are at y = ±0.875 m.

## 1. Placing the phone (once per session, then do not touch it)

- **Fixed tripod at the goal end, looking back down the corridor** towards the start line.
- **Lens about 2 m high.** Higher gives less occlusion between the robot and the participant's
  feet.
- **Keep it clear of the robot.** The robot centre stops at `robot.stop_x` (6.8 m), so its front
  edge reaches 7.15 m. Put the tripod at least 0.25 m beyond that: at the corridor end
  (x ≈ 7.4 m), or in an end corner.
- **Framing.** The whole 5 m section must be visible: the start line, the goal line and both
  wall bases along the full length. Check that feet on the goal line are still inside the image.
- **Landscape, 1080p, ≥ 30 fps** (60 fps is better). Use the **1× main lens**, not 0.5×
  ultra-wide.
- **Turn off video stabilisation, HDR video, auto-framing and "action mode".** Stabilisation
  warps every frame differently, which breaks a fixed homography.
- **Lock exposure and focus** (long-press on the floor in the middle of the section).
- **Airplane mode and Do-Not-Disturb, charger connected, enough storage.**
- **Measure the lens position** in the corridor frame (x, y, height z) with a tape measure.
  Calibration stores it with `--camera-xyz`, and tracking uses it to correct for the height of
  the ankles and hips above the floor. Without it, x is biased by up to about 0.2 m near the
  start line; lateral y is affected much less.
- **During walks only the participant is in view.** E3 stands beside or behind the camera.
  MediaPipe follows people, so a second person in view can be tracked instead.
- **Record one continuous file per block.** Start recording before the block's sync chime, and
  never pause.

If the tripod is moved or bumped, recalibrate. The tape stays on the floor, so a few seconds of
empty corridor at the start of each block video are enough.

## 2. Floor tape and calibration

The tape is defined in `config/experiment.yaml`:

- cross lines every `corridor.tape_step_x` (1 m) from x = 0 to 5;
- lateral ticks every `corridor.tape_step_y` (0.5 m): y = −0.5, 0, +0.5;
- the wall bases at y = ±0.875.

Mark the centre line by measuring from both walls. Put each tape mark within ±0.5 cm.

Seen from the camera, which looks back towards the start, +y (the participant's left) is on the
**right** of the image, and the start line (x = 0) is the farthest cross line.

Run the calibration:

```
python tracking/calibrate.py --video video/P003_block1.mp4 --frame-time 2 --camera-xyz 7.4 0 2.0
```

- The program asks for each point in turn (*"click x=3.00 y=+0.50"*). Left-click its centre; a 4×
  magnifier follows the mouse.
- Keys: `s` skips a point you cannot see, `u` undoes the last point, `Enter` finishes,
  `Esc` aborts.
- `--free` lets you click any point and then type its "x y" in the terminal.
- `--points-csv pts.csv` (columns `u,v,x,y`) runs without a GUI, for example to repeat a
  calibration exactly.
- `--ransac` drops a mis-click.

The program prints the per-point error, the RMS error and the **leave-one-out** error in cm. The
leave-one-out error refits without each point, so it estimates the error where you did not
click. It writes:

- `<video>_calibration.json` (`H_image_to_corridor`, raw clicked pixels, image size, errors,
  camera position);
- `<video>_calibration_points.csv`;
- `<video>_calibration.png` with the re-projected tape grid. Keep this file with the data.

Target: RMS and leave-one-out RMS **≤ 2 cm**. If they are larger, check the clicks and the tape
coordinates first.

**Lens undistortion** is needed only if errors stay above ~2 cm with a clear pattern (points at
the image edges much worse than in the centre), or if a wide lens had to be used. Film a printed
checkerboard with the same phone, lens, resolution and zoom, moving it over the whole image at
different angles. Then run:

```
python tracking/calibrate.py --checkerboard board.mp4 --board 9x6 --square 0.025 --out cam.json
python tracking/calibrate.py --video V.mp4 --intrinsics cam.json --camera-xyz 7.4 0 2.0
```

`--board` is the number of inner corners. The clicks and the tracked pixels are then undistorted
in the same way.

## 3. Tracking

```
python tracking/track_video.py --video video/P003_block1.mp4 --calib video/P003_block1_calibration.json
```

**Per frame:**

1. MediaPipe Pose runs on the CPU.
2. The ground point is the ankle midpoint (both ankles with visibility ≥ `--min-vis` 0.5),
   corrected for the ankle height (`--ankle-height` 0.08 m) when the camera position is known.
3. If the ankles are hidden, the hips are used instead:
   - `geometric` (with a camera position): the hip point is projected to the floor and corrected
     for `--hip-height` 0.9 m;
   - `image` (without one): hip + learnt leg/torso ratio × (hip − shoulder).

   Hip points get half the confidence.
4. The point is mapped through the homography.
5. Points outside the walls (± `--outside-margin` 0.10 m) and jumps faster than `--max-speed`
   3 m/s are rejected.

**Smoothing:** a Savitzky–Golay filter over ±0.25 s (`--window` 0.5, `--polyorder` 2). It works
in time, so variable phone frame rates are handled correctly. It is never applied across gaps
longer than `--max-gap` 0.3 s.

**Video time** comes from the container timestamps, never from frame number / fps (phones record
with a variable frame rate). The program stops if the timestamps are not strictly increasing; use
`--timestamps ffprobe` in that case.

**Outputs:**

- `*_person_track.csv`: `t_video, x, y, confidence`, one row per frame. When there is no valid
  position, x and y are empty and confidence is 0, so tracking loss stays visible.
- `*_person_track_raw.csv`: source, pixel, unsmoothed x/y and status per frame.
- `*_person_track.json`: parameters, mediapipe version, counts, and the frame-rate statistics.

`--overlay check.mp4` draws the ground point on the video, for spot checks.

Newer mediapipe versions without `mp.solutions` need the Pose Landmarker model file:
`--model pose_landmarker_full.task`.

## 4. Checking the accuracy (before the pilot, and after any camera change)

1. Record a short clip with the session camera setup.
2. A team member stands still, ankles centred over a tape mark, for 5 s at each of at least
   9 marks, for example x ∈ {1, 3, 5} × y ∈ {−0.5, 0, +0.5}. Add 2–3 points at y = ±0.5 near the
   start line, where the image is coarsest.
3. Note the video time window of each stand in `marks.csv`:

   ```
   t_start,t_end,x,y
   3.0,7.0,1.0,-0.5
   ...
   ```

4. Track the clip, then run the check:

   ```
   python tracking/track_video.py --video accuracy.mp4 --calib accuracy_calibration.json --check-marks marks.csv
   # or on an existing track:
   python tracking/track_video.py --track-csv accuracy_person_track.csv --check-marks marks.csv
   ```

It prints the error per mark, the RMS error laterally (y) and along the corridor (x), and the
mean lateral bias. It also writes `*_accuracy.json`. Report these numbers in the paper.

Suggested acceptance (the team decides):

- lateral RMS ≤ 3 cm;
- |mean lateral bias| ≤ 2 cm;
- along-x RMS ≤ 10 cm.

B1 is a lateral difference within one walk, so a constant bias cancels in it; the scale error and
the noise do not.

## 5. Synchronising video and log

The tripod video's sound track contains:

- the **sync chime** at the start of each block (`sync_chime` event, played by the session
  runner; E1 claps in front of the camera right after it);
- the **chime before every message** (`chime_onset` event of each robot trial).

`sync.py` detects the onsets with a matched filter against the WAVs listed in
`stimuli/manifest.yaml`, matches them to the logged events, and fits `t_ros = t_video + offset`:

```
python tracking/sync.py --events data/P003/events.csv \
    --video video/P003_block1.mp4 --track video/P003_block1_person_track.csv \
    --video video/P003_block2.mp4 --track video/P003_block2_person_track.csv \
    --video video/P003_block3.mp4 --track video/P003_block3_person_track.csv
```

Read the printed result for each video:

- the number of matched anchors (at least 2 are needed; a block normally gives about 9);
- the residual RMS. It should be ≤ ~10 ms; the program warns above 30 ms.

Everything is written to `person_track_log.sync.json`, including every matched pair.

`--fit-drift` also fits the clock-rate difference. This only matters for recordings longer than
about 10 min.

**Fallbacks:**

- **Manual offset.** Find the clap frame or the sync-chime sound in the video (video time T),
  then run `--manual-video-time T --manual-event sync_chime --manual-event-index k`, or pass
  `--offset <t_ros − t_video>` directly.
- **No ffprobe.** It is assumed that the audio and video streams start together, and a warning
  is recorded. Check this on the clap: the frame where the hands meet should agree with the clap
  sound to within one frame.

Rules:

- Chimes logged with `played: false` are ignored.
- Synthetic sessions (`SYNTHETIC_P###`) get `SYNTHETIC_person_track_log.csv`.

**Timing error budget:**

| Source | Size |
|---|---|
| Video frame period | 33 ms (17 ms at 60 fps) |
| Sound travel, robot to phone | ~3 ms per m (≤ 30 ms) |
| Sound travel, robot to participant | ~6 ms |
| aplay start-up latency | cancels in t0 (see below) |
| Phone clock drift | parts per million |

The aplay start-up latency cancels because `chime_onset` and `message_onset` are both stamped
when the process starts and play through the same path. The sync is aligned to the logged chime
times, so the logged t0 falls on the audible end of the direction word.

At a lateral speed of 0.3 m/s, a 30 ms error moves B1 by about 1 cm.

## 6. Tests

`python -m pytest -q tests/test_tracking.py` covers:

- the homography on a synthetic camera (error < 1 cm with 0.5 px click noise);
- the mapping round trip, RANSAC, and the height correction;
- the ground point and its fallbacks;
- smoothing, including variable frame rate, gaps, and equality with scipy's Savitzky–Golay;
- onset detection at a known delay;
- offset matching with missed and false detections;
- the CSV / JSON formats, and both `sync.py` modes end to end.

The tests need neither mediapipe nor ffmpeg.
