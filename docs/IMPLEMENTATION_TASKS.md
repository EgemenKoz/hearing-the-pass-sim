# Implementation tasks for the coding agent

> **Status 2026-12-08.** T1–T9 are implemented (code + ROS-free tests: `python -m pytest -q`,
> 637 passed, 1 xfailed; cross-module review fixes: `docs/sections/FINAL-FIX.md`). Nothing has been run in ROS / Gazebo or on the robot yet (open items:
> `TODO.md`). Per-module documentation: `docs/reference/<ID>.md`; robot day: `docs/ROBOT_SETUP.md`.
> The spec below is kept as written; where the implementation differs, the status line under each
> task says what and why. The default parameters at the end are superseded by
> `config/experiment.yaml` (real setup, protocol v8).

Read `docs/EXPERIMENT_PROTOCOL.md` first. This file lists what to build so that the same code can (a) rehearse and test the experiment in Gazebo and (b) run the real pilot with MOBOROBO.

## Ground rules

- Keep everything that already works: `make_corridor.py`, `run.sh`, `corridor.launch`, `cmd_vel_limiter.py`, `human_body_follower.py`, `approach_human.py`, the actor-based person. Add new modes; do not break the existing ones.
- Stack: ROS Noetic, Gazebo 11, Python 3 (rospy). Analysis and feasibility code must not need ROS (plain Python with numpy, pandas, matplotlib; scipy optional).
- One code path for sim and robot. Anything sim-only (ground truth, reset, kinematic person) sits behind a `--sim` flag or a separate node.
- Never generate data that could be mistaken for real results. Every synthetic output (sim runs, demo reports) carries `SYNTHETIC` in the file name and in the figure titles.
- Do not invent audio recordings. Provide a manifest and placeholder beeps; the team records the real messages.
- Each task ends with a short section in `README.md` and, where it makes sense, tests under `tests/` that run with `pytest` without ROS.
- Parameters live in one file, `config/experiment.yaml` (create it), not scattered as constants.

## Suggested order

T1 → T2 → T3 → T4 → T5 → T6 → T7 → T8 → T9. T1, T2 and T7 do not need Gazebo and can be done first.

---

### T1. Feasibility sweep (`scripts/feasibility_sweep.py`, no ROS)

**Status: done** (`tests/test_feasibility.py`, 13 tests; acceptance values reproduced: v_h 1.0 →
10.45 s / person x 13.45 m, v_h 1.2 → 17.42 s). Differs: two grids, `--grid task` (this spec) and
`--grid real` (the 1.75 m corridor, robot 0.45 m, person r 0.275, all from the config); the
footprint and corridor come from the config instead of 0.47 m / 0.25 m. The kinematic person does
not react, so a controller-faithful sweep was added in T9 (`scripts/controller_sweep.py`). Result
for the real corridor: no feasible row (protocol §3).

Kinematic model: person walks at constant `v_h` along the centre line; robot starts at rest at x = 0 when the person is `h0` ahead, accelerates at `acc_v` to `v_robot` (≤ 1.5), shifts laterally to `±offset` with a smooth profile (parameters below), message triggered at along-corridor gap `trigger_gap`, pass complete when the robot centre is `ahead_margin` ahead of the person centre.

- Grid: `v_h` ∈ {0.7 … 1.4 step 0.1}, `v_robot` ∈ {1.2, 1.35, 1.5}, `trigger_gap` ∈ {1.5, 2.0, 2.5, 3.0}, `offset` ∈ {0.8, 0.95, 1.1}, corridor width ∈ {2.0, 2.7, 3.2}, `h0` ∈ {2, 3, 4}.
- Output CSV + markdown table: time and person x at pass completion, required corridor length, message-to-pass time, minimum person–robot clearance (edge to edge, robot 0.70 × 0.47 m, person radius 0.25 m), robot–wall clearance, and a feasible yes/no column for a given corridor length.
- Acceptance: with `h0`=3, `acc_v`=1.0, `v_robot`=1.5, `trigger_gap`=2.0, `ahead_margin`=1.1, `v_h`=1.0 gives pass completion ≈ 10.4 s and person x ≈ 13.4 m (±0.2); `v_h`=1.2 gives ≈ 17.4 s. Test in `tests/test_feasibility.py`.

### T2. Trial schedule generator (`scripts/make_schedule.py`, no ROS)

**Status: done** (`tests/test_schedule.py`, 41 tests, IDs 1–100). As specified; also
`--synthetic` (writes `SYNTHETIC_schedule_P###.*`) and checks that the scripts are executable in
the git index.

- Input: participant ID (int), optional `--seed` (default = ID), output folder.
- 30 walks = 3 blocks × (8 robot + 2 catch). Over the session each of the 6 message × side cells appears exactly 4 times. Within each block every message appears 2 or 3 times and both sides appear 4 times.
- Constraints: no message more than 2 times in a row, no side more than 3 times in a row, catch trials not first in a block and not back to back. Use constrained random search with the seed.
- Also assign a digit code (4 or 5 digits, no repeated digit runs) to each walk.
- Output `schedule_P###.csv` (block, trial, type robot/catch, message P/I/A, side L/R, stimulus_id, code) and the same as JSON.
- Acceptance: tests check counts and constraints for IDs 1–100 and that the same ID gives the same schedule.

### T3. Stimuli manifest and checks (`stimuli/`, `scripts/stimuli_check.py`)

**Status: done, real recordings pending** (`tests/test_stimuli.py`, 46 tests). The six
`PLACEHOLDER_*.wav` files and placeholder `word_end_s` values are in use; `stimuli_check.py
--strict` fails until the team records the messages and measures `word_end_s`
(`stimuli/README.md`). Added: `word_end_status`, a sync chime for video alignment.

- `stimuli/manifest.yaml`: one entry per stimulus: `id` (e.g. `I_R`), `message` (P/I/A), `side` (L/R/none), `text`, `file` (WAV, mono, 44.1 or 48 kHz), `chime_file`, `chime_to_message_s`, `word_end_s` (time from message onset to the end of the direction word, entered by the team; for P use the end of the utterance).
- Ship placeholder WAVs (sine beeps of plausible length) clearly named `PLACEHOLDER_*.wav`, so the pipeline runs before the real recordings exist.
- `stimuli_check.py`: verifies files exist, reads durations, checks `word_end_s` < duration, reports peak level, and warns about any placeholder still in use.

### T4. Pass controller (`scripts/pass_controller.py`, sim and robot)

**Status: logic done and unit-tested; not yet run in Gazebo or on the robot**
(`tests/test_trial_logic.py` 115 tests, `tests/test_audio.py` 18). Differs from the spec:
`sound_play` raises a clear error (not on the Orin); the shift starts a fixed delay after the
trigger computed over the whole stimulus set, so the path is identical for P/I/A; no trigger once
the person is past `trigger.max_person_x` (≤ `goal_x`, outcome `no_trigger`); extra outcomes
`incomplete` and `no_trigger`; Wizard-of-Oz `trigger.mode: manual` (`/hri/manual_trigger`);
joystick abort; per-trial overrides of the safety envelope are refused; base_link person
estimates are transformed with the pose at their stamp; `~person_source none` for a manual-only
fallback. The Gazebo acceptance (10/10 runs per side, spread < 5 cm) is still open. With the
shipped config no pass completes (protocol §3; one test is `xfail` for this reason).

A ROS node that runs one trial when called by the session runner (T6). Parameters come from `config/experiment.yaml` plus per-trial overrides (side, stimulus, catch).

States: `IDLE → WAIT_PERSON → APPROACH → MESSAGE → PASS → CLEAR → STOP`, plus `SAFETY_STOP` and `ABORT`.

- `WAIT_PERSON`: wait until the person crosses `start_trigger_x` (default 1.0 m).
- `APPROACH`: drive along the centre line at `v_robot`. The motion is a pre-defined path (x–y profile), not a reactive planner; the only inputs from the person are the start trigger and the message trigger.
- `MESSAGE`: when the along-corridor gap reaches `trigger_gap`, play the chime then the message. Log `chime_onset`, `message_onset` and `t0 = message_onset + word_end_s`.
- `PASS`: start the lateral shift to `y = ±offset` at `shift_start` (default: at message end), smooth (e.g. minimum-jerk over `shift_duration`), keep `v_robot`, stay at the offset until the robot is `ahead_margin` ahead of the person, then return to the centre line (`CLEAR`) and stop at `stop_x`.
- Catch trial: the robot stays still; log the person crossing the same marks.
- Safety layer (always on): stop if the person position is inside a protected rectangle around the robot (front 0.8 m, sides 0.35 m, configurable), or if the person estimate is older than 0.3 s. Log `safety_stop` with the reason. The hardware e-stop stays independent of this code.
- Person position source (`~person_source`): `sim_script` (trajectory from `/corridor/human`, as in `approach_human.py`), `sim_model` (kinematic person, T5, from `/gazebo/model_states`), or `topic` (`/person_pose`, geometry_msgs/PointStamped in the corridor frame, filled by the real tracker or a LiDAR leg detector).
- Robot pose source: ground truth in sim, `odom` + corridor-frame offset on the robot.
- Audio: `~audio_mode` = `log` (sim default, events only), `aplay` (play WAV with a subprocess and timestamp the start), or `sound_play`.
- Events go to `/hri/events` (std_msgs/String with JSON) and to the trial log.
- Acceptance in Gazebo with the default corridor and a walking actor at 0.9 m/s: the message triggers within ±15 cm of `trigger_gap` in 10/10 runs per side; the robot path's lateral spread is < 5 cm; no safety stop; the left/right paths are mirror images.

### T5. Kinematic, reactive person for simulation (`--human kinematic`)

**Status: done in code; not yet run in ROS / Gazebo** (`tests/test_person_sim.py`, 41 tests;
the logic is in the ROS-free `hearing_pass.person_sim`). The person stops at `goal_x`; the
response values are labelled SIM-ONLY in the config. `make_corridor.py --from-config` generates
the world and `worlds/experiment_from_config.launch`; the fallback defaults in
`launch/experiment_sim.launch` are checked against the config by a test and at run time.

The actor cannot react, so add a second person mode for rehearsal and pipeline testing.

- `make_corridor.py --human kinematic`: spawn a person model (collision cylinder + simple visual, e.g. a capsule) with no actor script.
- `scripts/person_model.py`: moves it with `/gazebo/set_model_state` at 50 Hz. Walks at `v_h` (+ small noise). On `message_onset` events, after a latency (default 0.5 s, sd 0.15) it makes a lateral shift whose direction and size come from a per-condition config (e.g. `I: toward the side opposite the robot, mean 0.25 m`; `A: as instructed, mean 0.35 m`; `P: random side, mean 0.10 m`; plus a configurable probability of a wrong-side shift and of slowing down). Also publishes its pose on `/person_pose`.
- These values are illustrative assumptions for testing only. Label them as such in the config and the README.
- Acceptance: the safety layer triggers when the person model is configured to step into the robot's path.

### T6. Session runner (`scripts/run_session.py`)

**Status: done; tested with a fake rospy, not yet run against ROS** (`tests/test_session.py`,
44 tests). Differs: the runner reads the controller's launch parameters (one effective config,
audio device for the sync chime, trigger mode); a robot session refuses to start if the sync chime
cannot be played (`--no-sync` overrides); Wizard-of-Oz keys `t`/space; `a`/Ctrl+C abort. The
unattended 30-walk `--sim --human kinematic` acceptance in Gazebo is still open; the ROS-free
offline equivalent (T9) runs.

- Loads `schedule_P###.csv`, the config and the manifest. `--sim` mode: before each trial call `/gazebo/reset_simulation`, configure the person (actor speed cannot change at runtime; with `kinematic` set `v_h` per trial), run the pass controller, wait for the end. Robot mode: wait for E2 to press Enter before each trial, show the digit code on screen for 3 s.
- After each walk in robot mode, prompt for: code correct (y/n), comfort (1–7), side answer (R/L/N), valid (y/n), note. In sim mode, fill these with `NA`.
- Writes `data/P###/session.json`, `trial_##.csv` (t, robot x/y/yaw/v, person x/y, state), `events.csv` and `responses.csv`, matching the protocol §9.
- Can resume an interrupted session from the next trial; repeats of invalid trials are appended and flagged.
- Acceptance: a full 30-walk session runs unattended in sim (`--sim --human kinematic`) and produces all files.

### T7. Analysis (`analysis/compute_measures.py`, no ROS)

**Status: done** (`tests/test_measures.py`, 32 tests). Differs: default `--exclusion-policy
measurement` (B1 whenever t0 exists and the track covers the window, whatever the pass outcome),
because in the 1.75 m corridor the pass outcome depends on the response; the old rule is
`--exclusion-policy valid_flag` and is shown as a sensitivity table. Placeholder-stimulus walks are
excluded in real sessions and flagged in synthetic ones. `--main-study` needs `statsmodels`
(not installed here; not run).

From a session folder (or many), compute per robot trial:

- B1: lateral position at `t0 + 1.5 s` minus at `t0`, signed so positive = away from the robot's pass side. The window (1.0 / 1.5 / 2.0 s) is a parameter.
- B2: direction of the first lateral movement ≥ X cm (default 10) and a wrong-side flag.
- B3: entry into the robot's planned lane (|y − robot lane y| < lane half-width) and safety stops.
- B4: minimum edge-to-edge distance robot–person.
- B5: largest speed drop (%) vs the participant's baseline speed within 3 s after `t0`; stop = speed < 0.2 m/s for ≥ 0.5 s.
- B6: reaction time = first time after `t0` that lateral speed exceeds a threshold (default 0.1 m/s).
- From catch trials: SD of lateral deviation at the same along-corridor position (measurement-noise baseline).

Outputs: `measures_trials.csv`, `measures_participant_message.csv`, a pilot summary `pilot_summary.md` with per-message means and 95 % bootstrap CIs, a per-person Intent − Action difference plot, and the pilot success table (tracking loss, trigger timing error from logs, side-answer accuracy, code recall, session duration). No p-values in pilot mode. Optional main-study mode: linear mixed model via `statsmodels` (B1 ~ message + side + trial_order + (1|participant)).

Acceptance: `tests/test_measures.py` builds synthetic trajectories with known shifts and latencies and checks B1, B2, B4, B6 to within 1 cm / 0.05 s.

### T8. Camera tracking for the real study (`tracking/`, no ROS)

**Status: done; not yet run on a real video** (`tests/test_tracking.py`, 40 tests, homography
error < 1 cm on synthetic points). One fixed phone camera (team decision). `track_video.py` needs
`mediapipe` and `sync.py` needs `ffmpeg`, neither installed on this laptop; see
`tracking/README.md` for the accuracy check on tape marks.

- `calibrate.py`: the user clicks the floor tape intersections (known corridor coordinates) on a frame of the tripod video; compute and save a homography (image → corridor x, y), report reprojection error in cm.
- `track_video.py`: run MediaPipe Pose (CPU) on the video; take the midpoint of the ankles (fallback: hips projected to the floor) as the ground position; map with the homography; smooth (e.g. Savitzky–Golay or a 1D Kalman); write `person_track.csv` (video time, x, y, confidence).
- `sync.py`: align video time to the event log using the sync chime (audio onset detection) or a manually entered offset; output the track in log time so T7 can use it.
- Acceptance: unit test of the homography on synthetic points (error < 1 cm); a README note on how to check accuracy with a person standing on known tape marks.

### T9. Documentation and demo

**Status: done** (`tests/test_integration_t9.py`, 25 tests). `README.md` ("Running the
experiment"), `docs/ROBOT_SETUP.md`, `docs/reference/*.md`, protocol v8, `Makefile`,
`scripts/demo_synthetic.sh` (`gazebo` mode needs ROS Noetic + Gazebo 11 and has not been run;
`offline` mode runs without ROS via `scripts/demo_offline_session.py`, the controller logic +
ideal robot + SIM-ONLY person) and `scripts/controller_sweep.py`. Every config key has a comment
(checked by a test).

- README section "Running the experiment" (sim rehearsal, real session, analysis) and a `Makefile` or `scripts/demo_synthetic.sh` that runs: schedule → 30-walk sim session with the kinematic person → analysis → `SYNTHETIC_pilot_summary.md` with figures.
- Document every config parameter in `config/experiment.yaml` with comments.

## Default parameters (`config/experiment.yaml`)

```yaml
corridor: {width: 2.7, length: 14.0, behind: 3.0}
robot: {v_robot: 1.5, acc_v: 1.0, offset: 0.95, shift_duration: 1.5, ahead_margin: 1.1, stop_x: 13.0}
trigger: {start_trigger_x: 1.0, trigger_gap: 2.0, shift_start: message_end}
safety: {front: 0.8, side: 0.35, max_person_age_s: 0.3}
person_sim: {v_h: 0.9, v_h_sd: 0.05}   # illustrative values for simulation only
analysis: {b1_window_s: 1.5, b2_threshold_m: 0.10, rt_speed_threshold: 0.1}
```

These defaults follow the feasibility estimate in the protocol (§3). Update them after T1 and the dry run.
