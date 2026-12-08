# FINAL-FIX: cross-module review fixes (2026-12-08)

Fifteen findings from the final review (safety and contract checks), each verified against
the code before it was changed. Tests: `tests/test_final_fix.py`, plus updated scenarios in
`tests/test_trial_logic.py`, `tests/test_lib_kinematic.py` and `tests/test_lidar_node.py`.
Every number below comes from a model or a test scenario (MODEL ESTIMATE). None of it is data.

## What changed

| # | finding | verified | change |
|---|---|---|---|
| 1 | LiDAR wall pose fused with no latency compensation; yaw search ±20° | yes | `/hri/wall_pose` is now a std_msgs/String JSON message carrying the scan stamp (`io_formats.wall_pose_json` / `parse_wall_pose`). `pass_controller.on_wall` computes the correction as `wall_gain × (fit − pose at the stamp)` from the pose history and then shifts the history by the same amount (`OdomPoseTracker.fuse_wall(..., ref_pose)`, `PoseHistory.shift`). A `wall_margin` safety stop turns the heading back towards yaw 0 while it brakes. The tracker's `wall_yaw_search` is the largest heading on the path + 10°, at least 20° (35° with the shipped config). |
| 2 | No check that wall fixes arrive | yes | New key `robot_pose.wall_fix_timeout_s` (1.0). With odometry pose and `wall_correction`, a robot trial is refused when no wall fix arrived in the last 1 s, and the robot safety-stops with the new reason `pose_unverified` when no fix arrives for 1 s while it moves. `trial_end.wall_fixes` reports `{n, last_correction, max_abs_dy, max_abs_dyaw}`. The robot launch now runs the tracker for every `person_source`, because the tracker also provides the wall fit. |
| 3 | Message fired at a participant who had already finished the walk | yes | `trigger.max_person_x` 4.4 (= goal_x − person.radius − 0.3). New stopped-person halt `trigger.stopped_halt_x` 4.0 / `stopped_speed` 0.2 / `stopped_s` 1.0: before the trigger, a participant who has stopped at or after 4.0 m ends the approach with outcome `no_trigger` and no message. |
| 4 | Per-trial overrides could move the start / stop point | yes | `PROTECTED_KEYS` now also covers `robot.start_x/start_y/dec_v/acc_v/offset/max_w/shift_duration/return_duration/actuation_lag_s`. The rules are in `trial_logic.trial_config`. |
| 5 | Pass path needs more turn rate than the robot has | yes | `shift_duration` and `return_duration` 1.5 → 2.5 s. `validate` now simulates the controller's own follower (`trial_logic.follower_wall_clearance`: `track_turn_rate`, turn rate clipped to `max_w`, first-order lag `robot.actuation_lag_s`, new key, MEASURE, 0.2 s). It raises an error below the controller's wall stop threshold (`0.5 × wall_margin_min`) and a warning below `wall_margin_min`. Shipped config: 0.106 m with no lag, 0.078 m with a 0.2 s lag (warning). |
| 6 | No trial can complete with the shipped parameters (critical) | yes | **Not changed: this is a TEAM DECISION** that needs the measured robot speed (config and protocol §3.6). Protocol §3.5 has the controller sweep re-run with the new config. The shipped config still gives no `C` at any speed. With `trigger.shift_start=trigger` and `trigger_gap=2.5`, the 0.8 m/s robot completes I and A passes for walkers ≤ 0.5 m/s. |
| 7 | End-of-corridor margin used up by unaccounted tolerances | yes | `~start_check_tol` 0.3 → 0.15. `~odom_timeout_s` 0.5 → 0.25. `~brake_lookahead_s` now defaults to `robot.actuation_lag_s` (it was 0). Between trials (controller IDLE) the tracker drops its track before every scan (`PersonTracker.process(..., reacquire=True)`), so the placement check sees a fresh acquisition. |
| 8 | Track could switch to a static object or a second person | yes | `select_person` gives no update (the track coasts, nothing is published, and the controller stops on a stale or lost person) when two candidates in the gate are within `ambiguity_margin` (0.2 m) of each other, or when the best candidate is more than `max_jump_away` (0.35 m) farther from the robot than predicted. `process()` reports `track_reject`. |
| 9 | Runner's pre-flight check differed from the controller's refusal rules | yes | `session.resolve_controller_settings` calls `trial_config` with the controller's base config (its file + launch `set`) and its `allow_safety_overrides` param. A `--set` value that the controller would refuse now stops the session before the first walk. The `check_speed_limit` hint now points to the controller launch. |
| 10 | Event vocabulary drifted from the contract | yes | `audio_error`, `pose_lost`, `pose_unverified` and `controller_error` were added to INTERFACES §3.1 and to `conventions.py`. `no_trigger` was removed from the abort reasons and documented as an outcome only. |
| 11 | `/hri/abort` reason text was thrown away | yes | `trial_logic.external_abort`: the text `timeout` (the runner's trial timeout) becomes abort reason `timeout` with outcome `timeout` and normal braking. Any other text becomes `operator` with the text as `detail`. |
| 12 | Doc pointer to `docs/reference/ROBOT.md` (does not exist) | yes | The pointer now goes to `docs/ROBOT_SETUP.md` in the launch file, `robot_session.sh` and `deploy_to_orin.ps1`. |
| 13 | Speaker check can play on a different device than the controller | yes | ROBOT_SETUP §1.5 recommends the config key. If the launch argument is used, run the check as `AUDIO_DEVICE=<dev> RS sound`. |
| 14 | Wizard-of-Oz catch walks only end on a key press | yes | `session.manual_key_hint`: for catch walks the runner prints "t / space = END this CATCH walk". This is documented in ROBOT_SETUP §2 and protocol §5. |
| 15 | aplay device `default` accepted in robot mode | yes | `session.audio_device_problems`: `run_session.py` (robot mode) refuses the controller device `default` unless `--allow-default-device`. The flag is recorded in session.json, including on resumes. |

## How to run

Nothing new to start. The changed defaults are in `config/experiment.yaml`:

- `robot.shift_duration` / `return_duration` 2.5
- `robot.actuation_lag_s` 0.2
- `trigger.max_person_x` 4.4
- `trigger.stopped_halt_x` / `stopped_speed` / `stopped_s`
- `robot_pose.wall_fix_timeout_s` 1.0

New runner flag: `--allow-default-device`. On the robot, `RS launch` starts the tracker as
before. Without a working LiDAR, use `tracker:=false` with
`set:="robot_pose.wall_correction=false ..."` (ROBOT_SETUP §2).

## Outputs

- `trial_end.wall_fixes` (odometry pose with wall correction).
- `trial_start.params.controller.wall_fix_timeout_s` and `trial_start.params.stopped_halt`.
- New reasons: `safety_stop` `pose_unverified`, `abort` `timeout` from the runner.
- Tracker result: `track_reject` (`ambiguous` / `jump_away`).
- session.json: `allow_default_device`.

## Tests

`python -m pytest -q` gives 637 passed and 1 xfailed (before this task: 599 passed, 1 xfailed).
`tests/test_final_fix.py` (38 tests) covers:

- protected keys, `trial_config`, and the runner's pre-flight check against the controller;
- the abort reason mapping, and the runner timeout giving outcome `timeout`;
- the vocabulary in conventions and INTERFACES;
- `pose_unverified`, with no fixes and with fixes that stop arriving;
- latency-compensated wall fusion: a robot turning at 0.8 rad/s with a 0.2 s scan delay ends
  with a final yaw error < 0.01 rad, against > 0.1 rad without compensation;
- wall_margin braking with turn-back;
- the goal-standing participants of the review (4.95 / 4.85 / 4.70 m) getting no message;
- the stopped-person halt;
- the follower clearance check;
- the tracker's ambiguity, jump-away and re-acquisition checks, and the wide yaw search (27° fit);
- the stamped wall message from the tracker node (stub ROS);
- the audio device refusal, the catch-walk hint and the doc pointers;
- the pass_controller node with stub ROS: refusal without a wall fix, acceptance with one, the
  correction applied against the pose at the scan stamp, and `/hri/abort` "timeout" giving
  outcome `timeout`.

Updated tests:

- `test_trial_logic.py`: the `PASS_OK` / `FAST_SIM` scenarios use the earlier 1.5 s path with
  `actuation_lag_s` 0, because the test robot has no turn lag; the message_end scenario uses
  `max_person_x` null; the walk-over test times the halt from `max_person_x`; the
  `fuse_wall` return value changed.
- `test_lib_kinematic.py`: the 1.5 m/s scenario uses the 1.5 s path.

## Contract notes

1. `/hri/wall_pose` changed type from geometry_msgs/Pose2D to std_msgs/String (JSON with
   `stamp`), because Pose2D has no header. INTERFACES §3 is updated. An old tracker and a new
   controller do not connect (type mismatch). The controller then refuses robot walks with "no
   LiDAR wall fix", which is the intended fail-safe.
2. The wall-fix check is active only with the odometry pose and `robot_pose.wall_correction`
   (the real robot). Sim with `sim_truth` is unchanged. Fixes received before the trial (even
   between trials) count for the request check, but only fixes from the current trial are
   fused.
3. The follower check is an error only below `0.5 × wall_margin_min`, the controller's own
   `wall_margin` stop threshold (`trial_logic.WALL_STOP_FRACTION`). Between that and
   `wall_margin_min` it is a warning, because the 0.2 s lag is a placeholder (MEASURE).
   Durations of 3.0 s would satisfy `wall_margin_min` even with the 0.2 s lag (0.101 m at
   0.8 m/s), but the longer shift moves the robot's front zone into slow walkers mid-shift
   (protocol §3.5). That trade-off is left to the team.
4. In the model, very short durations (≤ 1 s) give more clearance than 1.5-2 s, because the
   follower saturates at `max_w` and does not turn fully. The check estimates the robot that
   is actually driven, not the path.
5. `robot_pose.*` is not a protected section. The sim runner sends `robot_pose.source` per
   trial, and the controller reads its `robot_pose.*` settings from its base config only.
6. `trigger.max_person_x` 4.4 is a safety default. It also ends some late triggers that used to
   fire (walkers around 0.55 m/s at 0.8 m/s), which tightens the viability problem of finding 6.
7. The stopped-person halt applies only before the trigger and only at or after
   `stopped_halt_x`. Speed is measured over `stopped_s` from successive fresh estimates.
   `stopped_s` 1.0 may react ~0.75 s after the stop; the walk-over limit `max_person_x` covers
   the goal case without delay.
8. External abort text: only `operator` and `timeout` are taken as reasons. `joystick`,
   `request_invalid` and `controller_error` come only from the controller itself.

## Open issues and risks

- Finding 6 (viability) is open by design: the team must choose `shift_start` /
  `trigger_gap` / walking pace with the measured robot speed (protocol §3.6).
- `robot.actuation_lag_s` and the `/odom` rate must be measured. With `/odom` slower than about
  8 Hz, `~odom_timeout_s` 0.25 causes `pose_lost` stops.
- The ambiguity and jump checks and the 35° yaw search have only been tested on synthetic
  scenes. Check them in the dry run with the corridor's real clutter (bins, door frames). False
  stale or lost stops near clutter are possible.
- The pass_controller and tracker changes were tested only with stub ROS modules, not in Gazebo
  or on the robot.
