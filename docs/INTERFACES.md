# Interfaces (contract between all modules)

Every script in this repo follows this file. If code and this file disagree, fix one of them in
the same change. Parameters live only in `config/experiment.yaml`.

## 0. Layout and runtimes

| Where | Python | Allowed imports |
|---|---|---|
| `src/hearing_pass/` (shared library) | 3.8+ | stdlib, numpy (≥ 1.17), PyYAML. **No ROS, no pandas.** |
| ROS nodes (`scripts/*` that import rospy) | 3.8 (robot container: Python 3.8.10, numpy 1.17.4, no pandas, no sound_play) | rospy, std/geometry/sensor/nav/gazebo msgs, numpy, yaml, `hearing_pass` |
| No-ROS tools (`scripts/feasibility_sweep.py`, `make_schedule.py`, `stimuli_check.py`, `analysis/`, `tracking/`) | 3.8+ on the laptop / Linux | numpy, pandas, matplotlib, scipy (optional), opencv, mediapipe (tracking only), statsmodels (optional) |

- Code that may run on the robot must stay Python 3.8 compatible: no `match`, no `X | Y` type
  unions, no `list[int]` style annotations at runtime, no `str.removeprefix`, no numpy ≥ 1.20 APIs.
- Scripts find the library with
  `sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))`
  (adjust the `..` depth). Tests get it from `tests/conftest.py`.
- `pytest` runs from the repo root without ROS: tests never import rospy.

## 1. Corridor frame and conventions

- Frame `corridor`: x along the walking direction, **x = 0 at the participant start line**,
  y lateral, **+y = participant's left**, y = 0 on the centre line. Walls at y = ±width/2.
  In simulation the Gazebo world frame **is** the corridor frame.
- Side `R` = the robot passes on the participant's **right** → robot lane y = −offset.
  Side `L` → robot lane y = +offset. `side_sign(R) = -1`, `side_sign(L) = +1` (= sign of the robot's lane y).
- "Away from the robot" for a person = −side_sign. B1 is signed so that **positive = away from
  the robot's pass side**: `B1 = -side_sign * (y(t0 + w) - y(t0))`.
- Messages (exact texts in `stimuli/manifest.yaml`):

  | code | R (robot passes on your right) | L |
  |---|---|---|
  | P | "Approaching behind you." | "Approaching behind you." |
  | I | "Passing on your right." | "Passing on your left." |
  | A | "Please move to your left." | "Please move to your right." |

  `stimulus_id` = `<message>_<side>` (`P_R`, `P_L`, `I_R`, `I_L`, `A_R`, `A_L`). Catch trials:
  `type = catch`, message/side still drawn (for logging only), robot does not move, no audio.
- Footprints: robot = rectangle `robot.length × robot.width` centred on the robot pose; person =
  circle of `person.radius`. "Edge-to-edge distance" = distance between those shapes (0 if overlapping).
- Times: ROS time in seconds (float) on the robot / sim clock. `t_trial` = seconds since `trial_start`.

## 2. Shared library `src/hearing_pass/`

| module | contents |
|---|---|
| `config.py` | `load_config(path=None, overrides=None) -> Config` (dict subclass with `cfg.get_path("robot.v_robot")`); `parse_set_args(["robot.v_robot=1.2", ...])`; `validate(cfg)` raising `ConfigError` for errors (e.g. robot–wall gap at offset < `wall_margin_min`, `v_robot > v_robot_limit`) and returning a list of warning strings (e.g. the robot not faster than `person_sim.v_h`, swept wall clearance, person must move over); the swept clearance of the controller's path follower with `robot.max_w` and `robot.actuation_lag_s` is an error below half of `wall_margin_min`. Default path = repo `config/experiment.yaml`. |
| `conventions.py` | `SIDES`, `MESSAGES`, `side_sign(side)`, `stimulus_id(msg, side)`, `message_text(msg, side)`, `b1_sign(side)` |
| `geometry.py` | `rect_circle_distance(rx, ry, ryaw, length, width, cx, cy, r)`, `in_protected_zone(robot_pose, person_xy, cfg) -> (bool, reason)`, `corridor_clearances(cfg, person_y=0.0)` (robot–person and robot–wall gaps at the pass offset) |
| `profiles.py` | `min_jerk(t, T)` (0→1 position, plus velocity), `lateral_ref(s_since_shift, v, shift_duration, offset, side)`, `LongitudinalProfile` (accel-limited speed profile), `PassPlan` = the pre-defined x–y path of one trial (same for every trial, mirrored for L/R). Used by T1, T4, T5. |
| `kinematic_model.py` | pure kinematic simulation of one pass (person at constant v_h, robot plan, trigger, completion) → per-step arrays + summary dict. Used by `feasibility_sweep.py` and by tests of the controller logic. |
| `trial_logic.py` | ROS-free state machine of the pass controller (`PassStateMachine.step(now, robot_pose, robot_v, person) -> Command, events`). The ROS node is a thin wrapper around it, so the logic is unit-tested. |
| `stimuli.py` | `load_manifest(path) -> Manifest`: `manifest.stimuli[stimulus_id]` = dict with `id, message, side, text, file, chime_file, chime_to_message_s, word_end_s, duration_s` (file paths resolved relative to the manifest), `manifest.sync_chime_file`, `manifest.is_placeholder(entry)`. `stimuli/manifest.yaml` format is defined by T3. |
| `audio.py` | `AudioPlayer(mode, device, clock)` with `play_stimulus(entry) -> dict` that starts the chime, then the message `chime_to_message_s` later, returns measured `chime_onset`, `message_onset`, `t0`, `message_end` (clock = a callable returning ROS time). `mode`: `log` (no sound, nominal times), `aplay` (`aplay -q -D <device> file` in a subprocess, onset stamped at process start), `sound_play` (not installed on the robot: raise a clear error). Non-blocking: the controller keeps controlling while audio plays. |
| `session.py` | ROS-free parts of the session runner: schedule loading, resume (which walk is next), repeat bookkeeping, response validation and CSV writing |
| `io_formats.py` | column lists and writers/readers for every file in §4, `session_dir(data_dir, participant)`, `trial_csv_name(walk_index)` |

## 3. ROS interface (robot and sim are identical)

| topic | type | direction | content |
|---|---|---|---|
| `/hri/trial_request` | std_msgs/String (JSON) | runner → controller | `{"trial_id": "P003_B1_T04", "participant": 3, "block": 1, "trial": 4, "walk_index": 4, "type": "robot"\|"catch", "message": "P\|I\|A", "side": "L\|R", "stimulus_id": "I_R", "code": "4719", "out_dir": "/abs/path/data/P003", "repeat_of": null, "overrides": {"robot.v_robot": 0.8}}` |
| `/hri/abort` | std_msgs/String | anyone → controller | reason text; controller → ABORT. `timeout` (the runner's own trial timeout) is logged as abort reason `timeout` and ends with outcome `timeout`; any other text as reason `operator` with the text as `detail` |
| `/hri/manual_trigger` | std_msgs/Empty | runner → controller | Wizard-of-Oz trigger (`trigger.mode: manual`): first = robot start, second = message |
| `/hri/events` | std_msgs/String (JSON) | controller, person_model, runner → all | §3.1 |
| `/hri/state` | std_msgs/String (JSON) | controller, 10 Hz | `{"state":..., "trial_id":..., "robot":[x,y,yaw,v], "person":[x,y,age]}` |
| `/person_pose` | geometry_msgs/PointStamped | tracker / person_model → controller | person centre. `header.frame_id` = `corridor` (sim, x/y in the corridor frame) or `base_link` (LiDAR tracker, relative to the robot; the controller transforms it with its robot pose). `header.stamp` = measurement time (used for the 0.3 s age check). |
| `/hri/wall_pose` | std_msgs/String (JSON) | tracker → controller | LiDAR wall fit of one scan: `{"stamp": <scan time s>, "y": <robot centre y m>, "yaw": <robot yaw rad>, "quality": 0..1, "width": <measured corridor width m or null>}` in the corridor frame (`io_formats.wall_pose_json`). Only published when a fit is good. The controller applies `robot_pose.wall_gain × (fit − its pose at stamp)` (latency compensation); with `robot_pose.wall_correction` it refuses a robot trial without a fix in the last `robot_pose.wall_fix_timeout_s` and safety-stops (`pose_unverified`) when none arrives for that long while the robot moves. |
| `/cmd_vel` | geometry_msgs/Twist | controller → robot | real robot: `kinematics_node`; sim: `cmd_vel_limiter` |
| `/odom` | nav_msgs/Odometry | robot → controller | real robot: `inverse_kinematics_node` (frame odom → base_link) |
| `/gazebo/model_states` | gazebo_msgs/ModelStates | sim | ground truth (`moborobo`, `human`, `person_kinematic`) |
| `/joy` | sensor_msgs/Joy | F710 → controller | operator takeover: `buttons[4]` (L1) or any of `buttons[0..3]` → ABORT |

The pass controller only publishes non-zero `/cmd_vel` while a trial is running and stops
publishing (after a 0.5 s stream of zeros) when the trial ends, so the joystick can take over.

### 3.1 Event JSON

Every event: `{"t": <ROS time s>, "trial_id": "...", "event": "<name>", ...extra}`. Names:

| event | extra fields | by |
|---|---|---|
| `trial_request` | the request | controller (echo) |
| `trial_start` | `type, message, side, stimulus_id, params` (resolved parameters) | controller |
| `person_cross` | `x` (each 1 m mark and `start_trigger_x`) | controller (robot and catch trials) |
| `robot_start` | `person_x, robot_x` | controller |
| `trigger` | `gap, person_x, robot_x, mode` (auto/manual) | controller |
| `chime_onset` | `file` | controller |
| `message_onset` | `file, stimulus_id` | controller |
| `t0` | `word_end_s` (t0 = message_onset + word_end_s) | controller |
| `message_end` | `duration_s` | controller |
| `shift_start` | `side, offset` | controller |
| `pass_complete` | `person_x, robot_x` | controller |
| `clear` | – | controller |
| `stop` | `robot_x` | controller |
| `safety_stop` | `reason` (`protected_zone`, `person_stale`, `person_lost`, `wall_margin`, `pose_lost` (no robot pose / odometry older than `~odom_timeout_s`), `pose_unverified` (no LiDAR wall fix for `robot_pose.wall_fix_timeout_s`)), `edge_dist` | controller |
| `abort` | `reason` (`operator`, `joystick`, `timeout`, `request_invalid`, `controller_error` (exception in the control loop)), optional `detail` | controller |
| `audio_error` | `reason, file` (playback failed; the trial is marked invalid, nominal audio times are used) | controller |
| `person_response` | `latency_s, shift_m, direction, wrong_side, slow_down` | person_model (sim only) |
| `trial_end` | `outcome`: `completed` \| `catch_done` \| `incomplete` (robot reached `stop_x` before the pass was complete, e.g. person faster than the robot) \| `safety_stop` \| `abort` \| `no_trigger` \| `timeout`; `valid_auto` (bool); `invalid_reasons`; robot trials also `return_complete`, `min_edge_dist`; with wall-fix monitoring `wall_fixes` `{n, last_correction [dy, dyaw], max_abs_dy, max_abs_dyaw}` | controller |

`no_trigger` is an outcome only, never an abort reason: a walk-over (`trigger.max_person_x`,
`trigger.stopped_halt_x`) or a person faster than the robot ends through STOP without an `abort`
event; a controller timeout before the trigger is `abort{reason: timeout}` +
`trial_end{outcome: no_trigger}`.

## 4. Files

Session folder `data/P###/` (participant zero-padded to 3 digits). Sim sessions: folder
`data/SYNTHETIC_P###/` and every file name inside starts with `SYNTHETIC_`.

| file | written by | columns / content |
|---|---|---|
| `schedule_P###.csv` / `.json` | `make_schedule.py` | `participant, seed, block, trial, walk_index, type, message, side, stimulus_id, code` |
| `session.json` | `run_session.py` | participant, seed, mode (`robot`/`sim`), setting, git commit, config (resolved), manifest hash, F1 answers (if entered), start/end time |
| `trial_##.csv` (`##` = walk_index, 01…, repeats continue the numbering) | pass controller | `t_trial, t_ros, state, robot_x, robot_y, robot_yaw, robot_v, cmd_v, cmd_w, ref_y, person_x, person_y, person_age, gap_along, edge_dist` (person columns empty when unknown) |
| `events.csv` | `run_session.py` (from `/hri/events`) | `participant, block, trial, walk_index, trial_id, event, t_ros, t_trial, data` (`data` = JSON of the extra fields) |
| `responses.csv` | `run_session.py` | `participant, block, trial, walk_index, trial_id, type, message, side, stimulus_id, code, code_correct, comfort, side_answer, valid, valid_auto, outcome, repeat_of, note` (sim: answers `NA`) |
| `person_track_log.csv` | `tracking/sync.py` | `t_ros, x, y, confidence` (camera track in log time) |
| `notes.md` | team | free text |

Analysis outputs (`analysis/compute_measures.py`): `measures_trials.csv`,
`measures_participant_message.csv`, `pilot_summary.md`, figures (`*.png`). Synthetic inputs →
`SYNTHETIC_` prefix and "SYNTHETIC" in every figure title.

## 5. Real robot facts (measured 2026-12-07)

- ROS Noetic inside Docker container `moborobo_nav` on the Jetson Orin (`192.168.137.251`).
  The container sees `/home/moborobot/moborobo_orin_nav/src` as `/root/catkin_ws/src` and the
  host's `/dev`. Started via `~/mrun.sh` (roscore, motor, lidar, foxglove, ...).
- Drive chain: `/cmd_vel` → `kinematics_node` (rpm = v / (2π·0.1) · 60 · 25, scaled down so that
  no wheel exceeds `max_motor_rpm` 1900) → `/motor_commands` → `roboteq_driver` (`!S`, closed-loop
  speed, MXRPM 2000, serial watchdog RWD 1000 ms) → `/motor_rpms` → `inverse_kinematics_node` → `/odom`.
- Joystick (`joy_to_vel_node`) publishes `/cmd_vel` only while L1 is held (and one zero on
  release); otherwise it is silent, so the pass controller can own `/cmd_vel`.
- LiDAR: RS-LiDAR-16 on `/rslidar_points` (sensor_msgs/PointCloud2, frame `rslidar`, ~10 Hz).
- Audio: the Orin has HDMI outputs only; the study uses a USB speaker on the robot (`aplay -D`).
- Field test 2026-12-07: with the joystick capped at 0.6 m/s the robot was measured at ~0.55 m/s.
  At higher speed the right wheel stopped intermittently with no Roboteq fault flags (FF=0, FS=0,
  FM=0:0; motor 25.2 V; temperatures 30 / 26 °C), consistent with an earlier diagnosis of a loose
  connection in the right motor power path. The robot speed (`robot.v_robot`) must be re-measured
  after the fix; no participants before (docs/EXPERIMENT_PROTOCOL.md §3.1).
