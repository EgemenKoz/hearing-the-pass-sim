# Shared library `src/hearing_pass/` (LIB)

ROS-free code used by the pass controller, the session runner, the sim nodes, the feasibility
sweep and the analysis. It runs on the laptop and on the robot: Python 3.8, numpy >= 1.17,
PyYAML, stdlib only. It has no ROS and no pandas. Scripts add `<repo>/src` to `sys.path`, as
`docs/INTERFACES.md` §0 describes; tests get it from `tests/conftest.py`.

| module | what it gives you |
|---|---|
| `config.py` | `load_config(path=None, overrides=None, check=False, allow_over_limit=False)` returns a `Config` (a dict subclass with `get_path("robot.v_robot")`, `set_path`, `copy`, `to_dict`). It also has `parse_set_args(["robot.v_robot=0.7", ...])` (values are YAML-typed), `apply_overrides(cfg, overrides)`, `validate(cfg, allow_over_limit=False)` (returns warnings, raises `ConfigError`), `swept_wall_clearance(cfg)` and `get(cfg_or_dict, "a.b")`. |
| `conventions.py` | `SIDES`, `MESSAGES`, `STIMULUS_IDS`, `MESSAGE_TEXTS`, `STATES`, `EVENTS`, `OUTCOMES`, `SAFETY_REASONS`, `ABORT_REASONS`, `side_sign`, `lane_y`, `b1_sign`, `b1_value`, `away_sign`, `stimulus_id`, `parse_stimulus_id`, `message_text`, `instructed_direction` |
| `geometry.py` | `rect_circle_distance` (exact, any yaw, works on arrays), `rect_corners`, `rect_wall_clearance`, `circle_wall_clearance`, `in_protected_zone(robot_pose, person_xy, cfg) -> (bool, reason)`, `protected_zone_distance`, `zone_distance` (the same zone, works on arrays), `zone_part`, `safety_zone(cfg)`, `corridor_clearances(cfg, person_y=0.0)` |
| `profiles.py` | `min_jerk(t, T) -> (pos, vel)`, `lateral_ref(s, v, shift_duration, offset, side) -> (y, dy_ds)`, `LongitudinalProfile` (`step`, `command`, `braking_distance`, `stop_speed_limit`, closed-form `motion()`), `Motion1D`, `PassPlan` (`from_config`, `begin_shift`, `begin_return`, `ref(x) -> (y, dy_dx)`, `ref_yaw`, `phase`, `copy_mirrored`, `describe`) |
| `kinematic_model.py` | `simulate_pass(**explicit params) -> PassResult(summary, arrays, plan, motion)`, `simulate_from_config(cfg, v_h=None, side="R", manifest_entry=None, stimuli=None, safety=True, person_stop=True, plan_only=False, **overrides)`, `message_times`, `shift_start_time`, `WALL_STOP_FRACTION` |
| `io_formats.py` | Column lists for every file in §4 (`SCHEDULE_COLUMNS`, `TRIAL_COLUMNS`, `EVENTS_COLUMNS`, `RESPONSES_COLUMNS`, `PERSON_TRACK_LOG_COLUMNS`, `PERSON_TRACK_COLUMNS`, `COLUMNS[kind]`). Naming helpers: `participant_tag`, `session_dir(data_dir, participant, synthetic=False, create=False)`, `session_paths`, `trial_csv_name(walk_index, synthetic=False)`, `schedule_csv_name`, `events_csv_name`, `responses_csv_name`, `session_json_name`, `synthetic_name`, `is_synthetic_name`, `trial_id`, `parse_trial_id`. CSV helpers: `CsvWriter` (resume with `append=True`, flush per row), `write_csv`, `append_csv_row`, `read_csv(typed=True)`, `check_columns`. Event helpers: `make_event`, `event_to_json`, `event_from_json`, `event_csv_row`, `read_events`. `/hri/wall_pose` payload: `wall_pose_json(stamp, y, yaw, quality, width=None)`, `parse_wall_pose(text)` (FINAL-FIX). JSON helpers: `write_json` (atomic), `read_json`. |

### Usage

```python
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from hearing_pass.config import load_config, parse_set_args, validate
cfg = load_config(overrides=parse_set_args(args.set))   # --set robot.v_robot=0.7 ...
for w in validate(cfg):                                  # raises ConfigError if unusable
    print("WARNING:", w)
```

Validation is a separate step, so simulations can go over the robot's limits with
`validate(cfg, allow_over_limit=True)`. The pass controller on the robot must use
`validate(cfg)`. `validate` raises an error when:

- a key is missing, is not a number, or has the wrong sign;
- the robot leaves the corridor at the offset;
- the robot–wall gap at the offset is below `robot.wall_margin_min`;
- `v_robot > v_robot_limit`;
- `goal_x`, `stop_x + length/2` or the robot start lies outside `[-behind, length - behind]`;
- `start_trigger_x` lies outside the walk;
- the robot starts overlapping the person;
- an option value is unknown (`trigger.mode`, `shift_start`, `audio.mode`, `robot_pose.source`, `analysis.person_source`);
- (FINAL-FIX) the swept wall clearance of the controller's own path follower
  (`trial_logic.follower_wall_clearance`: turn rate clipped to `robot.max_w`, first-order drive
  lag `robot.actuation_lag_s`, shift / hold / return) is below the controller's `wall_margin`
  stop threshold `0.5 × wall_margin_min`.

It returns a warning when:

- a centred person is inside `safety.side` at the pass offset (expected in the 1.75 m corridor);
- the swept wall clearance during the min-jerk shift or return is below `wall_margin_min`
  (path heading geometry, and since FINAL-FIX also the follower estimate above);
- `v_robot <= person_sim.v_h`;
- `h0 <= trigger_gap`;
- `analysis.lane_half_width` is not equal to `robot.width/2`.

On the current `config/experiment.yaml` (FINAL-FIX: shift / return 2.5 s), `validate` passes
with 3 warnings:

- a centred person is 0.000 m from the robot side, so they must move over by 0.10 m;
- the follower estimate with the 0.2 s actuation lag gives 0.078 m, below 0.080 m (0.106 m
  without lag; the geometric swept gap is 0.117 m);
- `v_robot` 0.80 is not above `person_sim.v_h` 1.00.

### Kinematic model

The person walks at a constant `v_h` and does not react. The robot starts from rest with the
person `h0` ahead. It accelerates at `acc_v` to `v_robot` and triggers at the along-x gap
`trigger_gap`. The shift starts at `shift_start` (or a fixed `shift_delay_s` after the
trigger) and follows the `PassPlan`; the robot's speed along x stays at `v_robot` while it
shifts. The pass is complete when the robot is `ahead_margin` ahead of the person. The robot
then returns to y = 0 and brakes at `dec_v`. With `stop_x`, it always stops at `stop_x`.

`simulate_pass` also has optional parts that copy the pass controller (`trial_logic`) and the
simulated person (`person_sim`). They are off unless given:

- `person_end_x`: the person stops at this x (`person_sim` stops at `corridor.goal_x`).
- `safety=(front, side, rear)` and `dec_emergency`: the protected zone, checked at every step
  while the robot moves. On the first hit the robot brakes at `dec_emergency` straight along
  its heading. Later trigger, shift and completion events do not happen.
- `wall_stop_clearance`: a safety stop when the robot-wall gap drops below this value.
- `max_person_x`: no trigger once the person is at or past this x. The robot then brakes at
  `dec_v` (outcome `no_trigger`).

`simulate_from_config` turns all of these on from the config. It uses `corridor.goal_x`,
`safety.*`, `robot.dec_emergency`, `WALL_STOP_FRACTION · robot.wall_margin_min` (0.5, the
controller's default) and `trigger.max_person_x` (default and cap: `goal_x`). It takes the
shift delay from `trial_logic.shift_delay(trigger.shift_start, manifest_entry, stimuli)`.
Pass the whole manifest as `stimuli` to get the controller's delay. `plan_only=True` switches
the parts off and gives the bare plan-following robot.

Gap crossings are solved in closed form for each constant-acceleration segment, including the
person standing at `person_end_x`. Clearances and the safety checks come from per-step arrays:
by default `dt` is 0.01 s, and one pass takes about 1 ms.

The outcome is one of:

- `completed`;
- `no_trigger`: the robot never reaches the trigger gap, for example when it is slower than the
  person, or the person passed `max_person_x` first;
- `incomplete`: the message played, but the pass was not complete when the robot stopped, or it
  never completes;
- `safety_stop`: the person entered the protected zone (`safety_reason` `protected_zone`,
  `safety_zone_part` `body`/`front`/`rear`/`side`), or the wall gap got too small
  (`wall_margin`), while the robot moved.

When an event does not happen, its time and position are `None`.

The test `test_model_outcome_matches_pass_controller` drives the real `PassStateMachine` (ideal
unicycle, 20 Hz, non-reacting person). It runs 11 scenarios × 2 sides and gets the same
outcome as `simulate_from_config`. The scenarios cover robots slower and faster than the person,
person stop on/off, a person who moved over or stayed centred, and both shift-start options.

With the current config (v_robot 0.80, `shift_start: message_end`) a centred person who does
not react always gives `safety_stop`. The robot only passes when the person moves over, as
`docs/EXPERIMENT_PROTOCOL.md` §3 says. The prediction is the controller's behaviour; it is not
a result.

### Tests

`python -m pytest -q tests/` runs without ROS. The LIB tests are in these files:

- `tests/test_lib_config.py`: config, conventions, and a Python 3.8 syntax and API check of the LIB modules;
- `tests/test_lib_geometry.py`;
- `tests/test_lib_profiles.py`;
- `tests/test_lib_kinematic.py`;
- `tests/test_lib_io.py`.

The T1 acceptance is in `test_lib_kinematic.py` and uses explicit parameters: h0 3, acc 1.0,
v_robot 1.5, gap 2.0, ahead 1.1, robot 0.70 × 0.47, person r 0.25. The results are:

| v_h | Pass complete | Person x | Message to pass |
|---|---|---|---|
| 1.0 | 10.45 s | 13.45 m | 6.2 s |
| 1.2 | 17.42 s | — | — |

With v_robot 0.8 and v_h 1.0 the pass never completes. The rows of protocol §3 are reproduced.

`tests/conftest.py` provides the fixtures `repo_root`, `config_path` and `cfg`. `cfg` is a fresh
`Config` loaded from `config/experiment.yaml` for each test; it also has the aliases `config`
and `experiment_config`.

### Contract notes (decisions where INTERFACES.md was silent or ambiguous)

**Geometry**

1. `in_protected_zone` includes the person's radius. The person is inside the zone when their
   circle overlaps the zone rectangle (closed: touching counts). `reason` names the part of the
   zone: `body` (touching the footprint itself), `front`, `rear` or `side`. The controller maps
   any `True` to the `safety_stop` reason `protected_zone`.

**Path and stopping**

2. `stop_x` refers to the robot centre: the centre comes to rest at or before `stop_x`.
   `validate` requires `stop_x + robot.length/2 <= corridor end`, where the corridor end is
   `length - behind`.
3. The `PassPlan` path is parametrised by x. Shift and return lengths are
   `v_ref * shift_duration` and `v_ref * return_duration`, with `v_ref = robot.v_robot`. This
   gives the same geometry in every trial. `begin_return` before the shift has finished returns
   smoothly from the current reference y.
4. `LongitudinalProfile.command` applies a stop-distance cap,
   `v <= sqrt(2·dec·(stop_x − x))`, which overrides the `dec` rate limit. In discrete time the
   overshoot is at most `2·dec·dt²`.

**Kinematic model**

5. Message timing defaults to 0 (`chime_to_message_s`, `word_end_s`, `message_duration_s`), so
   with no manifest entry the shift starts at the trigger. No audio timing is invented. Pass a
   manifest entry to `simulate_from_config`.
6. `simulate_pass` takes every physical parameter as an explicit keyword and has no hidden
   defaults. `simulate_from_config` maps the config to the corridor frame: robot at
   `robot.start_x`, person at `start_trigger_x`, so `h0 = start_trigger_x − robot.start_x`.
7. Required length is measured from the robot's rear at the start to its front at rest.
   `min_edge_dist` and `min_wall_clearance` cover t = 0 until the robot stops (or `t_max`).
   `min_edge_dist_pass` covers shift start to pass complete.
8. Safety in the model is checked while the robot moves (t before the planned rest), as the
   controller checks it in APPROACH…STOP while v > 0. The wall check comes before the zone
   check at the same step. After a safety stop the robot brakes at `dec_emergency` along its
   heading with w = 0. Braking starts from its speed along that heading, so the x speed is
   continuous. The model has no control period: it detects a hit at its `dt` (0.01 s), while
   the controller detects it at 20 Hz. Stop positions differ by up to about one control
   period of travel (≈ 0.1 m in the tests).
9. The person stops instantly at `person_end_x`, as `person_sim` clamps x at `end_x`. A person
   already past it stands still.
10. `simulate_from_config` imports `trial_logic.shift_delay` lazily, so there is one definition
    of the shift delay. Without `stimuli` the delay comes from `manifest_entry` alone, as in the
    controller without a stimulus set. Without either, the delay is 0.

**Validation**

11. `validate` also checks a swept wall clearance: the rectangle follows the path heading during
   the min-jerk shift and return. This is only a warning, because the contract only defines the
   static gap at the offset. The config at that time (v 0.8, shift 1.5 s, i.e. a 1.2 m shift) gave
   0.079 m against a 0.08 m margin. FINAL-FIX lengthened both durations to 2.5 s and added the
   follower-based check (error below half the margin), see docs/sections/FINAL-FIX.md.

**Config loading**

12. Override keys that are not in the config raise `ConfigError`, unless you pass
   `apply_overrides(..., allow_new=True)`. An int override of a float key becomes a float.

**Files**

13. CSV formatting:
    - `None` or NaN is written as an empty cell;
    - bools as `true`/`false`;
    - floats as `%.6f`;
    - dicts and lists as compact sorted JSON;
    - line endings are LF.

    Typed reading keeps strings with a leading zero (digit codes such as `0472`) as text.
14. `trial_id(participant, block, trial)` uses the format of the example, `P003_B1_T04`.
    `parse_trial_id` ignores extra `_suffix` parts. How repeats are named is left to `session.py`.
15. `PERSON_TRACK_COLUMNS = t_video, x, y, confidence` is used for `tracking/track_video.py`
    output (T8). It is not in §4. If T8 chooses differently, change one of the two.
16. `session_dir(..., synthetic=True)` gives `SYNTHETIC_P###`. Every `*_name(...,
    synthetic=True)` helper adds the `SYNTHETIC_` prefix, and does so only once.
