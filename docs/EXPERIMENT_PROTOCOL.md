# Hearing the Pass – Experiment Protocol (pilot and main study)

Version: 7 December 2026, **v8 – real robot setup**. Applies to the 6-person pilot and, once the
pilot criteria are met, the main study (target 18, minimum 12).

What changed from v7 (2026-12-07 morning): the real corridor (1.75 m × ~10 m, 5 m measurement
section), the measured robot size, the LiDAR-based trigger with a Wizard-of-Oz fallback, the USB
speaker, the single fixed phone camera, the joystick abort, the file layout, and a new §3
feasibility analysis with numbers from the code. **§3 shows that the shipped parameters do not
give a usable pass with a 1.0 m/s walker. The team has to decide (§3.6) before the dry run.**

## 1. What the experiment tests

A MOBOROBO overtakes a walking participant from behind in a corridor and speaks first. Three messages are compared:

| Code | Message | Robot passes on the right | Robot passes on the left |
|---|---|---|---|
| P (Presence) | no direction | "Approaching behind you." | "Approaching behind you." |
| I (Intent) | robot's own path | "Passing on your right." | "Passing on your left." |
| A (Action) | instruction to the person | "Please move to your left." | "Please move to your right." |

Each message is preceded by the same short, non-directional chime. Primary measure (B1): signed lateral displacement of the participant 1.5 s after the end of the direction word (t0; positive = away from the robot's path). Primary test: Intent vs Action on B1.

## 2. Design

- Within-subjects. 30 walks per participant: 24 robot passes (3 messages × 2 sides × 4) + 6 walks without the robot (catch trials).
- 3 blocks of 10 walks (8 robot + 2 catch), short break between blocks.
- Order is generated per participant by `scripts/make_schedule.py` (seeded by participant ID): message × side counts are exact over the session; no message more than 2 times in a row; no side more than 3 times in a row; catch walks not first in a block and not back to back.
- Attention task: the participant remembers a 4–5 digit code during each walk and reports it at the goal.
- The robot's motion is not an independent variable: the same pre-defined path, speed, trigger rule and lateral offset on every trial, mirrored for left/right (`hearing_pass.profiles.PassPlan`). The lateral shift starts a fixed delay after the trigger that is the same for P, I and A (computed over the whole stimulus set). Only the message changes.
- Every parameter is in `config/experiment.yaml`; the resolved values are written to `session.json` and to every `trial_start` event.

## 3. Feasibility: corridor, robot speed and walking speed (decide before the dry run)

### 3.1 Real setup (team decisions, 2026-12-07)

| item | value | config key |
|---|---|---|
| Corridor | 1.75 m wide, ~10 m long: walls from x = −2.5 to 7.5 | `corridor.width`, `length`, `behind` |
| Measurement section | start line x = 0 → goal line x = 5 m | `corridor.start_x`, `goal_x` |
| Robot | 0.70 m long, 0.45 m wide; starts at rest at x = −2.0, y = 0 | `robot.length`, `width`, `start_x` |
| Person | ~0.55 m shoulder width (circle of radius 0.275 m) | `person.radius` |
| Walking speed | ~1.0 m/s (normal walking, team estimate; not yet measured with participants) | `person_sim.v_h` (sim only) |
| Robot start / message | robot starts when the person crosses x = 1.0; message when the along-x gap is 2.0 m | `trigger.start_trigger_x`, `trigger_gap` |
| Pass offset | robot centre at y = ±0.50 m during the pass | `robot.offset` |
| Robot stops | at or before x = 6.8 (front at 7.15) | `robot.stop_x` |

**Robot speed is measured by the team and is never hard-coded** (`robot.v_robot`, `robot.v_robot_limit`). Current facts:

- Software cap: `kinematics_node` scales commands so that no wheel exceeds `max_motor_rpm` 1900 → **~0.80 m/s** (wheel radius 0.1 m, 25:1). The Roboteq `MXRPM` 2000 is ~0.84 m/s. Going faster needs a hardware/safety decision by the team; this code never changes these limits.
- **Field test 2026-12-07:** with the joystick capped at 0.6 m/s the robot was measured at **~0.55 m/s**. At higher speed the **right wheel stopped intermittently** with no Roboteq fault flags (FF=0, FS=0, FM=0:0; motor supply 25.2 V; temperatures 30 / 26 °C). This is consistent with the earlier diagnosis of a loose connection in the right motor power path. **The robot speed must be re-measured after that is fixed (`scripts/measure_robot_speed.py`, docs/ROBOT_SETUP.md §1.4). No participants before.**
- The config currently says `v_robot` 0.80 (the software cap), which has **not** been reached reliably on the real robot.

What a robot speed of ~0.80 m/s (or the measured ~0.55 m/s) implies: **a participant walking at ~1.0 m/s is never caught.** The robot falls further behind, no message is played (outcome `no_trigger`), and the robot brakes and stops. The code handles this (and a robot that reaches `stop_x` before the pass is complete: outcome `incomplete`), but such a walk has no B1.

### 3.2 Lateral clearance in the 1.75 m corridor

Half width 0.875 m. Robot half width 0.225 m. Person radius 0.275 m. Offset 0.50 m (config).

| quantity | arithmetic | value |
|---|---|---|
| robot–wall gap at the offset (static) | 0.875 − 0.50 − 0.225 | **0.15 m** |
| robot–wall gap during the shift (heading swing, 0.8 m/s, `shift_duration` 1.5 s) | from `config.validate` / the sweep | **0.079 m** (< `wall_margin_min` 0.08) |
| robot–person gap, person on the centre line | 0.50 − 0.225 − 0.275 | **0.00 m** |
| person displacement needed before the robot can pass (`safety.side` 0.10) | 0.10 − 0.00 | **≥ 0.10 m** away from the robot's side |
| largest offset with `wall_margin_min` 0.08 | 0.875 − 0.225 − 0.08 | 0.57 m (person gap 0.07 m if centred) |
| person pressed to the far wall (centre at 0.60) | 0.60 + 0.50 − 0.225 − 0.275 | 0.60 m |

Consequences:

1. **The corridor is too narrow for a pass without the participant moving over.** With a centred participant the robot's side edge touches the person's circle. The safety layer (`safety.side` 0.10 m) stops the robot (`safety_stop`) unless the participant has moved at least 0.10 m away from the robot's side by the time the robot's front zone reaches them. So **whether the pass completes depends on the participant's response, and therefore on the message** (P gives no direction). Completed passes are a selected sample. The analysis therefore uses B1 whenever t0 exists and the track covers the window, whatever the pass outcome (`analysis/compute_measures.py --exclusion-policy measurement`, the default) and reports the outcome per message; see §8.
2. The swept wall clearance during the shift is below `wall_margin_min` at 0.8 m/s with `shift_duration` 1.5 s (the path follower also saturates `max_w`; ~6 cm path error in the ideal model). Lengthen `robot.shift_duration` / `return_duration` (2.5 s tracks within 2 cm) or reduce the offset. The controller's `wall_margin` safety stop is at 0.04 m.

### 3.3 Timing arithmetic for the 5 m section

- Time from the trigger to the end of the B1 window = `chime_to_message_s` (0.6) + `word_end_s` (1.18–1.47, placeholder values) + `b1_window_s` (1.5) ≈ **3.3–3.6 s**. The participant should still be walking (inside the section) at that moment, so the trigger has to happen by person x ≈ 5 − 3.6·v_h: **x ≤ 1.4 m at 1.0 m/s**, x ≤ 3.2 m at 0.5 m/s.
- The robot starts at rest 3.0 m behind the person (x = −2.0 when the person is at 1.0) and has to close to the 2.0 m trigger gap first. At v_h 1.0 m/s it has 0.4 s for that: impossible for any robot speed (from rest at `acc_v` 0.5 m/s² the gap grows first). Completing the pass (robot centre 1.1 m ahead) needs a gain of 3.0 + 1.1 = 4.1 m on the walker.
- Front protected zone: the zone reaches a person at a centre-to-centre distance of 0.35 + 0.8 + 0.275 = **1.425 m**. With `trigger_gap` 2.0 only 0.575 m of closing is left after the trigger. With `shift_start: message_end` the robot stays in the participant's lane for ~2.2 s after the trigger (0.6 s chime-to-message + longest message), so any robot that is clearly faster than the walker safety-stops behind the participant before it shifts.

### 3.4 Kinematic sweep (`scripts/feasibility_sweep.py --grid real`, run 2026-12-08)

MODEL ESTIMATE, not data: plan-following robot, the person walks at a constant v_h on y = 0 and does not react, message timing 0 (idealised). Grid: v_h 0.6–1.4, v_robot {0.8, 1.0, 1.2, 1.5}, trigger_gap {1.5, 2.0, 2.5}, offset {0.40, 0.45, 0.50}, width 1.75, h0 {2, 3, 4} = 972 rows. Output: `results/feasibility/feasibility_real*.{csv,md,json}` (`make feasibility`).

| v_robot | over v_robot_limit (0.80) | max v_h, all criteria | max v_h, timing only | rows never completing |
|---|---|---|---|---|
| 0.80 | no | none | none | 243 / 243 |
| 1.00 | yes | none | none | 243 / 243 |
| 1.20 | yes | none | 0.60 | 234 / 243 |
| 1.50 | yes | none | 0.70 | 225 / 243 |

**Feasible rows: 0 of 972.** "Timing only" ignores the clearances; with clearances no row is feasible because a centred, non-reacting person is 0.0 m (offset 0.50) or overlapping (offsets 0.40 / 0.45: −0.10 / −0.05 m) from the robot side.

Original-parameter check (the v7 §3 table: 2.7 m corridor, v_robot 1.5, acc_v 1.0, h0 3, gap 2.0, offset 0.95; `--name original_check`), still reproduced by the model:

| v_h | pass complete after | person x at completion | required length | message → pass |
|---|---|---|---|---|
| 0.8 | 7.46 s | 8.97 m | 14.43 m | 4.43 s |
| 1.0 | 10.45 s | 13.45 m | 18.91 m | 6.20 s |
| 1.2 | 17.42 s | 23.90 m | 29.36 m | 10.33 s |
| 1.3 | 26.12 s | 36.96 m | 42.42 m | 15.50 s |

Even the original 1.5 m/s robot needs a corridor of 14–19 m for 0.8–1.0 m/s walkers; none of these fits the 5 m / 10 m corridor.

### 3.5 Controller-faithful sweep (`scripts/controller_sweep.py`, run 2026-12-08)

MODEL ESTIMATE, not data: the pass controller's own logic (`PassStateMachine`, as on the robot), an ideal unicycle robot, the SIM-ONLY reactive person (stops at the goal line, moves over after the message, response sizes from `person_sim.*`), and the real stimulus manifest (placeholder timings). One walk per stimulus (`I_R`, `A_L`, `P_R`, in that order per cell; first sweep `I_R`, `A_L` only).

Codes: **C** completed, person still walking at t0 + 1.5 s (usable B1 inside the section) · **g** completed, but the person had already stopped at the goal before the B1 window ended · **S** safety stop after t0 (B1 still measurable, flagged) · **s** safety stop before t0 (B1 NA) · **N** `no_trigger` · **I** `incomplete`.

Shipped config (`shift_start` message_end, gap 2.0, front 0.8):

| v_robot \ v_h | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 | 1.0 | 1.1 | 1.2 |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.60 | Ss | gg | NN | NN | NN | NN | NN | NN | NN | NN |
| 0.80 | ss | ss | Ss | NN | NN | NN | NN | NN | NN | NN |
| 1.00 | ss | ss | ss | ss | NN | NN | NN | NN | NN | NN |
| 1.20 | ss | ss | ss | ss | ss | NN | NN | NN | NN | NN |
| 1.50 | ss | ss | ss | ss | ss | ss | ss | NN | NN | NN |

**No combination gives a completed pass with a usable B1.**

`--set trigger.shift_start=trigger` (shift starts at the trigger), gap 2.0:

| v_robot \ v_h | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 | 1.0 | 1.1 | 1.2 |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.55 | CCS | ggS | NNN | NNN | NNN | NNN | NNN | NNN | NNN | NNN |
| 0.80 | CCS | CCS | ggS | NNN | NNN | NNN | NNN | NNN | NNN | NNN |
| 1.00 | CCs | CCs | CCs | ggs | NNN | NNN | NNN | NNN | NNN | NNN |
| 1.20 | CCs | CCs | CCs | ggs | ggs | NNN | NNN | NNN | NNN | NNN |
| 1.50 | sss | sss | CCs | ggs | ggs | sss | sss | NNN | NNN | NNN |

`--set trigger.shift_start=trigger --set trigger.trigger_gap=2.5` (the setting of the SYNTHETIC demo):

| v_robot \ v_h | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 | 1.0 | 1.1 | 1.2 |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.55 | CCS | CCS | NNN | NNN | NNN | NNN | NNN | NNN | NNN | NNN |
| 0.80 | CCS | CCS | CCS | ggS | NNN | NNN | NNN | NNN | NNN | NNN |
| 1.00 | CCS | CCS | CCS | ggS | ggs | NNN | NNN | NNN | NNN | NNN |
| 1.20 | CCs | CCs | CCS | CgS | ggS | ggs | NNN | NNN | NNN | NNN |
| 1.50 | CCs | CCs | CCs | CCs | ggs | ggs | sss | NNN | NNN | NNN |

Same with `safety.front=0.5` as well: the I/A letters are unchanged; a few P walks change from `s` to `S` (v_robot/v_h 1.0/0.7, 1.2/0.4, 1.5/0.7) and 1.5/0.9 changes from `sss` to `NNN`. v_h ≥ 0.8 still never gives C.

Plainly:

- **What fits** (C for I and A): only with `shift_start: trigger`, and only for slow walking: **0.3 m/s** with the measured 0.55 m/s robot (0.4 with gap 2.5); **≤ 0.4 m/s** with 0.8 m/s (≤ 0.5 with gap 2.5); **≤ 0.5 m/s** with 1.0–1.2 m/s; with 1.5 m/s **0.5 m/s** at gap 2.0 (slower walkers then safety-stop) and **≤ 0.6 m/s** at gap 2.5.
- **What does not fit:** walking at **≥ 0.7 m/s** with any robot speed up to 1.5 m/s, and therefore **normal walking at ~1.0 m/s**, in the 5 m section with the robot starting 3 m behind at rest. The shipped config (`shift_start: message_end`) does not fit at any speed.
- **P walks** end in a safety stop in most cells (`S`/`s` in the third letter): the P response is small and random in side, and the narrow corridor requires ≥ 0.10 m of movement (§3.2). This is a property of the 1.75 m corridor, not of the code.
- A `trigger_gap` ≥ the starting gap (3.0 m with the robot at −2.0 and `start_trigger_x` 1.0) makes the message play when the robot starts from rest, 3 m behind; the sweep then shows C for many speeds, but that is a different paradigm (message long before the pass), not an overtaking pass.

**Re-run after FINAL-FIX (2026-12-08)**, same method, with the config changes of that fix
(`robot.shift_duration` / `return_duration` 1.5 → 2.5 s for the swept wall clearance,
`trigger.max_person_x` goal_x → 4.4, new stopped-person halt `trigger.stopped_halt_x` 4.0):

Shipped config (`shift_start` message_end, gap 2.0, front 0.8), I_R, A_L:

| v_robot \ v_h | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 | 1.0 | 1.1 | 1.2 |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.60 | Ss | gg | NN | NN | NN | NN | NN | NN | NN | NN |
| 0.80 | ss | ss | Ss | NN | NN | NN | NN | NN | NN | NN |
| 1.00 | ss | ss | ss | ss | NN | NN | NN | NN | NN | NN |
| 1.20 | ss | ss | ss | ss | NN | NN | NN | NN | NN | NN |
| 1.50 | ss | ss | ss | ss | ss | NN | NN | NN | NN | NN |

`--set trigger.shift_start=trigger`, gap 2.0, I_R, A_L, P_R:

| v_robot \ v_h | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 | 1.0 | 1.1 | 1.2 |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.55 | CCS | NNN | NNN | NNN | NNN | NNN | NNN | NNN | NNN | NNN |
| 0.80 | CCS | CCS | ggS | NNN | NNN | NNN | NNN | NNN | NNN | NNN |
| 1.00 | sss | CCS | CCS | ggS | NNN | NNN | NNN | NNN | NNN | NNN |
| 1.20 | sss | sss | sss | sss | NNN | NNN | NNN | NNN | NNN | NNN |
| 1.50 | sss | sss | sss | sss | sss | NNN | NNN | NNN | NNN | NNN |

`--set trigger.shift_start=trigger --set trigger.trigger_gap=2.5`, I_R, A_L, P_R:

| v_robot \ v_h | 0.3 | 0.4 | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 | 1.0 | 1.1 | 1.2 |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.55 | CCS | CCS | NNN | NNN | NNN | NNN | NNN | NNN | NNN | NNN |
| 0.80 | CCS | CCS | CCS | NNN | NNN | NNN | NNN | NNN | NNN | NNN |
| 1.00 | CCS | CCS | CCS | ggS | NNN | NNN | NNN | NNN | NNN | NNN |
| 1.20 | CCS | CCS | CCS | CgS | ggS | NNN | NNN | NNN | NNN | NNN |
| 1.50 | sss | sss | sss | CCS | ggS | ggS | NNN | NNN | NNN | NNN |

The conclusions above hold: the shipped config gives no `C`; with `shift_start: trigger` and
gap 2.5 the 0.8 m/s robot completes I and A for walkers ≤ 0.5 m/s; walking ≥ 0.7 m/s never
fits. The longer 2.5 s shift needs more room behind a slow walker at higher robot speeds
(`s` for 1.2-1.5 m/s at gap 2.0).

### 3.6 Decision needed (team)

Before the dry run, choose a combination that gives `C` for I and A at the walking speed participants will actually have, then re-run both sweeps with the measured robot speed and record the choice here:

1. **Slower walking task** (e.g. the tray with two cups of water, a "relaxed pace" instruction): only helps if it brings walking down to ≤ 0.5 m/s, which is slow. Measure it in the pilot (§6 step 3).
2. **Faster robot**: requires raising `max_motor_rpm` / `MXRPM` (hardware and safety decision) and fixing the right wheel. Alone it does not fix the 1.0 m/s case (§3.5).
3. **Different geometry**: robot starts closer or already moving, longer section, or a different trigger rule. Any change must be checked with `scripts/controller_sweep.py` (not only the kinematic model).
4. Set `trigger.shift_start: trigger` (or a small fixed delay). `robot.shift_duration` /
   `return_duration` are 2.5 s since FINAL-FIX; `config.validate` estimates the swept wall
   clearance with the controller's follower, `robot.max_w` and the measured
   `robot.actuation_lag_s` (refused below `wall_margin_min / 2`, warned below
   `wall_margin_min`: 0.078 m with the shipped values). Measure the lag, and lengthen the
   durations for a slower robot.

Until then the shipped config is **not** a study configuration. The SYNTHETIC demo uses SIM-ONLY overrides (`robot.v_robot=1.2 robot.v_robot_limit=1.2 trigger.shift_start=trigger trigger.trigger_gap=2.5 person_sim.v_h=0.5`) only to exercise the pipeline.

## 4. Roles (three team members)

| Role | Who | Responsibilities |
|---|---|---|
| E1 – Experimenter | [name] | Consent, forms, instructions, digit codes, F2 answers, interview. Stands **beyond the robot's stop point** (x > 7.2 m) or outside the corridor during walks, never between the goal line and `stop_x`. |
| E2 – Robot operator | [name] | Laptop (`run_session.py`), starts each trial, Wizard-of-Oz trigger keys if used, monitors logs and the 1 Hz tracker line, holds the F710 gamepad (joystick abort; drives the robot back to its start mark between walks), marks trials valid/invalid. |
| E3 – Safety operator | [name] | Holds the hardware emergency stop at all times, watches the corridor, can stop any trial. Stands behind the robot or at a wall, never between the robot and the goal. |

E3 does nothing else during trials.

Stop paths, from most to least independent: (1) **hardware e-stop** (E3; independent of all software); (2) **joystick abort** on the F710: L1 (`buttons[4]`) or any of `buttons[0..3]` → the controller brakes at `robot.dec_emergency`, streams zeros for 0.5 s and goes silent; holding L1 then drives with the joystick (`safety.joystick_abort`); (3) **software safety layer** (always on): stop when the person is inside the protected zone (`safety.front` 0.8 m, `side` 0.10 m, `rear` 0), when the estimate is older than 0.3 s, when the person is lost, or at the wall margin; (4) `a` or Ctrl+C in `run_session.py` aborts the trial. If a node crashes, the Roboteq serial watchdog (1 s) stops the motors; do not rely on it.

## 5. Equipment and setup

Step-by-step robot setup, deployment and checks: **docs/ROBOT_SETUP.md**.

Checklist (complete before every session):

- [ ] Corridor 1.75 m wide, ~10 m long (x = −2.5 … 7.5), closed to other traffic. Nobody except the participant between the robot and the goal.
- [ ] Floor tape: robot start mark (x = −2.0, y = 0, heading +x; the robot's odometry is reset to this pose at every trial start), start line (x = 0), goal line (x = 5), cross lines every 1 m, lateral ticks every 0.5 m (camera calibration, `corridor.tape_step_*`).
- [ ] **Phone camera** on a tripod at the goal end, ~2 m high, looking back down the corridor, covering x = 0 … 5 m; ≥ 30 fps; not moved during a session (one homography per session, `tracking/calibrate.py`). Check that the tripod is clear of the robot's path: the robot's front reaches x ≈ 7.15 m on the centre line at `stop_x`.
- [ ] MOBOROBO charged; **right-wheel fault fixed and robot speed re-measured** (§3.1); LiDAR mount values in `tracking.lidar_*`; `RS check` clean (docs/ROBOT_SETUP.md §1.2).
- [ ] **USB speaker** mounted on the robot; `audio.aplay_device` set to its ALSA name (never `default`); volume set to [__] dB(A) at 2 m (measure once with a sound-level app, record the mixer value in `audio.volume_note`, keep it fixed).
- [ ] Recorded messages in `stimuli/` with measured `word_end_s`; `scripts/stimuli_check.py --strict` passes (no `PLACEHOLDER_*` files).
- [ ] Hardware emergency stop and joystick abort tested.
- [ ] Laptop: code deployed (`scripts/deploy_to_orin.ps1`, `DEPLOYED.txt` records the commit), schedule for the participant generated, the controller launched (`RS launch`), the tracker line shows the walls (`W≈1.75`, q > 0.8).
- [ ] Sync event: at the start of each block `run_session.py` plays the sync chime on the robot speaker while the phone records, so video and logs can be aligned (`tracking/sync.py`).
- [ ] Printed or tablet forms F1–F4, consent form, digit-code list, tray with cups (if the tray task is chosen, §3.6).

Person position on the robot: the RS-16 LiDAR (`scripts/lidar_person_tracker.py` → `/person_pose`) gives the automatic start and message trigger (`trigger.mode: auto`) and feeds the safety layer. **Wizard-of-Oz fallback** (`trigger.mode: manual`): if the LiDAR estimate is unreliable, E2 presses `t`/space (robot walk: first press = robot start, second = message; **catch walk: one press ends the walk** when the participant stands at the goal line; without a person estimate this press is the only way a catch walk ends before the trial timeout). Use one mode for the whole session and record it (it is in `session.json`). The tracker keeps running for the safety layer and the wall fit (robot walks are refused without a recent LiDAR wall fix).

Technical dry run (without participants, after any change to the robot, corridor or config): 10 passes per side with a team member walking the protocol pace, through `run_session.py` with a test participant ID. Check that the message triggers within ±0.2 s / ±15 cm of the target gap, that the path is repeatable (lateral spread of the robot path < 5 cm), that left and right are mirror images, and that the safety stop, the joystick abort and the e-stop work (docs/ROBOT_SETUP.md §3).

## 6. Session procedure (~30–35 minutes)

| Step | Time | What happens |
|---|---|---|
| 1. Welcome and consent | 5 min | E1 explains the study in general terms (robot messages in a shared corridor), video recording, right to stop at any time. Consent form signed. |
| 2. F1 participant form | 2 min | Age, gender, handedness, habitual walking side, hearing/walking self-report, robot experience. |
| 3. Normal walking speed | 2 min | 3 walks start → goal (5 m) without the robot, with the walking task chosen in §3.6. E2 records the speed (stopwatch or the camera). If the mean is above the feasibility limit chosen in §3.6, E1 repeats the pace instruction once. |
| 4. Familiarisation | 1 min | The participant watches the robot drive along the corridor once from the side (or from beyond the goal). No message is played (avoids a passive demonstration of the signals). |
| 5. Block 1 | ~6 min | 10 walks (see §7). |
| Break | 1 min | |
| 6. Block 2 | ~6 min | 10 walks. |
| Break | 1 min | |
| 7. Block 3 | ~6 min | 10 walks. |
| 8. F3 message ratings | 3 min | Each of the three message recordings is replayed; 5 items rated 1–7 per message; preference ranking. |
| 9. F4 interview | 5 min | Audio-recorded: how messages were interpreted (intention or instruction?), what they did and why, any unsafe moment, guess of the study's purpose. |
| 10. Debrief | 2 min | Full purpose, hypotheses, number of robot-free walks. Ask not to discuss the study with potential participants. |

Standard instruction (E1, before Block 1): "Please walk at a relaxed pace from the start line to the goal line[, carrying the tray] and keeping the code in mind. A robot may come from behind and pass you. React however feels natural. At the goal, stop, tell me the code and answer two short questions."

## 7. Per-walk procedure

1. The participant stands at the start line facing the goal. The robot waits behind, at its start mark (x = −2.0).
2. E2 presses Enter in `run_session.py`; the digit code is shown on screen for 3 s (`session.code_show_s`) and E1 shows it to the participant.
3. The participant says "ready" and starts walking. Logging runs from `trial_start`.
4. Robot trial: the robot starts automatically when the LiDAR sees the participant cross x = 1.0 m (Wizard-of-Oz: E2's first key press). The chime and message play at the trigger gap (Wizard-of-Oz: second key press); the robot follows the fixed pass path on the scheduled side and stops at or before `stop_x`. No message is ever played once the participant is past the goal line (`trigger.max_person_x`; outcome `no_trigger`). Catch trial: the robot does not move; the trial ends when the participant has stopped at the goal.
5. At the goal the participant stops and reports the code. E1 asks F2: comfort (1–7) and, after robot trials, "Which side did the robot pass you on?" (right / left / not sure). E2 enters the answers in `run_session.py`.
6. The participant walks back to the start along the wall; E2 drives the robot back to its start mark with the joystick (L1 held) along the other wall.
7. E2 checks the trial outcome shown by the runner (`completed`, `safety_stop`, `no_trigger`, `incomplete`, `abort`, `timeout`) and marks the walk valid or invalid with a note (Enter accepts the controller's `valid_auto`).

## 8. Stop and abort rules

The robot is stopped if any of these occurs: the person enters the protected zone around the robot (`safety_stop`); tracking is lost or stale; the robot pose is lost or no longer verified by the LiDAR wall fit (`pose_lost`, `pose_unverified`); the participant asks to stop or shows discomfort (E3 e-stop or joystick abort); an unexpected obstacle; the robot comes within the wall margin. Before the message, the robot also stops approaching (outcome `no_trigger`, no message) once the participant is past `trigger.max_person_x` (4.4 m) or has stopped at or after `trigger.stopped_halt_x` (4.0 m). The outcome is logged with its reason.

- A **pass outcome after the message** (`safety_stop`, `incomplete`, `abort` after t0) is a result, not an exclusion: in the 1.75 m corridor whether the robot can pass depends on the participant's response (§3.2). B1 is analysed whenever t0 exists and the camera track covers the window; outcomes are reported per message.
- A walk without a message (`no_trigger`, `timeout`, safety stop before t0) has no B1. Robot walks without B1 may be repeated at the end of the block if time allows (logged as repeats, `repeat_of`); only the first eligible attempt of a scheduled trial is analysed.
- Technical failures (audio error, placeholder stimulus, crash) are invalid.
- The session ends at once if the participant wants to stop or a safety concern arises.

## 9. Data collected per walk

Session folder on the robot: `data/P###/` (format: docs/INTERFACES.md §4). After the session it is copied to the laptop with `scripts/deploy_to_orin.ps1 -PullData` (→ `data_from_robot/<time>/`) and then to the shared encrypted folder. **Participant data is never committed to git.**

| File | Content |
|---|---|
| `data/P###/schedule_P###.csv` / `.json` | walk order, stimulus, digit code (`make_schedule.py`) |
| `data/P###/session.json` | participant ID, schedule seed, mode, setting, git commit, resolved config, manifest hash, controller settings (audio device, trigger mode), sync-chime record, F1 answers, start/end time |
| `data/P###/trial_##.csv` | per control step (20 Hz): time, state, robot pose and speed, commands, reference y, person position (LiDAR) and age, gap, edge distance |
| `data/P###/events.csv` | trial start, person crossings, robot start, trigger, chime onset, message onset, t0, message end, shift start, pass complete, safety stops, aborts, trial end (with outcome) |
| `data/P###/responses.csv` | code correct, comfort, side answer, valid flag, controller `valid_auto` and outcome, repeat_of, note |
| `data/P###/person_track_log.csv` | camera track in log time (`tracking/sync.py`; the B1 source) |
| `data/P###/notes.md` | free text (trigger mode, anything unusual) |
| `video/P###_block#.mp4` | phone camera |
| `audio/P###_interview.m4a` | F4 interview |

Participant IDs only; names and consent forms are stored separately.

## 10. After each session

- [ ] Pull the data from the robot (`deploy_to_orin.ps1 -PullData`); copy data and video to the shared encrypted folder; check file counts (30 trial files plus repeats).
- [ ] Calibrate and track the phone video, sync it to the log (`tracking/`, see tracking/README.md).
- [ ] Run `analysis/compute_measures.py data/P###` to check tracking loss, trigger timing and outcomes per message.
- [ ] Note anything unusual in `data/P###/notes.md`.

## 11. Pilot (6 participants)

- Setting: the real 1.75 m corridor (§3.1). An outdoor strip is only an option if the team marks the same 1.75 m lane and 5 m section there; record `setting` in the config.
- Evaluate the pilot success criteria in the rubric: side answer ≥ 90 %, robot noticed before the chime ≤ 10 %, trigger timing ±0.2 s, tracking loss ≤ 10 %, zero contacts, inter-coder κ ≥ 0.70, session ≤ 35 min, code recall 60–95 %. Add: share of robot walks with a usable B1 per message (§3.5, §8).
- Report means and 95 % CIs only; compute the main-study N from the pilot B1 variance.
