# TODO – remaining work (state on 2026-12-08)

The code for T1–T9 and the real-robot integration is written, documented and the ROS-free tests
pass (`python -m pytest -q`: 637 passed, 1 xfailed). Nothing has been run in ROS / Gazebo or on
the robot yet.

## Code / docs
- [x] **Documentation merge (T9):** `README.md` rewritten ("Running the experiment": sim rehearsal,
      real robot session, analysis, SYNTHETIC demo, configuration), linking `docs/reference/*.md`
      (LIB, T1–T8), `docs/ROBOT_SETUP.md`, `tracking/README.md`, `stimuli/README.md`.
- [x] **`docs/EXPERIMENT_PROTOCOL.md` v8** (real robot setup, field facts of 2026-12-07, §3
      regenerated with `feasibility_sweep.py --grid real`, the original-parameter check and
      `controller_sweep.py`).
- [x] **`docs/IMPLEMENTATION_TASKS.md`:** status line per task.
- [x] `scripts/demo_synthetic.sh` / `Makefile` / `scripts/demo_offline_session.py`: the offline demo
      runs on Windows (Git Bash) and writes `results/SYNTHETIC_demo_offline_P901/SYNTHETIC_pilot_summary.md`
      + figures; executable bits set in the git index for every script with a shebang.
- [x] `pass_controller.py` logs an error when `audio_mode` is aplay and the device is `default`.
- [x] **Review of the safety-critical code** (cross-module review, fixed in FINAL-FIX, see
      `docs/sections/FINAL-FIX.md`): wall-fix latency compensation and monitoring
      (`pose_unverified`), wall_margin braking, wider protected keys + the runner's pre-flight
      check, `max_person_x` 4.4 + stopped-person halt, 2.5 s shift / return + follower-based
      swept-clearance check, tracker identity checks, event vocabulary, abort reasons, audio
      device check, Wizard-of-Oz catch walks.
- [ ] `pass_controller.py` / `lidar_person_tracker.py` changes of FINAL-FIX are tested only with
      stub ROS modules (tests/test_final_fix.py): run them in Gazebo and in the dry run.
- [ ] Optional: a pre-session feasibility gate in `run_session.py` that refuses a config in which
      the nominal walker cannot complete a pass (today `config.validate` only warns).
- [ ] `make` is not installed on the Windows laptop: the Makefile targets are untested there (the
      commands they run were run directly).

## Not yet verified (needs the robot or Linux)
- [ ] **Robot:** deploy with `scripts/deploy_to_orin.ps1`; in the container run
      `python3 -m py_compile` on `src/hearing_pass/*.py` and the rospy scripts (Python 3.8.10, numpy 1.17.4);
      first test the controller against a separate ROS master (e.g. `ROS_MASTER_URI=http://localhost:11411`)
      with a fake person and fake odom, motors off, before any real run.
- [ ] **Gazebo (Linux PC):** `scripts/run.sh` + `launch/experiment_sim.launch`, a full 30-walk
      `--sim --human kinematic` session (`bash scripts/demo_synthetic.sh gazebo`), then the analysis;
      T4 acceptance (10/10 triggers per side within ±15 cm, path spread < 5 cm, mirror images).
- [ ] Tracking: `pip install mediapipe` (+ ffmpeg), calibrate the phone camera on the tape
      (`tracking/README.md`), accuracy check on the tape marks.

## Hardware and setup (team)
- [ ] **Right wheel stops intermittently** (2026-12-07 at higher speed, no Roboteq fault flags:
      FF=0, FS=0, FM=0:0, 25.2 V, 30/26 °C; earlier diagnosis: loose connection in the right motor
      power path). Check right motor phase / hall / driver connectors with power off. Do not run
      participants until fixed.
- [ ] **Measure the drive response lag** (cmd_vel step → wheel speed, e.g. from a bag of
      `/cmd_vel` and `/odom`) → `robot.actuation_lag_s` (placeholder 0.2 s; used for the stop_x
      braking look-ahead and the swept wall-clearance check), and the `/odom` rate
      (`rostopic hz /odom`; `~odom_timeout_s` 0.25 s must stay above two periods).
- [ ] **Measure the robot speed** after the fix (`scripts/measure_robot_speed.py` or stopwatch over 5 m) and set
      `robot.v_robot` / `robot.v_robot_limit`, `acc_v`, `dec_v` in `config/experiment.yaml`. Measured so far:
      ~0.55 m/s at the 0.6 joystick cap. Software cap 0.80 m/s (`max_motor_rpm` 1900); Roboteq MXRPM 2000 ≈ 0.84 m/s.
- [ ] **Feasibility decision** (protocol §3.6): with the shipped config no pass completes with a usable B1
      at any walking / robot speed; a ~1.0 m/s walker is never caught. Options: much slower walking
      (≤ 0.5 m/s), faster robot, different geometry; `trigger.shift_start: trigger`
      (with gap 2.5: C for walkers ≤ 0.5 m/s at 0.8 m/s, protocol §3.5 re-run). Shift / return
      are 2.5 s since FINAL-FIX (follower estimate 0.078 m with a 0.2 s lag; a slower robot
      needs longer durations). Re-run `scripts/controller_sweep.py` with the measured speed.
      (`tests/test_trial_logic.py::test_shipped_config_gives_a_valid_pass_for_every_stimulus` is xfail for this reason.)
- [ ] Narrow corridor: at offset 0.50 a centred participant is 0.0 m from the robot side, so the pass
      needs ≥ 0.10 m of movement; P walks will often end in a safety stop (protocol §3.2).
- [ ] LiDAR mounting position/yaw → `tracking.lidar_*`.
- [ ] USB speaker on the robot → `audio.aplay_device`; record the real messages (see `stimuli/README.md`),
      measure `word_end_s`; `scripts/stimuli_check.py --strict` must pass (placeholders still in use).
- [ ] Floor tape (robot start mark x = −2, start, goal at 5 m, lines every 1 m, ticks every 0.5 m); phone on a
      tripod at the goal end, clear of the robot's stop point (front at x ≈ 7.15 m).
- [ ] Fill in names / roles (protocol §4), maintainer and license in `package.xml`.
