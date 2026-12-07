# TODO – remaining work (state on 2026-12-07)

The code for T1–T8 and the real-robot integration is written and the ROS-free tests pass
(`python -m pytest -q`: 599 passed, 1 xfailed). Work was stopped part-way through the review-fix
and documentation stages. Pick up from here.

## Code / docs (not finished)
- [ ] **Documentation merge (T9):** per-module docs are in `docs/reference/*.md` (LIB, T1–T8) and
      `docs/ROBOT_SETUP.md`. Merge them into `README.md` ("Running the experiment": sim rehearsal,
      real robot session, analysis) and link them. README is still the original sim README.
- [ ] **`docs/EXPERIMENT_PROTOCOL.md` v8:** not yet updated for the real setup (1.75 m × 10 m corridor,
      5 m section, robot 0.45 m, person 0.55 m, walking ~1.0 m/s, measured robot speed, LiDAR trigger +
      Wizard-of-Oz fallback, USB speaker, phone camera). Regenerate §3 with
      `python scripts/feasibility_sweep.py --grid real`.
- [ ] **`docs/IMPLEMENTATION_TASKS.md`:** add a status line per task.
- [ ] **Review fixes:** four reviews (contract, safety, Python 3.8 compatibility, study validity) ran;
      the fix stage was interrupted, so some findings may be unfixed. Re-run a review of
      `src/hearing_pass/trial_logic.py`, `scripts/pass_controller.py`, `scripts/lidar_person_tracker.py`,
      `src/hearing_pass/lidar.py` (safety) and of cross-module consistency before the dry run.
- [ ] `scripts/demo_synthetic.sh` / `Makefile` / `scripts/demo_offline_session.py` were being written
      at the stop: check they run.

## Not yet verified (needs the robot or Linux)
- [ ] **Robot:** deploy with `scripts/deploy_to_orin.ps1`; in the container run
      `python3 -m py_compile` on `src/hearing_pass/*.py` and the rospy scripts (Python 3.8.10, numpy 1.17.4);
      first test the controller against a separate ROS master (e.g. `ROS_MASTER_URI=http://localhost:11411`)
      with a fake person and fake odom, motors off, before any real run.
- [ ] **Gazebo (Linux PC):** `scripts/run.sh` + `launch/experiment_sim.launch`, a full 30-walk
      `--sim --human kinematic` session, then `analysis/compute_measures.py` on it.
- [ ] Tracking: `pip install mediapipe`, calibrate the phone camera on the tape (`tracking/README.md`).

## Hardware and setup (team)
- [ ] **Right wheel stops intermittently** (2026-12-07 at higher speed, no Roboteq fault flags; Sept.
      diagnosis: loose connection in the right motor power path). Check right motor phase / hall /
      driver connectors with power off. Do not run participants until fixed.
- [ ] **Measure the robot speed** (`scripts/measure_robot_speed.py` or stopwatch over 5 m) and set
      `robot.v_robot` / `robot.v_robot_limit` in `config/experiment.yaml`. Measured so far: ~0.55 m/s at
      the 0.6 joystick cap. Hardware ceiling without Roboteq changes: 0.84 m/s (MXRPM 2000).
- [ ] **Feasibility:** with `v_robot` 0.8 the robot cannot overtake a 1.0 m/s walker
      (`tests/test_trial_logic.py::test_shipped_config_gives_a_valid_pass_for_every_stimulus` is xfail
      for this reason). Decide: slower walking (tray task), faster robot, or longer section.
- [ ] LiDAR mounting position/yaw → `tracking.lidar_*`.
- [ ] USB speaker on the robot → `audio.aplay_device`; record the real messages (see `stimuli/README.md`),
      measure `word_end_s`; `scripts/stimuli_check.py --strict` must pass (placeholders still in use).
- [ ] Floor tape (start, goal at 5 m, lines every 1 m, ticks every 0.5 m); phone on a tripod at the goal end.
