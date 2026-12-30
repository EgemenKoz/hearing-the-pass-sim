# Hearing the Pass – MOBOROBO corridor HRI study (`moborobo_hri`)

A MOBOROBO overtakes a walking participant from behind in a corridor and speaks first: a chime,
then one of three messages – **P** presence ("Approaching behind you."), **I** intent ("Passing
on your right."), **A** action ("Please move to your left."). The primary measure B1 is the
participant's signed lateral displacement 1.5 s after the end of the direction word.

The **same code** rehearses the experiment in Gazebo (ROS Noetic, Gazebo 11) and runs the real
study on the robot (ROS Noetic in Docker on a Jetson Orin, Python 3.8). Every trial uses the same
pre-defined path and the same triggers; all parameters are in `config/experiment.yaml`; every
walk is logged; everything simulated is labelled `SYNTHETIC`.

> **Status (2026-12-30).** The pilot was run on 14 December 2026 with six participants. This branch
> holds the robot code, the Gazebo simulation and the video analysis together. Parts of the
> documents below were written before the pilot and describe the original plan (30 walks per
> participant, chime, digit codes). The next section lists what changed.

## Where to find things

| You are looking for | Go to |
|---|---|
| Robot control (state machine, fixed mirrored path) | `scripts/pass_controller.py`, `src/hearing_pass/trial_logic.py` |
| LiDAR person tracker and wall fit | `scripts/lidar_person_tracker.py`, `src/hearing_pass/lidar.py` |
| Session runner and operator console | `scripts/run_session.py`, `scripts/operator_console.py` |
| Gazebo simulation | `launch/experiment_sim.launch`, `docker/`, "Simulation rehearsal" below |
| Pilot video analysis and results | [video-analysis/README.md](video-analysis/README.md), [video-analysis/REPORT.md](video-analysis/REPORT.md) |
| Rebuild the pilot movement results | [results/README.md](results/README.md), run `python results/run_all.py` |
| Check a session log after a walk | [docs/LOG_CHECK.md](docs/LOG_CHECK.md), `scripts/check_session_log.py` |
| Tests (no ROS needed) | `tests/`, run `python -m pytest -q` |

The controller does not use the ROS navigation stack (`move_base`). It follows one predefined path
that is mirrored for left and right, so the path is the same for every message.

## What was different in the pilot

- Each participant was scheduled for 5 walks (one P, two I, two A) instead of 30.
- Participants counted shapes on a card instead of remembering a digit code.
- The non-directional chime and the walks without a robot were dropped.
- The messages were in Turkish: "Arkanızdan yaklaşıyorum" (P), "Sağınızdan / Solunuzdan
  yaklaşıyorum" (I), "Solunuza / Sağınıza geçin lütfen" (A).
- Sideways movement was measured with `video-analysis/`, not with `tracking/`.

Known gaps:

- We have no robot log with the message, side and route of each pilot walk. `scripts/run_session.py`
  can write one, and `scripts/check_session_log.py` (added after the pilot, tested only with
  synthetic logs) checks that it is complete. The controller settings of the
  pilot day are not recorded here either; `config/experiment.yaml` holds the defaults, and
  `docs/raporlar/ROBOT_KORIDOR_YAPILACAKLAR.md` holds the test settings of 9 December.
- In manual mode (`trigger.mode=manual`) the L / R key of `scripts/operator_console.py` changes the
  path of the robot but not the message, so the two can disagree. Found by reading the code; not
  fixed, because it could not be tested on the robot.
- `stimuli/` contains placeholder beeps, not the Turkish recordings used in the pilot.
- The questionnaire analysis code is not in this repository.
- Videos and raw tracking data are not public, because consent for public sharing is not confirmed.
  `video-analysis/REPORT.md` shows rounded values per walk under the codes S1-S6.

## Study day in 5 steps (the short version)

Everything else in this repo supports these five commands. Details: [docs/ROBOT_SETUP.md](docs/ROBOT_SETUP.md).

1. **Laptop – schedule** for participant 3 (trial order + digit codes):
   `python scripts/make_schedule.py 3`
2. **Laptop – copy the code to the robot:** `scripts\deploy_to_orin.ps1`
   (roscore, motor and LiDAR must already run: `moborobo.ps1` menu [1] + `~/mrun.sh lidar`).
3. **Robot tab 1 – tracker + pass controller:**
   `ssh -t moborobot@192.168.137.251 docker exec -it moborobo_nav bash /root/catkin_ws/src/hearing_the_pass/scripts/robot_session.sh launch`
4. **Robot tab 2 – the session** (Enter before each walk, code on screen, answers after it):
   same command with `session 3` instead of `launch`.
5. **Laptop – data and analysis:** `scripts\deploy_to_orin.ps1 -PullData`, then
   `python analysis/compute_measures.py data_from_robot/<time>/data/P003`.

Before the first participant: fix the right wheel, measure the robot speed and set it in
`config/experiment.yaml`, record the real messages, and do the dry run (`TODO.md`).

## Documentation

| document | what it covers |
|---|---|
| [docs/EXPERIMENT_PROTOCOL.md](docs/EXPERIMENT_PROTOCOL.md) | the study protocol (v8, real robot setup): design, **feasibility §3**, roles, safety, procedure, data |
| [docs/ROBOT_SETUP.md](docs/ROBOT_SETUP.md) | step by step for the real robot: deploy, LiDAR mount, speed test, USB speaker, study day, dry run, stop paths |
| [docs/INTERFACES.md](docs/INTERFACES.md) | the contract between modules: frames, sign conventions, topics, event JSON, file columns, library API |
| [docs/IMPLEMENTATION_TASKS.md](docs/IMPLEMENTATION_TASKS.md) | the task specs T1–T9 with a status line per task |
| [config/experiment.yaml](config/experiment.yaml) | **every parameter**, each with a comment (units, MEASURE / SIM-ONLY / TEAM DECISION markers) |
| [docs/reference/](docs/reference/LIB.md) | per-module reference: [LIB](docs/reference/LIB.md) shared library, [T1](docs/reference/T1.md) feasibility sweep, [T2](docs/reference/T2.md) schedules, [T3](docs/reference/T3.md) stimuli, [T4](docs/reference/T4.md) pass controller, [T5](docs/reference/T5.md) simulated person + sim launch, [T6](docs/reference/T6.md) session runner, [T7](docs/reference/T7.md) analysis, [T8](docs/reference/T8.md) camera tracking |
| [tracking/README.md](tracking/README.md) | phone camera placement, calibration, tracking, sync, accuracy check |
| [stimuli/README.md](stimuli/README.md) | recording the messages, measuring `word_end_s`, replacing the placeholders |
| `TODO.md` | what is still open |

## Repository layout

```
config/experiment.yaml     all parameters (one file)
src/hearing_pass/          ROS-free shared library (Python 3.8, numpy >= 1.17, PyYAML; runs on the robot)
scripts/                   ROS nodes and tools (see the table below)
launch/                    corridor.launch (sim corridor), experiment_sim.launch, experiment_robot.launch
analysis/                  compute_measures.py, measures.py (B1-B6, pilot summary; no ROS)
tracking/                  phone-camera tracking: calibrate.py, track_video.py, sync.py (no ROS)
stimuli/                   manifest.yaml + PLACEHOLDER_*.wav (the real recordings are made by the team)
description/, meshes/      robot xacro (Gazebo)
worlds/                    generated Gazebo worlds
tests/                     pytest, no ROS
docs/                      protocol, contract, tasks, robot setup, per-module reference
Makefile, requirements.txt, setup.bash, CMakeLists.txt, package.xml
```

| script | ROS | what it does |
|---|---|---|
| `scripts/pass_controller.py` | yes | runs one trial per request (state machine in `hearing_pass.trial_logic`); sim and robot |
| `scripts/lidar_person_tracker.py` | yes | RS-16 LiDAR → `/person_pose` + wall fit (`/hri/wall_pose`); robot |
| `scripts/run_session.py` | yes | runs all 30 walks of a participant, writes the session files; sim and robot |
| `scripts/person_model.py` | yes | SIM-ONLY reactive kinematic person |
| `scripts/measure_robot_speed.py` | yes | measures the real robot's cruise speed, acceleration, stopping distance |
| `scripts/make_corridor.py`, `run.sh` | (Gazebo) | generate the corridor world (also `--from-config`) and start Gazebo |
| `scripts/cmd_vel_limiter.py`, `human_body_follower.py`, `approach_human.py` | yes | sim velocity limiter, actor collision body, example approach |
| `scripts/check_session_log.py` | no | checks that message, side and route of every planned walk are logged |
| `scripts/make_schedule.py` | no | per-participant walk order and digit codes |
| `scripts/stimuli_check.py`, `make_placeholder_stimuli.py` | no | stimulus checks; placeholder beeps |
| `scripts/feasibility_sweep.py` | no | kinematic feasibility sweep (MODEL ESTIMATE) |
| `scripts/controller_sweep.py` | no | feasibility with the controller's own logic + simulated person (MODEL ESTIMATE) |
| `scripts/demo_offline_session.py`, `demo_synthetic.sh` | no / optional | SYNTHETIC end-to-end demo |
| `scripts/robot_session.sh`, `deploy_to_orin.ps1` | robot / laptop | robot container helper; deploy and pull data |

## Install

**Laptop / analysis machine (no ROS)** – feasibility, schedules, stimuli check, offline demo,
tracking, analysis, tests:

```bash
python -m pip install -r requirements.txt     # numpy, PyYAML, pandas, matplotlib, scipy, opencv, pytest
# optional: mediapipe (tracking/track_video.py), statsmodels (--main-study), ffmpeg (tracking/sync.py)
```

**Gazebo PC (Linux, ROS Noetic, Gazebo 11)** – no catkin build is needed; the repo is the ROS
package `moborobo_hri`:

```bash
source setup.bash        # ROS Noetic + adds this repo to ROS_PACKAGE_PATH
```

Dependencies (standard Noetic packages): `rospy`, `std_msgs`, `std_srvs`, `geometry_msgs`,
`sensor_msgs`, `nav_msgs`, `gazebo_msgs`, `gazebo_ros`, `gazebo_plugins`, `xacro`,
`robot_state_publisher` (declared in `package.xml`). You can also clone the repo into a catkin
workspace's `src/` and build it there.

**Robot** – deployed by `scripts/deploy_to_orin.ps1` into the `moborobo_nav` container (Python
3.8.10, numpy 1.17.4, PyYAML, no pandas, no `sound_play`; audio with `aplay` from `alsa-utils`).
See [docs/ROBOT_SETUP.md](docs/ROBOT_SETUP.md).

## Running the experiment

Make targets (GNU make, Linux/macOS). On Windows without `make`, run the commands shown in the
`Makefile` directly in Git Bash or PowerShell (`python` instead of `python3`).

| target | does |
|---|---|
| `make test` | `python -m pytest -q` (no ROS) |
| `make check-config` | validates `config/experiment.yaml` and prints its warnings |
| `make feasibility` | kinematic sweep (`--grid real` + the original-parameter check) and the controller-faithful sweep → `results/feasibility/` |
| `make schedule P=3` | `data/P003/schedule_P003.csv` + `.json` |
| `make demo-offline [P=901]` | SYNTHETIC end-to-end demo without ROS |
| `make demo [P=901]` | SYNTHETIC end-to-end demo in Gazebo (needs ROS Noetic + Gazebo 11) |
| `make analysis SESSION=data/P003 [OUT=results/P003]` | measures + pilot summary |

### 1. Before the dry run: parameters and feasibility

1. Put the measured values into `config/experiment.yaml` (all `MEASURE` keys: robot speed and
   acceleration, LiDAR mount, USB speaker device, volume).
2. Check the config: `make check-config` (errors stop every script; warnings are printed).
3. Check feasibility with the **measured** robot speed (MODEL ESTIMATES, not data):

   ```bash
   python scripts/feasibility_sweep.py --grid real --v-robot 0.55,0.8 --out results/feasibility
   python scripts/controller_sweep.py --v-robot 0.55,0.8 --v-h 0.3:1.2:0.1
   python scripts/controller_sweep.py --v-robot 0.55,0.8 --set trigger.shift_start=trigger --set trigger.trigger_gap=2.5
   ```

   `controller_sweep.py` runs the pass controller's own state machine with the simulated
   person; a `C` in its table means a completed pass with a usable B1 inside the 5 m section.
   The shipped config gives no `C` at any speed (protocol §3.5). Choose the parameters with the
   team (protocol §3.6) before any participant.
4. Stimuli: record the messages, measure `word_end_s` (stimuli/README.md), then
   `python scripts/stimuli_check.py --strict` must pass.

### 2. Schedules

```bash
python scripts/make_schedule.py 3                 # data/P003/schedule_P003.csv + .json (seed = 3)
python scripts/make_schedule.py 3 --seed 103      # different seed (recorded)
```

30 walks = 3 blocks × (8 robot + 2 catch), exact message × side counts, run-length limits, digit
codes. Details: [docs/reference/T2.md](docs/reference/T2.md).

### 3. Simulation rehearsal (Gazebo; Linux with ROS Noetic + Gazebo 11)

```bash
source setup.bash
# world + /corridor metadata + launch wrapper from the config (re-run after every config change);
# --set overrides go into the world AND the generated wrapper (controller, person)
python3 scripts/make_corridor.py --from-config --human kinematic \
    --set robot.v_robot=1.2 --set robot.v_robot_limit=1.2      # example SIM-ONLY overrides
roslaunch moborobo_hri experiment_from_config.launch gui:=false   # Gazebo + robot + person + controller
# second terminal: schedule, then the full 30-walk session, unattended
python3 scripts/make_schedule.py 901 --synthetic --out data/SYNTHETIC_P901
python3 scripts/run_session.py 901 --sim --human kinematic        # -> data/SYNTHETIC_P901/
python3 analysis/compute_measures.py data/SYNTHETIC_P901 --out results/SYNTHETIC_P901
```

- In sim the robot pose is Gazebo ground truth, audio is `log` (events only), the person is the
  SIM-ONLY reactive kinematic person (`person_sim.*`, illustrative values) or the scripted actor
  (`--human actor`). Everything written is `SYNTHETIC_*`.
- With the shipped config (`v_robot` 0.80 < `person_sim.v_h` 1.0) every walk ends `no_trigger`;
  use overrides like the ones above to rehearse passes, and never report them as results.
- Safety-layer test: `roslaunch moborobo_hri experiment_from_config.launch person_mode:=step_into_path step_at_x:=3.0`.
- Details: [docs/reference/T4.md](docs/reference/T4.md), [T5](docs/reference/T5.md), [T6](docs/reference/T6.md).

### 4. Real robot session

Follow [docs/ROBOT_SETUP.md](docs/ROBOT_SETUP.md) step by step. In short (`RS` = the
`robot_session.sh` wrapper over ssh, defined there):

1. Deploy from the laptop: `powershell -ExecutionPolicy Bypass -File scripts\deploy_to_orin.ps1`
   (records the commit in `DEPLOYED.txt`).
2. Start roscore + motor stack (joystick menu) and the LiDAR driver; `RS check`.
3. Terminal A: `RS launch` (LiDAR tracker + pass controller; optional
   `audio_device:=plughw:...`, `set:="key=value ..."`).
4. Terminal B: `RS session <participant>` – E2 presses Enter per walk, enters the answers;
   `a` aborts. Wizard-of-Oz fallback: `trigger.mode=manual` on both, then `t`/space (robot
   walk: robot start, then message; catch walk: one press ends it). The runner refuses a
   controller audio device `default` (not the USB speaker) unless `--allow-default-device`, and
   refuses `--set` values that the controller would refuse per trial (safety envelope).
5. After the session: `scripts\deploy_to_orin.ps1 -PullData` → `data_from_robot\<time>\`.
   Participant data is never committed (`data/`, `video/` are git-ignored).

Safety: E3 holds the hardware e-stop; the F710 joystick (L1 or buttons 0–3) aborts any trial;
the software safety layer stops for the protected zone, stale or lost person, the wall margin,
a lost odometry pose and a missing LiDAR wall fix (`pose_unverified`); before the message the
robot stops approaching a participant who is past `trigger.max_person_x` or has stopped near
the goal (protocol §4, §8, ROBOT_SETUP §4).

### 5. Analysis

```bash
# phone video -> person track in log time (tracking/README.md; needs mediapipe, ffmpeg)
python tracking/calibrate.py --video video/P003_block1.mp4 --camera-xyz 7.4 0 2.0
python tracking/track_video.py --video video/P003_block1.mp4 --calib video/P003_block1_calibration.json
python tracking/sync.py --events data/P003/events.csv --video video/P003_block1.mp4 --track video/P003_block1_person_track.csv
# measures B1-B6, per-message means with bootstrap CIs, Intent - Action plot, pilot table
python analysis/compute_measures.py data/P003 --out results/P003
python analysis/compute_measures.py data --out results/pilot      # every session in data/
```

Default exclusion policy `measurement`: B1 is used whenever t0 exists and the track covers the
window, whatever the pass outcome (in the 1.75 m corridor the outcome depends on the response);
`--exclusion-policy valid_flag` gives the old rule as a sensitivity check. Placeholder-stimulus
walks are excluded from real sessions. Details: [docs/reference/T7.md](docs/reference/T7.md).

### 6. SYNTHETIC demo (pipeline check, not results)

```bash
bash scripts/demo_synthetic.sh offline --participant 901 --force   # no ROS (Windows Git Bash works)
bash scripts/demo_synthetic.sh gazebo  --participant 901 --force   # ROS Noetic + Gazebo 11 only
```

Pipeline: schedule → 30 walks → `analysis/compute_measures.py` →
`results/SYNTHETIC_demo_<mode>_P901/SYNTHETIC_pilot_summary.md` + `SYNTHETIC_*.png` +
`SYNTHETIC_measures_*.csv`; the session is `data/SYNTHETIC_P901/`. The script fails if an output
is missing or not labelled SYNTHETIC.

- `offline`: `scripts/demo_offline_session.py` steps the pass controller's own state machine
  (`PassStateMachine`) with an ideal unicycle robot and the SIM-ONLY `PersonSim`, and writes the
  session in the exact file formats; the "camera" track is the simulated position plus 1 cm noise.
  No physics, no sensor noise, no ROS timing: it does not replace the Gazebo rehearsal or the dry
  run.
- `gazebo`: generates the world, starts `experiment_from_config.launch` headless, runs
  `run_session.py --sim --human kinematic` (30 walks) and the analysis. **Not run yet** (no ROS
  on the development laptop).
- Both use SIM-ONLY overrides because the shipped config gives no pass:
  `robot.v_robot=1.2 robot.v_robot_limit=1.2 trigger.shift_start=trigger trigger.trigger_gap=2.5 person_sim.v_h=0.5`
  (`--shipped` uses the config as is; `-- KEY=VALUE ...` replaces them). They are recorded in
  `SYNTHETIC_session.json`.
- The synthetic B1 values only reflect the illustrative `person_sim` assumptions (e.g. the
  simulated reaction is locked to message onset, so with the longer A messages most of the shift
  happens before t0). They say nothing about real behaviour.

Offline run on 2026-12-08 (Windows, SYNTHETIC): 30 walks; robot outcomes completed 15,
safety_stop 9 (6 of the 8 P walks: the P response is small and random, and the 1.75 m corridor
needs ≥ 0.10 m of movement); 17 of 24 robot walks have B1; catch 6/6.

## Configuration

All parameters are in [config/experiment.yaml](config/experiment.yaml); **every key has a
comment** with its unit and meaning (a test checks this). Markers: `MEASURE` (replace with a
measurement), `SIM-ONLY` (illustrative, simulation only), `TEAM DECISION` (protocol §3).

| section | what |
|---|---|
| `corridor` | width 1.75, length/behind (walls −2.5 … 7.5), start line x = 0, goal line x = 5, tape spacing |
| `robot` | footprint 0.70 × 0.45, start pose, `v_robot` / `v_robot_limit` (measured; never hard-coded), acceleration and braking, pass offset, shift / return durations (2.5 s), `ahead_margin`, `stop_x`, wall margin, turn-rate limit, actuation lag (measure), control rate |
| `trigger` | `mode` auto (LiDAR) / manual (Wizard-of-Oz), `start_trigger_x`, `trigger_gap`, `shift_start`, `max_person_x` (4.4), stopped-person halt, catch end, timeouts |
| `safety` | protected zone (front / side / rear), max person age, joystick abort |
| `person` | radius 0.275 (used by the controller, the LiDAR tracker and B4) |
| `person_sim` | SIM-ONLY reactive person: speed, latency, response per message, wrong side, slowing |
| `audio` | mode (log / aplay), USB speaker device, manifest, volume note |
| `tracking` | RS-16 topic and mount, height band, clustering, wall fit |
| `robot_pose` | ground truth (sim) or odometry + wall correction (robot), wall-fix timeout |
| `session` | blocks, walks per block, code display time, data folder |
| `analysis` | person source, B1 window, B2–B6 thresholds, lane half width, bootstrap |

Overrides: `--set section.key=value` on every script (`run_session.py`, `make_corridor.py`,
sweeps, demo) and `set:="key=value ..."` on the launch files. They are recorded in
`session.json`. The controller refuses per-trial overrides of the safety envelope
(`trial_logic.PROTECTED_KEYS`, `safety.*`); `run_session.py` applies the same rule before the
first walk, so such values go on the controller launch (`set:=...`). Unknown keys are refused.

## Tests

```bash
python -m pytest -q          # no ROS needed; 637 passed, 1 xfailed on 2026-12-08 (Windows, Python 3.14)
```

The `xfail` is `test_shipped_config_gives_a_valid_pass_for_every_stimulus`: it documents that
the shipped config does not give a valid pass (protocol §3). Tests also check Python 3.8
syntax of the robot code, LF line endings, the executable bit of scripts in the git index, the
config comments, and that `CMakeLists.txt` / `package.xml` match the scripts.

---

## Gazebo corridor tools (original simulation setup)

These tools predate the study code and still work as before. They build a straight corridor
whose width you choose, with a Gazebo actor or a kinematic person, and the Moborobo.

- Corridor along +x, 10 m long by default (plus 1.5 m behind the start), **2.7 m wide by
  default** in these tools (the study corridor is 1.75 m: use `make_corridor.py --from-config`).
- The person is a Gazebo actor (walking or standing) facing +x, so the robot approaches
  from behind. An invisible collision cylinder follows the actor, so the lidar sees the
  person and contacts are detected.
- The robot's speed is limited by a velocity/acceleration limiter between your commands and the
  simulated drive. `corridor.launch` defaults to `max_v` 1.5 m/s (the original assumption); the
  experiment launch files take the limit from `robot.v_robot_limit` (currently 0.80, the real
  robot's software cap).

### Quick start

```bash
scripts/run.sh                                   # 2.7 m wide, person walking from x=4 at 1.0 m/s
scripts/run.sh --width 2.0 --human standing      # 2.0 m wide, person standing at x=4
scripts/run.sh --width 3.2 --human-x 6 -- max_v:=1.2 gui:=false
```

`run.sh` generates the world and then starts Gazebo. Arguments before `--` go to
`make_corridor.py`; arguments after it go to `roslaunch`.

In a second terminal, run the example test:

```bash
source setup.bash
scripts/approach_human.py --speed 1.5 --stop-dist 1.0
```

The example resets the simulation, drives along the centre line at up to `--speed`, and stops
`--stop-dist` metres (centre to centre) behind the person. It writes a CSV to `logs/`.

### Corridor and person: `scripts/make_corridor.py`

| option | default | |
|---|---|---|
| `--width` | 2.7 | wall-to-wall width (m); walls' inner faces at y = ±width/2 |
| `--length` | 10 | corridor length ahead of x = 0 (m) |
| `--behind` | 1.5 | corridor length behind x = 0 (m) |
| `--wall-height`, `--wall-thickness` | 2.0, 0.1 | |
| `--close-start`, `--close-end` | off | walls across the ends |
| `--human` | walking | `walking`, `standing`, `kinematic` (SIM-ONLY reactive person, T5) or `none` |
| `--human-x`, `--human-y` | 4.0, 0.0 | person's start position |
| `--human-speed` | 1.0 | walking speed (m/s) |
| `--human-delay` | 0 | seconds standing still before walking |
| `--human-end-x` | length − 0.5 | where the walk ends; the person then stands still |
| `--human-radius`, `--human-height` | 0.25, 1.7 | collision cylinder |
| `--from-config [PATH]` | off | take corridor, person and robot spawn from `config/experiment.yaml` and write `worlds/experiment.world` + `worlds/experiment_from_config.launch` |
| `--set KEY=VALUE` | | config overrides with `--from-config` (repeatable) |
| `--no-launch` | off | `--from-config` without the launch wrapper |
| `--out` | worlds/corridor.world | a `.yaml` with the same parameters is written next to it |

Red floor line at x = 0 (robot start in these tools), white lines every metre.

The person's walk runs on **simulation time** from t = 0. To start a test in sync with it,
call `/gazebo/reset_simulation`, as `approach_human.py` does by default. The reset puts the
robot back at its spawn pose and restarts the walk. Do not start Gazebo paused for this.

### Launch: `launch/corridor.launch`

| arg | default | |
|---|---|---|
| `world` | worlds/corridor.world | generated world |
| `gui` | true | |
| `robot_x`, `robot_y`, `robot_yaw` | 0, 0, 0 | spawn pose (facing +x) |
| `lidar` | 2d | `2d` planar lidar on `/scan`, `rs16` RS-16 cloud on `/rs_points`, `none` |
| `camera` | true | RGB camera on `/camera/image_raw` |
| `limiter` | true | `false` sends `cmd_vel` straight to the drive (no limits) |
| `max_v` | 1.5 | forward speed limit (m/s); original assumption, the real robot's cap is ~0.80 |
| `max_v_rev`, `max_w` | 0.5, 2.0 | reverse speed (m/s), turn rate (rad/s): placeholders |
| `acc_v`, `dec_v`, `acc_w` | 1.0, 1.5, 3.0 | m/s², m/s², rad/s²: placeholders |
| `wheel_torque` | 20 | drive plugin torque (Nm) |

`launch/experiment_sim.launch` (study rehearsal) and `launch/experiment_robot.launch` (real
robot) are documented in [docs/reference/T5.md](docs/reference/T5.md) and
[docs/ROBOT_SETUP.md](docs/ROBOT_SETUP.md).

### Topics and frames (simulation)

| topic | |
|---|---|
| `cmd_vel` | your commands (geometry_msgs/Twist) |
| `cmd_vel_limited` | limiter output, followed by the drive |
| `odom` | drive odometry (ground truth, `odometrySource` world); frames `odom` → `base_link` |
| `scan` | 360° planar lidar, 720 rays, 0.45–30 m, frame `laser_link` (0.62 m above `base_link`) |
| `/gazebo/model_states` | ground truth: `moborobo`, `human` (actor), `human_body` (its cylinder), `person_kinematic` |
| `/corridor/*` | rosparams: width, length, person trajectory |

The study topics (`/hri/*`, `/person_pose`, `/joy`) are in [docs/INTERFACES.md](docs/INTERFACES.md) §3.

### Notes

- **Speed limits.** The real robot's speed is measured by the team (`robot.v_robot`): the
  software cap is ~0.80 m/s (`max_motor_rpm` 1900), and ~0.55 m/s was measured at the 0.6 m/s
  joystick cap on 2026-12-07. The 1.5 m/s default of `corridor.launch` is the original
  assumption, not a measurement. Tested in simulation: a 3.0 m/s command gives 1.5 m/s after
  ~1.5 s (with `acc_v` 1.0).
- **Body copied as is.** The original description gives the right drive wheel 2 kg and the
  left 0.5 kg. Driving open loop at 1.5 m/s, the robot drifts ~4 cm sideways over 8 m.
- **Lidar.** The 2D lidar is a CPU ray sensor; it needs no GPU and sees collision shapes
  only. The person's collision cylinder is placed from the scripted trajectory and the sim
  clock. The actor's own reported pose can differ from it by up to ~0.25 m mid-walk
  (animation sway, update lag).
- **RS-16.** `lidar:=rs16` needs the `robosense_gazebo_plugins` package built and sourced.
  It sits at the original mounting height, inside the body mesh's top plate (0.57 m). That
  is why the planar lidar is mounted at 0.62 m instead.
