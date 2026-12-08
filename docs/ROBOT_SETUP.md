# Real robot setup: LiDAR tracker, robot launch, speed test, deployment

Step by step for the real-robot day. Protocol: docs/EXPERIMENT_PROTOCOL.md (v8). Contract:
docs/INTERFACES.md. Nothing in this repo talks to the robot unless you run the commands below.

This section covers the code that runs the study on the real MOBOROBO. The robot uses the same
pass controller, session runner and config as the Gazebo rehearsal. Only the sources change:

| | Gazebo rehearsal | Real robot |
|---|---|---|
| Robot pose | Gazebo ground truth (`sim_truth`) | `/odom`, reset at trial start, plus the LiDAR wall fit (`/hri/wall_pose`) |
| Person | kinematic person or actor | RS-16 LiDAR → `lidar_person_tracker.py` → `/person_pose` (frame `base_link`) |
| Audio | `log` (events only) | `aplay` on the USB speaker |
| Drive | `cmd_vel_limiter.py` | `/cmd_vel` → `kinematics_node` → Roboteq (INTERFACES §5) |
| Launch | `experiment_sim.launch` | `experiment_robot.launch` (this task) |

### Files

| file | what it does |
|---|---|
| `src/hearing_pass/lidar.py` | The ROS-free tracker; it is the part with unit tests. It does: PointCloud2 / LaserScan decoding; the LiDAR → `base_link` transform; the height band; removal of self-hits; the wall fit, which gives the robot's `y`/`yaw` in the corridor with a quality score; grid Euclidean clustering; and selection of the person with gating. |
| `scripts/lidar_person_tracker.py` | The rospy node. It subscribes to `tracking.cloud_topic` (or `tracking.scan_topic`), `/hri/state` and `/hri/events`. It publishes `/person_pose` and `/hri/wall_pose`, and prints one diagnostic line per second. |
| `launch/experiment_robot.launch` | Starts the tracker and `pass_controller.py` (person `topic`, pose `odom`, audio `aplay`). It does **not** start roscore, the motor stack or the LiDAR driver. |
| `scripts/measure_robot_speed.py` | Measures the real top speed, acceleration and stopping distance. It is careful by design: it asks for confirmation, stops on any joystick button, and has limits. |
| `scripts/deploy_to_orin.ps1` | Run on the laptop. It copies the runtime files to the Orin, and `-PullData` copies data back. |
| `scripts/robot_session.sh` | Run inside the container. It sets up ROS and runs `check`, `launch`, `session`, `tracker`, `speed`, `sound` or `shell`. |

On the Orin the repo lives at `~/moborobo_orin_nav/src/hearing_the_pass` (host). Inside the
`moborobo_nav` container the same folder is `/root/catkin_ws/src/hearing_the_pass`. The ROS
package name is `moborobo_hri`. `setup.bash` adds the package to `ROS_PACKAGE_PATH`, so no
catkin build is needed. In the commands below, `RS` means:

```
ssh -t moborobot@192.168.137.251 docker exec -it moborobo_nav bash /root/catkin_ws/src/hearing_the_pass/scripts/robot_session.sh
```

> **Feasibility first (docs/EXPERIMENT_PROTOCOL.md §3).** With the shipped config
> (`v_robot` 0.80, robot start x = −2.0, `start_trigger_x` 1.0, `trigger_gap` 2.0,
> `shift_start: message_end`, `safety.front` 0.8) the pass controller never completes a pass
> with a usable B1, at any walking speed 0.3–1.2 m/s and any robot speed 0.6–1.5 m/s
> (`scripts/controller_sweep.py`, model estimate). A normal walker (~1.0 m/s) is never caught
> (outcome `no_trigger`); slower walkers are reached by the front protected zone before the
> robot shifts (`safety_stop`). With `trigger.shift_start: trigger` only walking at ≤ 0.4–0.5 m/s
> fits. The code handles all of this (the outcome is logged, the robot brakes and stops), but
> the team has to choose the parameters (protocol §3.6) and re-run
> `python scripts/controller_sweep.py --v-robot <measured>` before the dry run.

> **Field facts 2026-12-07.** With the joystick capped at 0.6 m/s the robot was measured at
> **~0.55 m/s**. At higher speed the **right wheel stopped intermittently** with no Roboteq fault
> flags (FF=0, FS=0, FM=0:0; motor 25.2 V; temperatures 30 / 26 °C), consistent with the earlier
> diagnosis of a loose connection in the right motor power path. Fix it first (power off; check
> the right motor phase / hall / driver connectors), then re-measure the speed (§1.4). **No
> participants before that.**

### 1. Once, before the study days

**1.1 Deploy** (laptop, repo root, robot on the `moborobot` hotspot, Orin `192.168.137.251`):

```powershell
powershell -ExecutionPolicy Bypass -File scripts\deploy_to_orin.ps1 -DryRun   # what would happen
powershell -ExecutionPolicy Bypass -File scripts\deploy_to_orin.ps1
```

The script does the following:

- copies `src/ scripts/ launch/ config/ stimuli/ package.xml CMakeLists.txt setup.bash`;
- removes stale runtime files and leaves `data/` and `logs/` alone;
- forces LF line endings and makes the scripts executable;
- if the container is running, compiles every `.py` file with the robot's Python 3.8 and runs
  `validate` on the config;
- writes `DEPLOYED.txt`, which records the git commit and whether there were uncommitted changes.

Redeploy after every change to the config or the code. Every session must run the same,
recorded version.

**1.2 Start the robot side.** Power on the robot (Orin, motor power, e-stop released; see
`C:\Users\ali\moborobot-docs\README.md`). Then:

- Laptop: `C:\Users\ali\moborobot-docs\scripts\moborobo.ps1` menu **[1] Joystick**. This starts
  roscore and the motor stack.
- LiDAR: `ssh -t moborobot@192.168.137.251 ~/mrun.sh lidar`, or the menu's single-part start.
- Optional: `~/mrun.sh foxglove` to watch the topics.
- **Never use [2] Autonomous / `~/mrun.sh gmapping` during the study.** `move_base` also publishes
  `/cmd_vel`.

Check everything with `RS check`. It shows:

- Python and numpy versions;
- whether the files compile;
- config warnings;
- whether `/odom`, `/rslidar_points` and `/joy` are present, and their rates (`/odom` ~27 Hz,
  `/rslidar_points` ~10 Hz);
- the publishers on `/cmd_vel` (only `joy_to_vel_node` before launch);
- the `aplay -L` list.

**1.3 LiDAR mounting** (`tracking.lidar_*` in `config/experiment.yaml`). `base_link` here is
the **centre of the robot footprint, on the floor**: x forward, y left, z up.

1. Measure, with a tape:
   - `lidar_x` / `lidar_y`: the position of the LiDAR's optical centre from the footprint centre;
   - `lidar_z`: the height of the LiDAR's optical centre above the floor;
   - `lidar_yaw`: the rotation of the LiDAR's x axis from the robot's forward direction
     (rad, CCW +).

   If the LiDAR is visibly tilted, set `tracking.lidar_pitch` / `lidar_roll` (in the config
   since the T9 integration, default 0).
2. Put the robot on the corridor centre line, facing down the corridor (y = 0, yaw = 0). Then run
   `RS tracker` (the tracker alone; Ctrl+C to stop). The 1 Hz line must show `wall y≈+0.00
   yaw≈0.0deg W=1.75` with `q` > 0.8.
   - If the yaw is off by a constant, correct `lidar_yaw`.
   - If `W` is not ≈ 1.75, check `corridor.width`.
   - Move the robot 0.30 m to the left and check that `y` reads +0.30 (sign check).
3. A team member stands still at known tape marks: 1, 2, 3 and 4 m in front of the robot, on the
   centre line and 0.3 m left and right of it, then **beside** the robot at the pass offset
   (robot at y = -0.50, person at y = +0.15 / +0.25). Compare with the `person (x, y)` value of
   the 1 Hz line, which also shows the raw cluster centroid.
   - `/person_pose` is the body **centre**, not the centroid of the LiDAR points. The LiDAR only
     sees the side of the body that faces it, so the raw centroid lies ~0.2 m towards the robot.
     The pass controller treats the point as the centre of a circle of `person.radius`, so the
     raw centroid would count the body twice and stop the robot (false `safety_stop`) for a
     participant who moved over by 0.15-0.25 m. That would select trials on B1.
   - Default `centre_method` `surface`: centre = near surface of the cluster along the sensor
     ray (10th percentile of the depth) + `person.radius`. The controller's person circle then
     touches the measured surface, whatever the body shape. For a cylinder of `person.radius`
     it is exact (synthetic tests: < 5 cm).
   - On a real body the centre can still be off (from behind the back is flatter than the
     circle: x reads up to ~0.1 m long). If the dry run shows a consistent error, set a
     calibrated offset instead: `RS tracker _centre_offset:=<m>` (centroid + offset along the
     ray; passing it selects `centre_method` `offset`) and check it at the marks.
   - For the study, a calibrated offset goes into the config as `tracking.person_centre_offset`
     (optional key, documented as a comment in `config/experiment.yaml`; it selects the
     `offset` method), so it is recorded in `session.json`. Without it the method is `surface`.
   - The per-trial trigger and safety checks use this estimate. B1 comes from the camera.

**1.4 Robot speed** (`robot.v_robot`, `acc_v`, `dec_v`). Only roscore and the motor stack may be
running; the launch must not be running. You need ≥ 5 m of free corridor ahead, and E3 at the
e-stop.

```
RS speed --speed 0.5 --distance 2.0 --dry-run                  # plan only, no motion
RS speed --speed 0.5 --distance 2.0                            # gentle first run (type YES)
RS speed --speed 0.8 --distance 3.0                            # at the current software cap
RS speed --speed 1.0 --distance 3.0 --i-understand             # shows where the drive saturates
RS speed --speed 0.8 --distance 3.0 --stop step                # robot's own braking distance
```

- Each run writes `logs/speed_<time>_v.._d...csv`: odometry and commanded speed at
  `robot.control_rate`.
- Each run prints the cruise speed (second half of the cruise), the 10–90 % acceleration and the
  stopping distance.
- Repeat each setting 3 times and note the results in `notes.md`.
- Set `robot.v_robot` to a speed the robot reaches **reliably** (cruise mean minus a margin) and
  `robot.v_robot_limit` ≥ that. Set `acc_v` / `dec_v` to what was measured.
- The real drive chain is `/cmd_vel` → `kinematics_node`. That node scales the speed so that no
  wheel exceeds `max_motor_rpm` **1900**, i.e. ~0.80 m/s with a wheel radius of 0.1 m and 25:1
  gearing. After that come the Roboteq (`MXRPM` 2000 ≈ 0.84 m/s, serial watchdog 1 s) and `/odom`.
- Going faster requires raising `max_motor_rpm` in `kinematics_node` and, beyond ~0.84 m/s, the
  Roboteq `MXRPM`. That is a hardware/safety decision for the team. This code never changes it.
- The joystick's 0.6 m/s cap applies only to `joy_to_vel_node`.

**1.5 USB speaker.**

1. Plug the speaker into the Orin.
2. Run `RS check` and look for the card in the `aplay -L` list (e.g. `plughw:CARD=Device,DEV=0`).
   If `aplay` is missing from the container, install `alsa-utils` there (one-off, needs internet).
3. Set `audio.aplay_device` in the config (recommended: session.json, `RS check`, `RS sound` and
   the runner all read it). The launch argument `audio_device:=...` also works, but then the
   speaker check below must be given the same device: `AUDIO_DEVICE=<dev> RS sound`
   (`robot_session.sh sound` plays on `$AUDIO_DEVICE`, else `audio.aplay_device`; it never sees
   the launch argument).
4. Play a test sound with `RS sound` (the sync chime) or `RS sound /root/catkin_ws/src/hearing_the_pass/stimuli/<file>.wav`.
   It must come from the robot's USB speaker. A robot session refuses to start when the
   controller plays on `default` (most likely the HDMI output on the Orin, where `aplay` exits 0
   with no sound): `run_session.py --allow-default-device` overrides this only after you checked
   that `default` IS the speaker (recorded in session.json).
5. Set the volume with `alsamixer` / `amixer -c <card> sset PCM <n>%` inside the container.
6. Measure dB(A) at 2 m once with a sound-level app, and record the value and the mixer setting
   (`audio.volume_note`, `notes.md`). Keep it fixed for all sessions.
7. The Orin has no `sound_play`, so only `aplay` works.
8. The recorded messages replace the `PLACEHOLDER_*` files (T3). The controller warns while
   placeholders are in use.

### 2. Every study day

1. Close the corridor (1.75 m wide, ~10 m long; measurement section x = 0 → 5 m).
2. Check the tape marks (start line, goal line, 1 m crosses, 0.5 m lateral ticks).
3. Fix the phone camera on its tripod (tracking/, T8) and do not move it during a session.
   The robot's front reaches x ≈ 7.15 m on the centre line at `robot.stop_x` 6.8: keep the
   tripod (and E1) beyond that, or lower `stop_x`.
4. Start the robot side (1.2) and run `RS check`.
5. Terminal A: `RS launch`.
   - Optional args: `audio_device:=plughw:...` and `set:="robot.v_robot=0.75"`. Use the same
     `--set` values in run_session.
   - The tracker prints a 1 Hz line, and the controller reports that it is ready.
6. Schedule (once per participant, on the Orin, because the runner reads `data/P###/` there):
   `RS shell`, then `cd /root/catkin_ws/src/hearing_the_pass && python3 scripts/make_schedule.py <participant>`
   (the schedule is seeded by the participant ID, so it is identical to one made on the laptop;
   check with `python3 scripts/run_session.py <participant> --dry-run`).
7. Terminal B: `RS session <participant>` (run_session.py, T6; see docs/reference/T6.md).
   - E2 presses Enter for each walk.
   - Keys: `a` = abort.
   - Answers are entered after each walk.
8. Data is written to `data/P###/` on the Orin. Afterwards, on the laptop, run
   `scripts\deploy_to_orin.ps1 -PullData`, which copies it to `data_from_robot\<time>\`.
   Participant data must never be committed.

**Wizard-of-Oz fallback** (use it if the LiDAR person estimate is unreliable). Use the same
setting for the whole session and note it in `notes.md`.

- Run `RS launch set:="trigger.mode=manual"` and
  `RS session <P> --set trigger.mode=manual`.
- Robot walk: E2 presses `t` or space: the first press starts the robot, the second plays the
  message.
- Catch walk: one press of `t` / space ENDS the walk (`catch_done`) when the participant stands
  at the goal line (the runner prints this hint for catch walks). With the LiDAR person estimate
  the catch walk also ends by itself at the goal; without one (`person_source:=none`) the press
  is the only way, otherwise the walk runs into `trigger.trial_timeout_s` and is logged as an
  invalid `timeout`.
- The tracker keeps running for the safety layer and the wall fit.
- Without any person estimate: `RS launch person_source:=none set:="trigger.mode=manual"`. In
  that case the safety layer has no person; only E3 and the joystick protect the participant.
  The tracker still runs (for the wall fit): robot walks are refused without a recent wall fix
  (`robot_pose.wall_correction`). If the LiDAR itself does not work:
  `RS launch tracker:=false person_source:=none set:="trigger.mode=manual robot_pose.wall_correction=false"`
  (odometry-only lateral pose; place the robot very carefully, a 1° heading error is ~9 cm at
  x = 5 m).

### 3. Dry run (after any change to the robot, corridor or config)

Run 10 passes per side with a team member walking the protocol pace, through `run_session.py`
with a test participant ID. Check in the logs:

- The message triggers within ±15 cm / ±0.2 s of `trigger_gap` (`trigger` event `gap`).
- The lateral spread of the robot path is < 5 cm.
- The left and right passes are mirror images.
- The 1 Hz tracker line shows `person` on every scan while the walker is in the corridor.
- A safety stop works: someone steps in front of the robot.
- A joystick abort works: press L1 during a pass and the trial ends with `abort` / `joystick`, the
  controller goes silent on `/cmd_vel`, and the joystick drives.
- The hardware e-stop works.

### 4. Safety roles and stop paths

- **E3** holds the hardware e-stop at all times and does nothing else. The e-stop is independent
  of all software.
- **Joystick**: L1 (`buttons[4]`) or any of `buttons[0..3]` sends the controller to ABORT. It
  brakes at `dec_emergency`, streams zeros for 0.5 s, then goes silent. Holding L1 then drives
  with the joystick (`joy_to_vel_node` only publishes while L1 is held).
- **Software**: the safety layer stops the robot when:
  - the person is inside the protected zone (`safety.*`);
  - the person estimate is older than `max_person_age_s`;
  - the person is lost;
  - a robot corner comes within `wall_margin_min / 2` of a wall (`wall_margin`; the robot turns
    back parallel to the walls while it brakes);
  - the odometry is older than `~odom_timeout_s` (0.25 s; keep it above two `/odom` periods,
    `rostopic hz /odom`) (`pose_lost`);
  - no LiDAR wall fix arrived for `robot_pose.wall_fix_timeout_s` (`pose_unverified`). A robot
    walk is also refused at the request without a recent wall fix.

  Before the approach the robot also stops (outcome `no_trigger`, no message) when the
  participant is past `trigger.max_person_x` (4.4 m) or has stopped at or after
  `trigger.stopped_halt_x` (4.0 m), so a participant standing at the goal is never caught up with.

  In run_session, `a` or Ctrl+C aborts. `measure_robot_speed.py` stops on any joystick button,
  Ctrl+C, SIGTERM or SIGHUP: zero command, wait for rest (max 2 s), then a 0.5 s stream of zeros.
  It runs with `disable_signals=True`, because rospy's own Ctrl+C handler closes the publisher
  before the zeros can go out. A second Ctrl+C skips the wait but still sends the zeros. Any
  other ROS shutdown sends the zeros from a `rospy.on_shutdown` hook.
- If a node crashes, the Roboteq serial watchdog (1 s) stops the motors once commands stop
  arriving. Do not rely on it: E3 stops the robot.
- The narrow corridor matters here. With `offset` 0.50 m, a person on the centre line is 0.0 m
  from the robot's side. The robot only passes after the person has moved over by
  `safety.side`; otherwise the trial ends in `safety_stop`. This is by design (protocol §3,
  LIB.md).

### 5. Tracker details and options

The full pipeline is in the `lidar.py` docstring.

- Clouds are processed at `tracking.rate`.
- Wall fit:
  - It starts from a global search (yaw ± `wall_yaw_search`, any y), so it works at the pass
    offset and when the odometry is off. `wall_yaw_search` is the pass path's largest heading
    + 10° (at least 20°; 35° with the shipped config), so the robot's heading on the shift /
    return is always inside it.
  - It is published as JSON with the scan stamp (`/hri/wall_pose`); the controller applies the
    correction against its own pose at that stamp, so the 0.1-0.2 s scan latency does not drag
    the yaw estimate back while the robot turns.
  - Both walls are fitted as parallel lines: `y = −(o_L + o_R)/2`, which does not depend on the
    nominal width.
  - Quality is the product of four scores: point count, residual (5 cm scale), width match
    (±15 cm) and parallelism (5°).
  - It is published when the quality is ≥ `wall_q_min` (0.5).
- Wall exclusion uses the lateral pose from the first of these that is available:
  1. the wall fit of the same scan;
  2. the `/hri/state` robot pose during a trial;
  3. the last good wall fit (≤ 1 s old);
  4. the nominal pose (0, 0).
- Person selection:
  - With a live track: the nearest candidate within 0.6 m (+1 m/s × time unmatched) of the
    predicted position. No update (the track coasts, nothing is published, the controller stops
    on a stale / lost person) when a second candidate is within `ambiguity_margin` (0.2 m) of
    the best distance, or when the best candidate is more than `max_jump_away` (0.35 m) farther
    from the robot than predicted (a switch to a bin, door frame or second person beyond the
    participant would make the robot believe the participant is further ahead).
  - Without a track: the nearest candidate ahead of the robot within 4 m. During a trial the
    candidate must also have corridor x ≤ `start_trigger_x` + 0.5, so E1 beyond the goal is
    never acquired.
  - The track is reset at every `trial_start`, so every trial acquires the participant the same
    way. Between trials (controller IDLE) the track is dropped before every scan, so the
    controller's start-placement check measures the participant on the start line (nearest
    person-sized cluster ahead), not whatever the track was locked on.
  - The track is dropped after 1 s unmatched.
  - Only measured positions are published, never predictions.
- Corridor rules: nobody except the participant may be between the robot and the goal. E1 stands
  beyond the goal; E3 stands behind the robot or at the wall.

Tracker private params (`_name:=value`):

- `config`, `set`, `cloud_topic`, `scan_topic`, `rate`, `frame_id`, `state_topic`,
  `events_topic`;
- the mount: `lidar_x/_y/_z/_yaw/_pitch/_roll`;
- the config tracking keys;
- `max_range`, `self_margin`, `min_cluster_size`, `min_height_span`, `centre_method`
  (`surface` / `offset` / `centroid`), `centre_offset`, `near_percentile`,
  `gate_radius`, `gate_growth`, `max_coast_s`, `acquire_max_range`, `acquire_x_margin`,
  `wall_q_min`, `wall_x_range`, `wall_band`, `min_wall_points`, `pose_max_age_s`,
  `ambiguity_margin`, `max_jump_away`, `wall_yaw_search` (rad).

In the sim with the 2-D laser:

```
rosrun moborobo_hri lidar_person_tracker.py _scan_topic:=/scan _lidar_x:=0.005 _lidar_z:=<laser height above floor>
```

Processing takes ~9 ms per synthetic 28 k-point scan on the laptop. The 1 Hz line shows the time
on the Orin.

### 6. Tests

`python -m pytest -q tests/test_lidar.py tests/test_lidar_node.py tests/test_measure_robot_speed.py tests/test_script_modes.py`
runs without ROS. The tests cover:

- PointCloud2 parsing: x, y, z, intensity float32 with padding; organised clouds with row padding
  and NaN; big-endian float64;
- LaserScan conversion and the mount transform;
- clustering;
- the wall fit, which recovers y/yaw within 2 cm / 1° for 5 poses including the pass offset, and
  also with one wall or a wrong width;
- the tracker: person between the walls, centre offset, bystander beyond the window, gating
  against a bystander, wide clusters, self-hits, robot at the pass offset;
- the person centre: < 5 cm from the true centre of a `person.radius` cylinder for 21 pass
  positions (robot at y = -0.5, person at y = 0.15 / 0.25 / 0.35, beside / ahead / behind), and
  the controller's protected-zone test on the estimate agrees with the test on the true position
  (the raw centroid fails 11 of the 21); also at 3.8 m and with 2 cm noise; method selection from
  config and params;
- the tracker node with stub `rospy`: private params, `/person_pose` at the body centre, the
  1 Hz line;
- `measure_robot_speed.py`: limits, ramp plan, analysis, and the stop paths with a fake `rospy`
  that closes its publishers on shutdown as rospy does (Ctrl+C, Ctrl+C twice, joystick,
  external shutdown): the last commands that go out are ≥ 9 zeros;
- a Python 3.8 syntax check of the robot files;
- the git index mode (100755) of every `scripts/` file with a shebang.

The node was also smoke-tested on this laptop with stub `rospy`/message modules, using a
synthetic cloud through `on_cloud`, `/hri/state` and `trial_start`. That is not a test on the
robot.

### Contract notes (decisions where the contract was silent or ambiguous)

1. `base_link` is defined as the robot footprint centre on the floor, so that the person point
   and `robot.length/width` share one origin. `tracking.lidar_z` is the height above the floor.
   If the robot's own TF `base_link` differs, measure the mount from the footprint centre anyway.
2. `/person_pose.point.z` = 0. A message is published only for an actual measurement in that
   scan. When there is none, the controller's 0.3 s age check takes over.
3. The `/hri/state` robot pose is ignored while `state == "IDLE"`, because between trials the
   odometry pose has not been reset yet.
4. Optional config keys are read if present: `tracking.lidar_pitch`, `tracking.lidar_roll`
   (default 0), `tracking.person_centre_method` (default `surface`) and
   `tracking.person_centre_offset` (when present, the method defaults to `offset`). Since the T9
   integration `lidar_pitch` / `lidar_roll` are in the YAML (0.0); the two centre keys are
   documented there as comments, because adding `person_centre_method: surface` would stop a
   later `person_centre_offset` from selecting `offset` automatically.
5. Tracker tuning values that are not in the config are listed in `TrackerParams` with defaults,
   can be overridden as private params, and are logged at start-up. Examples: gate 0.6 m,
   acquisition 4 m / `start_trigger_x` + 0.5, wall quality scales.
6. `deploy_to_orin.ps1` also copies `package.xml`, `CMakeLists.txt` and `setup.bash`, which
   roslaunch needs. The `.ps1` file is CRLF, as `.gitattributes` requires (`*.ps1 eol=crlf`).
   Unpacking runs inside the container as root, then the files are handed back to the host user
   with `chown`.
7. `measure_robot_speed.py` limits:
   - without `--i-understand`: ≤ 3 m, ≤ `robot.v_robot_limit`, acc/dec ≤ 1 m/s²;
   - never above 5 m, 1.5 m/s or 2 m/s².

   Distance is the odometry travel projected on the start heading. The CSV goes to `logs/`, which
   is not one of the §4 files.
8. The pass-controller params used in the launch are `config`, `set`, `sim`, `person_source`,
   `robot_pose_source`, `audio_mode` and `audio_device`, taken from the `pass_controller.py`
   docstring (T4). Wall correction is on via `robot_pose.wall_correction` in the config.
9. `/person_pose` is the body centre (INTERFACES: "person position"; the controller treats it as
   the centre of a `person.radius` circle). The tracker reads `person.radius` from the config
   for the `surface` method, so the tracker and the controller use the same body model.
   Acquisition range and the acquisition window now use the centre too (~0.2 m farther than
   the old centroid).
10. `measure_robot_speed.py` signal handling: `disable_signals=True` plus its own handlers for
    SIGINT / SIGTERM / SIGHUP (first signal = brake to zero like a joystick abort; second
    Ctrl+C = skip the wait), a thread-safe command gate that turns every later command into 0
    once the zero stream starts, and a `rospy.on_shutdown` hook for any other shutdown path.
