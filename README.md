# moborobo_hri_corridor

Gazebo setup for an HRI study: a Moborobo drives up behind a person in a straight
corridor whose width you choose. ROS Noetic, Gazebo 11.

- Corridor along +x, 10 m long by default (plus 1.5 m behind the start), **2.7 m wide by
  default**, both adjustable.
- The person is a Gazebo actor (walking or standing) facing +x, so the robot approaches
  from behind. An invisible collision cylinder follows the actor, so the lidar sees the
  person and contacts are detected.
- The robot's speed is capped at the real Moborobo's **1.5 m/s** by a velocity/acceleration
  limiter between your commands and the simulated drive.

## Setup

No catkin build is needed; the repo is the ROS package `moborobo_hri`.

```bash
source setup.bash        # ROS Noetic + adds this repo to ROS_PACKAGE_PATH
```

Dependencies (all standard Noetic packages): `gazebo_ros`, `gazebo_plugins`, `xacro`,
`robot_state_publisher`. You can also clone the repo into a catkin workspace's `src/`
and build it there instead.

## Quick start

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

## Corridor and person: `scripts/make_corridor.py`

| option | default | |
|---|---|---|
| `--width` | 2.7 | wall-to-wall width (m); walls' inner faces at y = ±width/2 |
| `--length` | 10 | corridor length ahead of x = 0 (m) |
| `--behind` | 1.5 | corridor length behind x = 0 (m) |
| `--wall-height`, `--wall-thickness` | 2.0, 0.1 | |
| `--close-start`, `--close-end` | off | walls across the ends |
| `--human` | walking | `walking`, `standing` or `none` |
| `--human-x`, `--human-y` | 4.0, 0.0 | person's start position |
| `--human-speed` | 1.0 | walking speed (m/s) |
| `--human-delay` | 0 | seconds standing still before walking |
| `--human-end-x` | length − 0.5 | where the walk ends; the person then stands still |
| `--human-radius`, `--human-height` | 0.25, 1.7 | collision cylinder |
| `--out` | worlds/corridor.world | a `.yaml` with the same parameters is written next to it |

Red floor line at x = 0 (robot start), white lines every metre.

The person's walk runs on **simulation time** from t = 0. To start a test in sync with it,
call `/gazebo/reset_simulation`, as `approach_human.py` does by default. The reset puts the
robot back at its spawn pose and restarts the walk. Do not start Gazebo paused for this.

## Launch: `launch/corridor.launch`

| arg | default | |
|---|---|---|
| `world` | worlds/corridor.world | generated world |
| `gui` | true | |
| `robot_x`, `robot_y`, `robot_yaw` | 0, 0, 0 | spawn pose (facing +x) |
| `lidar` | 2d | `2d` planar lidar on `/scan`, `rs16` RS-16 cloud on `/rs_points`, `none` |
| `camera` | true | RGB camera on `/camera/image_raw` |
| `limiter` | true | `false` sends `cmd_vel` straight to the drive (no limits) |
| `max_v` | 1.5 | forward speed limit (m/s), real robot |
| `max_v_rev`, `max_w` | 0.5, 2.0 | reverse speed (m/s), turn rate (rad/s): placeholders |
| `acc_v`, `dec_v`, `acc_w` | 1.0, 1.5, 3.0 | m/s², m/s², rad/s²: placeholders |
| `wheel_torque` | 20 | drive plugin torque (Nm) |

### Topics and frames

| topic | |
|---|---|
| `cmd_vel` | your commands (geometry_msgs/Twist) |
| `cmd_vel_limited` | limiter output, followed by the drive |
| `odom` | drive odometry (ground truth, `odometrySource` world); frames `odom` → `base_link` |
| `scan` | 360° planar lidar, 720 rays, 0.45–30 m, frame `laser_link` (0.62 m above `base_link`) |
| `/gazebo/model_states` | ground truth: `moborobo`, `human` (actor), `human_body` (its cylinder) |
| `/corridor/*` | rosparams: width, length, person trajectory |

## Files

```
description/   robot xacro (body, wheels, casters, meshes copied from the original moborobo
               description; drive plugin and sensors parameterised here)
launch/        corridor.launch
scripts/       make_corridor.py, run.sh, cmd_vel_limiter.py, human_body_follower.py,
               approach_human.py (example)
worlds/        generated worlds (corridor.world = defaults)
```

## Notes

- **Speed limits.** Only 1.5 m/s is a known figure for the real robot. The other limits are
  placeholders; set them once the specs are known. Tested in simulation: a 3.0 m/s command
  gives 1.5 m/s after ~1.5 s (with `acc_v` 1.0).
- **Body copied as is.** The original description gives the right drive wheel 2 kg and the
  left 0.5 kg. Driving open loop at 1.5 m/s, the robot drifts ~4 cm sideways over 8 m.
- **Lidar.** The 2D lidar is a CPU ray sensor; it needs no GPU and sees collision shapes
  only. The person's collision cylinder is placed from the scripted trajectory and the sim
  clock. The actor's own reported pose can differ from it by up to ~0.25 m mid-walk
  (animation sway, update lag).
- **RS-16.** `lidar:=rs16` needs the `robosense_gazebo_plugins` package built and sourced.
  It sits at the original mounting height, inside the body mesh's top plate (0.57 m). That
  is why the planar lidar is mounted at 0.62 m instead.
