#!/usr/bin/env python3
"""Generate the corridor world: two straight walls along +x and a person.

Frame: the corridor runs along +x from x = 0 to x = --length, centred on
y = 0, so the walls' inner faces are at y = +-width/2.  It also extends
--behind metres behind x = 0 so the robot has room to start.  The robot is
spawned by the launch file (default x = 0, facing +x); the person stands or
walks ahead of it, facing +x as well, so the robot approaches from behind.

Writes the .world file and a .yaml with the same parameters (the launch file
loads it under /corridor, approach_human.py reads it).

  scripts/make_corridor.py                          # 10 m long, 2.7 m wide
  scripts/make_corridor.py --width 2.0 --human standing --human-x 6
  scripts/make_corridor.py --width 3.2 --human walking --human-speed 0.8

Experiment worlds (task T5, docs/INTERFACES.md section 1):

  scripts/make_corridor.py --from-config --human kinematic
  scripts/make_corridor.py --from-config config/experiment.yaml --human kinematic \
      --set corridor.width=2.0                      # same config overrides as the other scripts

--from-config takes width, length, behind and the floor tape (start line, goal line, cross
lines every corridor.tape_step_x, lateral ticks every corridor.tape_step_y on the walk section)
from config/experiment.yaml, so the Gazebo world frame IS the corridor frame (x = 0 at the
participant start line, +y = participant's left). Defaults then also come from the config:
person start = person_sim.start_x/y, person radius = person.radius, walking-actor speed =
person_sim.v_h and end = corridor.goal_x. Default output: worlds/experiment.world, plus
worlds/experiment.yaml and worlds/experiment_from_config.launch (a wrapper of
launch/experiment_sim.launch with the robot spawn pose robot.start_x/y and the sim drive limits
taken from the config):
  roslaunch moborobo_hri experiment_from_config.launch          # (after sourcing setup.bash)

--human kinematic spawns a plain model 'person_kinematic' (collision cylinder of radius
person.radius, capsule-like visual, no actor script) that scripts/person_model.py moves.
/corridor/human/mode is then 'none' (there is no actor; human_body_follower.py stays idle) and
the kinematic person is described under /corridor/person_kinematic.
Explicit options (--width, --human-x, ...) always win over the config.
"""
import argparse
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
DEFAULT_OUT = os.path.join(HERE, "..", "worlds", "corridor.world")
DEFAULT_OUT_CONFIG = os.path.join(HERE, "..", "worlds", "experiment.world")
DEFAULT_CONFIG = os.path.join(REPO, "config", "experiment.yaml")

# Legacy defaults (used when neither the option nor --from-config gives a value).
LEGACY = dict(width=2.7, length=10.0, behind=1.5, human_x=4.0, human_y=0.0, human_speed=1.0,
              human_radius=0.25)
LEGACY_ROBOT_WIDTH = 0.47


def box_link(name, x, y, z, sx, sy, sz, material):
    return f"""
      <link name="{name}">
        <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
        <collision name="collision">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>{material}</name>
          </script></material>
        </visual>
      </link>"""


def walls(a):
    x0, x1 = -a.behind, a.length
    lx = x1 - x0
    cx = 0.5 * (x0 + x1)
    off = 0.5 * a.width + 0.5 * a.wall_thickness   # wall centre, inner face at width/2
    h = a.wall_height
    links = [box_link("wall_left", cx, off, h / 2, lx, a.wall_thickness, h, "Gazebo/Grey"),
             box_link("wall_right", cx, -off, h / 2, lx, a.wall_thickness, h, "Gazebo/Grey")]
    span = a.width + 2 * a.wall_thickness
    if a.close_start:
        links.append(box_link("wall_start", x0 - a.wall_thickness / 2, 0, h / 2,
                              a.wall_thickness, span, h, "Gazebo/Grey"))
    if a.close_end:
        links.append(box_link("wall_end", x1 + a.wall_thickness / 2, 0, h / 2,
                              a.wall_thickness, span, h, "Gazebo/Grey"))
    # floor marks every metre along the corridor (visual only; experiment worlds use tape())
    for i, x in enumerate(range(0, int(a.length) + 1) if not a.tape else []):
        links.append(f"""
      <link name="mark_{i}">
        <pose>{x:.1f} 0 0.001 0 0 0</pose>
        <visual name="visual">
          <geometry><box><size>0.03 {a.width:.4f} 0.001</size></box></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/{'Red' if x == 0 else 'White'}</name>
          </script></material>
        </visual>
      </link>""")
    return f"""
    <model name="corridor">
      <static>true</static>{''.join(links)}
    </model>"""


def flat_mark(name, x, y, sx, sy, material):
    """Visual-only floor tape (no collision), 1 mm high."""
    return f"""
      <link name="{name}">
        <pose>{x:.4f} {y:.4f} 0.001 0 0 0</pose>
        <visual name="visual">
          <geometry><box><size>{sx:.4f} {sy:.4f} 0.001</size></box></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>{material}</name>
          </script></material>
        </visual>
      </link>"""


def tape_positions(lo, hi, step):
    """Multiples of ``step`` in [lo, hi] (rounded to mm)."""
    import math
    if step <= 0:
        return []
    k0, k1 = int(math.ceil(lo / step - 1e-9)), int(math.floor(hi / step + 1e-9))
    return [round(k * step, 3) for k in range(k0, k1 + 1)]


def tape(a):
    """Floor tape of the experiment (docs/EXPERIMENT_PROTOCOL.md section 5): start line (green),
    goal line (red), cross lines every tape_step_x (white) over the whole corridor and lateral
    ticks every tape_step_y (blue) on the cross lines of the walk section. Visual only."""
    t = a.tape
    links = []
    half = a.width / 2.0
    for x in tape_positions(-a.behind, a.length, t["step_x"]):
        if abs(x - t["start_x"]) < 1e-6 or abs(x - t["goal_x"]) < 1e-6:
            continue
        links.append(flat_mark("tape_x_%+.2f" % x, x, 0.0, 0.03, a.width, "Gazebo/White"))
    links.append(flat_mark("tape_start_line", t["start_x"], 0.0, 0.05, a.width, "Gazebo/Green"))
    links.append(flat_mark("tape_goal_line", t["goal_x"], 0.0, 0.05, a.width, "Gazebo/Red"))
    if t["step_y"] > 0:
        xs = [x for x in tape_positions(t["start_x"], t["goal_x"], t["step_x"])]
        for x in sorted(set(xs + [t["start_x"], t["goal_x"]])):
            for y in tape_positions(-half + 1e-3, half - 1e-3, t["step_y"]):
                links.append(flat_mark("tick_%+.2f_%+.2f" % (x, y), x, y, 0.08, 0.08,
                                       "Gazebo/Blue"))
    return f"""
    <model name="tape">
      <static>true</static>{''.join(links)}
    </model>"""


def person_kinematic(a):
    """Kinematic person moved by scripts/person_model.py: collision cylinder of --human-radius,
    capsule-like visual (cylinder + two spheres) and a small nose showing the heading. The model
    origin is on the floor at the person's centre."""
    r, h = a.human_radius, a.human_height
    body = max(h - 2 * r, 0.1)
    return f"""
    <model name="person_kinematic">
      <pose>{a.human_x:.4f} {a.human_y:.4f} 0 0 0 0</pose>
      <link name="body">
        <kinematic>true</kinematic>
        <gravity>false</gravity>
        <collision name="collision">
          <pose>0 0 {h / 2:.4f} 0 0 0</pose>
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="torso">
          <pose>0 0 {r + body / 2:.4f} 0 0 0</pose>
          <geometry><cylinder><radius>{r:.3f}</radius><length>{body:.3f}</length></cylinder></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Orange</name>
          </script></material>
        </visual>
        <visual name="cap_bottom">
          <pose>0 0 {r:.4f} 0 0 0</pose>
          <geometry><sphere><radius>{r:.3f}</radius></sphere></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Orange</name>
          </script></material>
        </visual>
        <visual name="cap_top">
          <pose>0 0 {h - r:.4f} 0 0 0</pose>
          <geometry><sphere><radius>{r:.3f}</radius></sphere></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Orange</name>
          </script></material>
        </visual>
        <visual name="nose">
          <pose>{r:.4f} 0 {h - r:.4f} 0 0 0</pose>
          <geometry><box><size>0.08 0.06 0.06</size></box></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Black</name>
          </script></material>
        </visual>
      </link>
    </model>"""


def human(a):
    """Gazebo actor: 'walking' along +x at --human-speed, or 'standing'."""
    if a.human in ("none", "kinematic"):
        return ""
    x, y = a.human_x, a.human_y
    if a.human == "standing":
        skin, anim = "stand.dae", "stand.dae"
        pts = [(0.0, x), (1e6, x)]
    else:
        skin, anim = "walk.dae", "walk.dae"
        x_end = a.human_end_x if a.human_end_x is not None else a.length - 0.5
        t_walk = max(x_end - x, 0.0) / a.human_speed
        pts = [(0.0, x)]
        if a.human_delay > 0:
            pts.append((a.human_delay, x))
        pts.append((a.human_delay + t_walk, x_end))
        # holds the end pose afterwards (trajectory does not loop)
        pts.append((a.human_delay + t_walk + 1e6, x_end))
    wps = "".join(f"""
          <waypoint><time>{t:.3f}</time><pose>{px:.4f} {y:.4f} 0 0 0 0</pose></waypoint>"""
                  for t, px in pts)
    return f"""
    <actor name="human">
      <skin><filename>{skin}</filename><scale>1.0</scale></skin>
      <animation name="{a.human}">
        <filename>{anim}</filename><scale>1.0</scale><interpolate_x>{'true' if a.human == 'walking' else 'false'}</interpolate_x>
      </animation>
      <script>
        <loop>false</loop>
        <delay_start>0</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="{a.human}">{wps}
        </trajectory>
      </script>
    </actor>"""


def human_body(a):
    """Invisible kinematic cylinder at the person's place.  The actor itself has
    no collision, so lidars (CPU ray) and contacts would miss it;
    human_body_follower.py keeps this body on the actor's pose."""
    if a.human in ("none", "kinematic"):
        return ""
    r, h = a.human_radius, a.human_height
    return f"""
    <model name="human_body">
      <pose>{a.human_x:.4f} {a.human_y:.4f} {h / 2:.4f} 0 0 0</pose>
      <link name="body">
        <kinematic>true</kinematic>
        <gravity>false</gravity>
        <collision name="collision">
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        </collision>
        <visual name="visual">
          <transparency>1.0</transparency>
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>
        </visual>
      </link>
    </model>"""


def world(a):
    return f"""<?xml version="1.0"?>
<!-- generated by scripts/make_corridor.py: width {a.width} m, length {a.length} m,
     human {a.human} at x={a.human_x} y={a.human_y} -->{a.header_extra}
<sdf version="1.6">
  <world name="corridor">
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <gui>
      <camera name="user_camera">
        <pose>{-a.behind - 3:.2f} 0 4.5 0 0.55 0</pose>
      </camera>
    </gui>{walls(a)}{tape(a) if a.tape else ''}{human(a)}{human_body(a)}{person_kinematic(a) if a.human == 'kinematic' else ''}
  </world>
</sdf>
"""


def load_cfg(a):
    """Experiment config (with --set overrides) or None."""
    if a.from_config is None and not (a.human == "kinematic" and a.human_radius is None):
        return None
    sys.path.insert(0, os.path.join(REPO, "src"))
    from hearing_pass.config import load_config, parse_set_args
    return load_config(a.from_config or DEFAULT_CONFIG, overrides=parse_set_args(a.set))


def resolve(a, ap):
    """Fill options left at None: explicit option > config (--from-config) > legacy default."""
    cfg = load_cfg(a)
    fc = a.from_config is not None
    g = (lambda k: float(cfg.get_path(k))) if cfg is not None else None
    if fc:
        if a.width is None:
            a.width = g("corridor.width")
        if a.behind is None:
            a.behind = g("corridor.behind")
        if a.length is None:
            # config length = whole usable corridor [-behind, length - behind]; here = ahead of x=0
            a.length = g("corridor.length") - g("corridor.behind")
        if a.human_x is None:
            a.human_x = g("person_sim.start_x")
        if a.human_y is None:
            a.human_y = g("person_sim.start_y")
        if a.human_speed is None:
            a.human_speed = g("person_sim.v_h")
        if a.human_end_x is None and a.human == "walking":
            a.human_end_x = g("corridor.goal_x")
    if a.human_radius is None and cfg is not None and (fc or a.human == "kinematic"):
        a.human_radius = g("person.radius")
    for k, v in LEGACY.items():
        if getattr(a, k) is None:
            setattr(a, k, v)
    a.tape = None
    a.header_extra = ""
    a.robot_width = LEGACY_ROBOT_WIDTH
    if fc:
        a.tape = dict(start_x=g("corridor.start_x"), goal_x=g("corridor.goal_x"),
                      step_x=g("corridor.tape_step_x"), step_y=g("corridor.tape_step_y"))
        a.robot_width = g("robot.width")
        a.header_extra = ("\n<!-- corridor frame from %s%s: x = 0 at the participant start line, "
                          "+y = participant's left; tape start x=%g goal x=%g -->"
                          % (os.path.relpath(cfg.path, REPO).replace(os.sep, "/"),
                             (" with overrides " + " ".join(a.set)) if a.set else "",
                             a.tape["start_x"], a.tape["goal_x"]))
    if a.out is None:
        a.out = DEFAULT_OUT_CONFIG if fc else DEFAULT_OUT
    return cfg


def launch_path_expr(path):
    """$(find moborobo_hri)/... for files inside the package, else the absolute path."""
    rel = os.path.relpath(os.path.abspath(path), REPO)
    if not rel.startswith(".."):
        return "$(find moborobo_hri)/" + rel.replace(os.sep, "/")
    return os.path.abspath(path).replace(os.sep, "/")


def launch_wrapper(a, cfg, world_path):
    """Wrapper of launch/experiment_sim.launch with every config-derived value filled in."""
    from hearing_pass.person_sim import sim_launch_values
    # Robot spawn (robot.start_x/y) and sim drive limits (cmd_vel_limiter): top speed =
    # robot.v_robot_limit, acceleration = robot.acc_v, deceleration = robot.dec_emergency (the
    # hardest braking the controller asks for), turn rate = robot.max_w. The controller does its
    # own rate limiting below these. One table for all of them: person_sim.SIM_LAUNCH_FROM_CONFIG.
    fixed = [("world", launch_path_expr(world_path)), ("human", a.human),
             ("config", launch_path_expr(cfg.path)), ("robot_yaw", "0.0")]
    fixed += [(k, "%g" % v) for k, v in sim_launch_values(cfg)]
    passed = [("gui", "true"), ("lidar", "2d"), ("camera", "false"), ("controller", "true"),
              ("person_mode", "normal"), ("step_at_x", ""), ("start_delay_s", "1.0"),
              ("seed_base", "0"), ("audio_mode", "log"), ("set", " ".join(a.set))]
    lines = ['<?xml version="1.0"?>',
             "<!-- GENERATED by scripts/make_corridor.py (from-config mode): do not edit;",
             "     regenerate after changing config/experiment.yaml.  Values from %s%s -->"
             % (os.path.relpath(cfg.path, REPO).replace(os.sep, "/"),
                (" with overrides " + " ".join(a.set)) if a.set else ""),
             "<launch>"]
    for k, v in passed:
        lines.append('  <arg name="%s" default="%s" />' % (k, v))
    lines.append('  <include file="$(find moborobo_hri)/launch/experiment_sim.launch">')
    for k, v in fixed:
        lines.append('    <arg name="%s" value="%s" />' % (k, v))
    for k, _ in passed:
        lines.append('    <arg name="%s" value="$(arg %s)" />' % (k, k))
    lines += ["  </include>", "</launch>", ""]
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--width", type=float, default=None, help="wall-to-wall width, m (default 2.7)")
    ap.add_argument("--length", type=float, default=None,
                    help="corridor length ahead of x=0, m (default 10; --from-config: "
                         "corridor.length - corridor.behind)")
    ap.add_argument("--behind", type=float, default=None, help="corridor length behind x=0, m (default 1.5)")
    ap.add_argument("--wall-height", type=float, default=2.0)
    ap.add_argument("--wall-thickness", type=float, default=0.1)
    ap.add_argument("--close-start", action="store_true", help="wall across the start end")
    ap.add_argument("--close-end", action="store_true", help="wall across the far end")
    ap.add_argument("--human", choices=("walking", "standing", "kinematic", "none"), default="walking",
                    help="walking/standing: animated actor (+ invisible collision body); "
                         "kinematic: model 'person_kinematic' moved by person_model.py")
    ap.add_argument("--human-x", type=float, default=None, help="person's start x, m (default 4)")
    ap.add_argument("--human-y", type=float, default=None, help="person's y, m (default 0, centre line)")
    ap.add_argument("--human-speed", type=float, default=None, help="walking speed, m/s (default 1.0)")
    ap.add_argument("--human-delay", type=float, default=0.0, help="seconds standing before walking")
    ap.add_argument("--human-end-x", type=float, default=None, help="where the walk ends (default length-0.5)")
    ap.add_argument("--human-radius", type=float, default=None,
                    help="radius of the person's collision cylinder, m (default 0.25; kinematic "
                         "or --from-config: person.radius)")
    ap.add_argument("--human-height", type=float, default=1.7)
    ap.add_argument("--from-config", nargs="?", const=DEFAULT_CONFIG, default=None, metavar="PATH",
                    help="take the corridor, tape and person defaults from the experiment config "
                         "(default config/experiment.yaml)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="config override (repeatable), e.g. --set corridor.width=2.0")
    ap.add_argument("--no-launch", action="store_true",
                    help="--from-config: do not write the <name>_from_config.launch wrapper")
    ap.add_argument("--out", default=None,
                    help="world file (yaml written next to it; default worlds/corridor.world, "
                         "--from-config: worlds/experiment.world)")
    a = ap.parse_args()
    if a.set and a.from_config is None and a.human != "kinematic":
        ap.error("--set needs --from-config")
    try:
        cfg = resolve(a, ap)
    except Exception as e:  # ConfigError, missing keys
        ap.error("config: %s" % e)

    if a.width <= a.robot_width:
        ap.error("width must exceed the robot's %g m body width" % a.robot_width)
    if abs(a.human_y) > a.width / 2 - a.human_radius:
        ap.error("human_y puts the person into a wall")
    if a.human == "walking" and a.human_speed <= 0:
        ap.error("human_speed must be > 0")
    if a.tape and not (-a.behind <= a.tape["start_x"] < a.tape["goal_x"] <= a.length):
        ap.error("tape start/goal lines outside the corridor")

    out = os.path.abspath(a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", newline="\n") as f:
        f.write(world(a))
    actor_mode = "none" if a.human == "kinematic" else a.human
    meta = dict(width=a.width, length=a.length, behind=a.behind, wall_height=a.wall_height,
                wall_thickness=a.wall_thickness, close_start=a.close_start, close_end=a.close_end,
                human=dict(mode=actor_mode, x=a.human_x, y=a.human_y, speed=a.human_speed,
                           delay=a.human_delay, radius=a.human_radius, height=a.human_height,
                           end_x=(a.human_end_x if a.human_end_x is not None else a.length - 0.5)))
    if a.human == "kinematic":
        meta["human_mode"] = "kinematic"
        meta["person_kinematic"] = dict(model="person_kinematic", x=a.human_x, y=a.human_y,
                                        radius=a.human_radius, height=a.human_height,
                                        driver="scripts/person_model.py")
    launch_out = None
    if a.tape:
        meta["frame"] = "corridor"
        meta["config"] = os.path.relpath(cfg.path, REPO).replace(os.sep, "/")
        meta["config_set"] = list(a.set)
        meta["tape"] = dict(a.tape)
        meta["robot_spawn"] = dict(x=float(cfg.get_path("robot.start_x")),
                                   y=float(cfg.get_path("robot.start_y")), yaw=0.0)
        if not a.no_launch:
            launch_out = os.path.splitext(out)[0] + "_from_config.launch"
            with open(launch_out, "w", newline="\n") as f:
                f.write(launch_wrapper(a, cfg, out))
    with open(os.path.splitext(out)[0] + ".yaml", "w", newline="\n") as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    print(f"wrote {out}")
    print(f"corridor x {-a.behind:.1f} .. {a.length:.1f} m, inner walls at y = +-{a.width / 2:.3f} m; "
          f"human {a.human} at ({a.human_x}, {a.human_y})")
    if a.tape:
        print("tape: start line x=%g, goal line x=%g, cross lines every %g m, ticks every %g m; "
              "robot spawn x=%g y=%g" % (a.tape["start_x"], a.tape["goal_x"], a.tape["step_x"],
                                         a.tape["step_y"], meta["robot_spawn"]["x"],
                                         meta["robot_spawn"]["y"]))
    if launch_out:
        print(f"wrote {launch_out}")
        print("run: roslaunch moborobo_hri %s" % os.path.basename(launch_out))


if __name__ == "__main__":
    main()
