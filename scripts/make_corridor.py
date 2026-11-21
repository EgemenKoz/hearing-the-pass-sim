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
"""
import argparse
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUT = os.path.join(HERE, "..", "worlds", "corridor.world")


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
    # floor marks every metre along the corridor (visual only)
    for i, x in enumerate(range(0, int(a.length) + 1)):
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


def human(a):
    """Gazebo actor: 'walking' along +x at --human-speed, or 'standing'."""
    if a.human == "none":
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
    if a.human == "none":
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
     human {a.human} at x={a.human_x} y={a.human_y} -->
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
    </gui>{walls(a)}{human(a)}{human_body(a)}
  </world>
</sdf>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--width", type=float, default=2.7, help="wall-to-wall width, m (default 2.7)")
    ap.add_argument("--length", type=float, default=10.0, help="corridor length ahead of x=0, m (default 10)")
    ap.add_argument("--behind", type=float, default=1.5, help="corridor length behind x=0, m (default 1.5)")
    ap.add_argument("--wall-height", type=float, default=2.0)
    ap.add_argument("--wall-thickness", type=float, default=0.1)
    ap.add_argument("--close-start", action="store_true", help="wall across the start end")
    ap.add_argument("--close-end", action="store_true", help="wall across the far end")
    ap.add_argument("--human", choices=("walking", "standing", "none"), default="walking")
    ap.add_argument("--human-x", type=float, default=4.0, help="person's start x, m (default 4)")
    ap.add_argument("--human-y", type=float, default=0.0, help="person's y, m (default 0, centre line)")
    ap.add_argument("--human-speed", type=float, default=1.0, help="walking speed, m/s (default 1.0)")
    ap.add_argument("--human-delay", type=float, default=0.0, help="seconds standing before walking")
    ap.add_argument("--human-end-x", type=float, default=None, help="where the walk ends (default length-0.5)")
    ap.add_argument("--human-radius", type=float, default=0.25,
                    help="radius of the person's collision cylinder, m (default 0.25)")
    ap.add_argument("--human-height", type=float, default=1.7)
    ap.add_argument("--out", default=DEFAULT_OUT, help="world file (yaml written next to it)")
    a = ap.parse_args()

    if a.width <= 0.47:
        ap.error("width must exceed the robot's 0.47 m body width")
    if abs(a.human_y) > a.width / 2 - a.human_radius:
        ap.error("human_y puts the person into a wall")
    if a.human == "walking" and a.human_speed <= 0:
        ap.error("human_speed must be > 0")

    out = os.path.abspath(a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as f:
        f.write(world(a))
    meta = dict(width=a.width, length=a.length, behind=a.behind, wall_height=a.wall_height,
                wall_thickness=a.wall_thickness, close_start=a.close_start, close_end=a.close_end,
                human=dict(mode=a.human, x=a.human_x, y=a.human_y, speed=a.human_speed,
                           delay=a.human_delay, radius=a.human_radius, height=a.human_height,
                           end_x=(a.human_end_x if a.human_end_x is not None else a.length - 0.5)))
    with open(os.path.splitext(out)[0] + ".yaml", "w") as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    print(f"wrote {out}")
    print(f"corridor x {-a.behind:.1f} .. {a.length:.1f} m, inner walls at y = +-{a.width / 2:.3f} m; "
          f"human {a.human} at ({a.human_x}, {a.human_y})")


if __name__ == "__main__":
    main()
