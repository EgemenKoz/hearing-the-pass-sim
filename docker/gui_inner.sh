#!/bin/bash
# Container-side helper of docker/gui.sh (do not call directly; gui.sh runs it with
# `docker exec` after sourcing setup.bash).  Subcommands:
#   prepare N_PART CAM_POSE W H   world + launch wrapper + schedule for the SYNTHETIC demo, gui.ini
#   launch  N_PART LOG            roslaunch (headless gzserver; the GUI client is started separately)
#   ready   TIMEOUT               wait until the sim is up and /clock advances
#   gzclient MODE LOG             MODE = dri | nvidia | software
#   renderer                      print the GL renderer the running/last gzclient used
#   stop                          SIGINT roslaunch, then make sure nothing is left
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO" || exit 2
# SIM-ONLY demo overrides (README "SYNTHETIC demo"): with the shipped config the robot
# (0.8 m/s) never catches the walker, so there would be nothing to see.
DEMO_SET=(--set robot.v_robot=1.2 --set robot.v_robot_limit=1.2 --set trigger.shift_start=trigger
          --set trigger.trigger_gap=2.5 --set person_sim.v_h=0.5)
cmd="${1:-}"; shift || true
case "$cmd" in
prepare)
    part="$1"; cam="$2"; w="$3"; h="$4"
    mkdir -p "$ROS_HOME/log" "$HOME/.gazebo"
    printf '[geometry]\nx=40\ny=40\nwidth=%s\nheight=%s\n' "$w" "$h" > "$HOME/.gazebo/gui.ini"
    world="worlds/p${part}_experiment.world"
    python3 scripts/make_corridor.py --from-config --human kinematic "${DEMO_SET[@]}" --out "$world" || exit 1
    # fixed elevated view down the corridor (this world file is generated for the demo only)
    python3 - "$world" "$cam" <<'PY' || exit 1
import re, sys
p, cam = sys.argv[1], sys.argv[2]
s = open(p).read()
s2, n = re.subn(r'(<camera name="user_camera">\s*<pose>)[^<]*(</pose>)', r'\g<1>%s\g<2>' % cam, s, count=1)
if n != 1:
    sys.exit("gui_inner: no <gui><camera name=user_camera><pose> in %s" % p)
open(p, "w").write(s2)
print("[gui] camera pose in %s: %s" % (p, cam))
PY
    sdir="data/SYNTHETIC_P${part}"
    if ! ls "$sdir"/SYNTHETIC_schedule_P"${part}".csv >/dev/null 2>&1; then
        python3 scripts/make_schedule.py "$part" --synthetic --out "$sdir" || exit 1
    fi
    ;;
launch)
    part="$1"; log="$2"
    exec roslaunch moborobo_hri "p${part}_experiment_from_config.launch" gui:=false >"$log" 2>&1
    ;;
ready)
    timeout_s="${1:-180}"
    sim_now() { python3 - <<'PY' 2>/dev/null
import rospy, sys
from rosgraph_msgs.msg import Clock
rospy.init_node("gui_clock", anonymous=True, disable_signals=True)
try:
    print("%.3f" % rospy.wait_for_message("/clock", Clock, timeout=3.0).clock.to_sec())
except Exception:
    sys.exit(1)
PY
    }
    t0=$(date +%s); why="roslaunch starting"
    while [ $(( $(date +%s) - t0 )) -lt "$timeout_s" ]; do
        pgrep -f "roslaunch moborobo_hri" >/dev/null || { echo "[gui] roslaunch is not running" >&2; exit 125; }
        sleep 1
        nodes=$(rosnode list 2>/dev/null) || { why="no ROS master yet"; continue; }
        miss=""
        for n in /pass_controller /person_model /cmd_vel_limiter; do echo "$nodes" | grep -qx "$n" || miss="$miss $n"; done
        [ -z "$miss" ] || { why="nodes missing:$miss"; continue; }
        rosservice list 2>/dev/null | grep -qx /gazebo/reset_simulation || { why="no /gazebo/reset_simulation"; continue; }
        names=$(timeout 5 rostopic echo -n 1 /gazebo/model_states/name 2>/dev/null) || { why="no /gazebo/model_states"; continue; }
        miss=""
        for m in moborobo person_kinematic; do echo "$names" | grep -q "$m" || miss="$miss $m"; done
        [ -z "$miss" ] || { why="models missing:$miss"; continue; }
        a=$(sim_now) || { why="no /clock"; continue; }
        sleep 1
        b=$(sim_now) || { why="no /clock"; continue; }
        python3 -c "import sys; sys.exit(0 if float('$b') > float('$a') else 1)" || { why="/clock not advancing"; continue; }
        echo "[gui] simulation ready after $(( $(date +%s) - t0 )) s"; exit 0
    done
    echo "[gui] NOT READY after ${timeout_s}s: $why" >&2; exit 124
    ;;
gzclient)
    mode="$1"; log="$2"
    rm -f "$HOME/.gazebo/ogre.log"
    export QT_X11_NO_MITSHM=1
    case "$mode" in
        software) export LIBGL_ALWAYS_SOFTWARE=1 ;;
        nvidia)   export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia ;;
        dri)      ;;
    esac
    # __name: gazebo_ros' gzclient registers a ROS node; under the default name "gazebo" it would
    # replace gzserver's node (no /clock, no /gazebo services). Same name as empty_world.launch.
    exec rosrun gazebo_ros gzclient __name:=gazebo_gui >"$log" 2>&1
    ;;
renderer)
    grep -m1 "GL_RENDERER" "$HOME/.gazebo/ogre.log" 2>/dev/null | sed 's/.*GL_RENDERER = //' || true
    ;;
stop)
    pkill -INT -f "rtf_probe.py" 2>/dev/null
    pkill -INT -f "scripts/run_session.py" 2>/dev/null
    pkill -TERM -x gzclient 2>/dev/null
    if pgrep -f "roslaunch moborobo_hri" >/dev/null; then
        pkill -INT -f "roslaunch moborobo_hri"
        for _ in $(seq 1 40); do pgrep -f "roslaunch moborobo_hri" >/dev/null || break; sleep 0.5; done
        pkill -TERM -f "roslaunch moborobo_hri" 2>/dev/null
    fi
    pkill -TERM -x gzserver 2>/dev/null; sleep 0.5
    pkill -KILL -x gzserver 2>/dev/null; pkill -KILL -x gzclient 2>/dev/null; pkill -KILL -x rosmaster 2>/dev/null
    exit 0
    ;;
*)  echo "gui_inner.sh: unknown subcommand '$cmd'" >&2; exit 2 ;;
esac
