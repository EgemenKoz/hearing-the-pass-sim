#!/bin/bash
# Run ONE client command against a headless Gazebo rehearsal, all inside one container:
#   roslaunch (background, output -> log file) -> wait until ready -> client -> clean shutdown.
#
#   docker/sim.sh docker/in_sim.sh [options] -- CLIENT [ARGS...]
#
# Options:
#   --launch "FILE [arg:=v ...]"  roslaunch arguments after the package name
#                                 (default "experiment_from_config.launch gui:=false")
#   --log FILE                    roslaunch output (default logs/in_sim_<time>_<pid>.log)
#   --ready-timeout S             wall seconds to wait for readiness (default 180)
#   --nodes "a b"                 ROS nodes that must be up (default "/pass_controller /person_model
#                                 /cmd_vel_limiter"); "" = none
#   --models "a b"                Gazebo models that must exist (default "moborobo person_kinematic")
#   --no-rtf                      do not sample the real-time factor
#
# Ready = roslaunch alive, /clock advancing, /gazebo/reset_simulation present, the nodes
# registered and the models in /gazebo/model_states.  While the client runs, the real-time
# factor (sim seconds / wall seconds from /clock) is sampled every 5 s into <log>.rtf.
# Exit code = the client's (124 = not ready in time, 125 = roslaunch died before the client).
# Must run INSIDE the container (docker/sim.sh sources setup.bash first).
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LAUNCH="experiment_from_config.launch gui:=false"
LOG=""
READY_TIMEOUT=180
NODES="/pass_controller /person_model /cmd_vel_limiter"
MODELS="moborobo person_kinematic"
RTF=1
while [ $# -gt 0 ]; do
    case "$1" in
        --launch) LAUNCH="$2"; shift ;;
        --log) LOG="$2"; shift ;;
        --ready-timeout) READY_TIMEOUT="$2"; shift ;;
        --nodes) NODES="$2"; shift ;;
        --models) MODELS="$2"; shift ;;
        --no-rtf) RTF=0 ;;
        --) shift; break ;;
        -h|--help) sed -n '2,22p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "in_sim.sh: unknown option $1" >&2; exit 2 ;;
    esac
    shift
done
[ $# -gt 0 ] || { echo "in_sim.sh: no client command (after --)" >&2; exit 2; }
command -v roslaunch >/dev/null 2>&1 || { echo "in_sim.sh: no roslaunch (run via docker/sim.sh)" >&2; exit 2; }
[ -n "$LOG" ] || { mkdir -p "$REPO/logs"; LOG="$REPO/logs/in_sim_$(date +%Y%m%d_%H%M%S)_$$.log"; }
mkdir -p "$(dirname "$LOG")"

echo "[in_sim] roslaunch moborobo_hri $LAUNCH  (log: $LOG)"
# shellcheck disable=SC2086
setsid roslaunch moborobo_hri $LAUNCH >"$LOG" 2>&1 &
LAUNCH_PID=$!
RTF_PID=""

stop_all() {
    [ -n "$RTF_PID" ] && kill "$RTF_PID" 2>/dev/null
    if kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "[in_sim] stopping roslaunch"
        kill -INT "$LAUNCH_PID" 2>/dev/null
        for _ in $(seq 1 40); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.5; done
        kill -TERM "$LAUNCH_PID" 2>/dev/null
    fi
    # gzserver sometimes outlives roslaunch's SIGINT
    pkill -TERM -x gzserver 2>/dev/null; sleep 0.5; pkill -KILL -x gzserver 2>/dev/null
    pkill -KILL -x rosmaster 2>/dev/null
    wait "$LAUNCH_PID" 2>/dev/null
}
trap 'stop_all; exit 130' INT TERM

sim_now() { python3 - <<'PY' 2>/dev/null
import rospy, sys
from rosgraph_msgs.msg import Clock
rospy.init_node("in_sim_clock", anonymous=True, disable_signals=True)
try:
    m = rospy.wait_for_message("/clock", Clock, timeout=3.0)
    print("%.3f" % m.clock.to_sec())
except Exception:
    sys.exit(1)
PY
}

T0=$(date +%s)
ready=0
why="roslaunch starting"
while [ $(( $(date +%s) - T0 )) -lt "$READY_TIMEOUT" ]; do
    kill -0 "$LAUNCH_PID" 2>/dev/null || { echo "[in_sim] roslaunch died, see $LOG" >&2; tail -n 30 "$LOG" >&2; stop_all; exit 125; }
    sleep 1
    nodes=$(rosnode list 2>/dev/null) || { why="no ROS master yet"; continue; }
    miss=""
    for n in $NODES; do echo "$nodes" | grep -qx "$n" || miss="$miss $n"; done
    [ -z "$miss" ] || { why="nodes missing:$miss"; continue; }
    rosservice list 2>/dev/null | grep -qx /gazebo/reset_simulation || { why="no /gazebo/reset_simulation"; continue; }
    if [ -n "$MODELS" ]; then
        names=$(timeout 5 rostopic echo -n 1 /gazebo/model_states/name 2>/dev/null) || { why="no /gazebo/model_states"; continue; }
        miss=""
        for m in $MODELS; do echo "$names" | grep -q "$m" || miss="$miss $m"; done
        [ -z "$miss" ] || { why="models missing:$miss"; continue; }
    fi
    a=$(sim_now) || { why="no /clock"; continue; }
    sleep 1
    b=$(sim_now) || { why="no /clock"; continue; }
    python3 -c "import sys; sys.exit(0 if float('$b') > float('$a') else 1)" || { why="/clock not advancing"; continue; }
    ready=1; break
done
if [ "$ready" != 1 ]; then
    echo "[in_sim] NOT READY after ${READY_TIMEOUT}s: $why (log: $LOG)" >&2
    tail -n 40 "$LOG" >&2
    stop_all; exit 124
fi
echo "[in_sim] ready after $(( $(date +%s) - T0 )) s wall"

if [ "$RTF" = 1 ]; then
    python3 "$REPO/docker/rtf_probe.py" --period 5 >"$LOG.rtf" 2>&1 &
    RTF_PID=$!
fi

echo "[in_sim] client: $*"
C0=$(date +%s.%N)
"$@"
RC=$?
C1=$(date +%s.%N)
echo "[in_sim] client exit code $RC after $(python3 -c "print('%.1f' % ($C1 - $C0))") s wall"
if [ "$RTF" = 1 ]; then
    kill "$RTF_PID" 2>/dev/null; wait "$RTF_PID" 2>/dev/null; RTF_PID=""
    echo "[in_sim] real-time factor: $(tail -n 1 "$LOG.rtf")  (samples: $LOG.rtf)"
fi
stop_all
trap - INT TERM
exit "$RC"
