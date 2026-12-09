#!/usr/bin/env bash
# Bench test of the real-robot code on a PRIVATE ROS master (port 11411), inside the robot's
# moborobo_nav container. Nothing reaches the motor stack (which listens on the real master,
# port 11311): /cmd_vel goes to a simulated robot in tools/robot_bench.py.
#
#   docker exec moborobo_nav bash /root/catkin_ws/src/hearing_the_pass/tools/robot_bench.sh [scenarios]
#
# Starts roscore -p 11411, launch/experiment_robot.launch (real tracker + pass controller,
# audio_mode log), runs the scenarios, then stops everything it started.
# SET="trigger.shift_start=trigger trigger.trigger_gap=2.5" ... passes config overrides to the launch.
set -u
REPO="$(cd "$(dirname "$0")/.." && pwd)"
OUT=/tmp/hthp_bench
mkdir -p "$OUT"
source /opt/ros/noetic/setup.bash
[ -f /root/catkin_ws/devel/setup.bash ] && source /root/catkin_ws/devel/setup.bash
source "$REPO/setup.bash"
export ROS_MASTER_URI=http://localhost:11411
export ROS_HOSTNAME=localhost
unset ROS_IP
export ROS_LOG_DIR="$OUT/roslog"
PIDS=()
cleanup() {
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
    sleep 3
    for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null; done
}
trap cleanup EXIT
roscore -p 11411 > "$OUT/roscore.log" 2>&1 &
PIDS+=($!)
for i in $(seq 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
roslaunch -p 11411 moborobo_hri experiment_robot.launch audio_mode:=log ${SET:+set:="$SET"} > "$OUT/launch.log" 2>&1 &
PIDS+=($!)
SC=${1:-}
python3 "$REPO/tools/robot_bench.py" --out "$OUT" ${SC:+--scenarios "$SC"}
RC=$?
echo "--- pass_controller / tracker warnings and errors (launch.log) ---"
grep -E "WARN|ERROR|refus|Traceback" "$OUT/launch.log" | sed 's/\x1b\[[0-9;]*m//g' | sort | uniq -c | sort -rn | head -25
exit $RC
