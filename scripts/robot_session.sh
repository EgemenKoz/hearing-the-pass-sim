#!/usr/bin/env bash
# robot_session.sh - run the Hearing the Pass study code INSIDE the robot's ROS container.
#
# Sources ROS Noetic + /root/catkin_ws/devel/setup.bash + this repo's setup.bash (package
# moborobo_hri, no catkin build needed), sets ROS_MASTER_URI / ROS_IP like ~/mrun.sh, then:
#
#   robot_session.sh check                   environment + topics + speaker + config check (no motion)
#   robot_session.sh launch [roslaunch args]  experiment_robot.launch (tracker + pass controller)
#   robot_session.sh session <P> [args]       run_session.py <participant> ... (needs "launch")
#   robot_session.sh console [--offset M]     operator test console: t / l / r / b / h / x / a keys
#   robot_session.sh tracker [_param:=v ...]  LiDAR tracker only (mounting check, dry run)
#   robot_session.sh speed --speed V --distance D [...]   measure_robot_speed.py (moves the robot!)
#   robot_session.sh sound [file.wav]         play a WAV on audio.aplay_device (volume check)
#   robot_session.sh shell                    bash with the same environment
#
# From the laptop (one command per Windows Terminal tab):
#   ssh -t moborobot@192.168.137.251 docker exec -it moborobo_nav \
#       bash /root/catkin_ws/src/hearing_the_pass/scripts/robot_session.sh launch
# roscore, motor and LiDAR must already run (moborobo.ps1 [1] joystick + ~/mrun.sh lidar).
# Docs: docs/ROBOT_SETUP.md

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MASTER_IP="${MOBOROBOT_IP:-192.168.137.251}"

# same rule as ~/mrun.sh (the container image may carry an old ROS_MASTER_URI);
# MOBOROBOT_KEEP_ROS_ENV=1 keeps the caller's ROS_MASTER_URI / ROS_IP
if [ "${MOBOROBOT_KEEP_ROS_ENV:-0}" != 1 ]; then
    if (ip -4 -o addr show 2>/dev/null || hostname -I 2>/dev/null) | grep -qw "${MASTER_IP}"; then
        ROS_ADDR="$MASTER_IP"
    else
        ROS_ADDR=127.0.0.1
        echo "[robot_session] $MASTER_IP not on this machine -> ROS on 127.0.0.1" >&2
    fi
    export ROS_MASTER_URI="http://${ROS_ADDR}:11311" ROS_IP="$ROS_ADDR"
fi
unset ROS_HOSTNAME
export PYTHONUNBUFFERED=1
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
[ -f /root/catkin_ws/devel/setup.bash ] && source /root/catkin_ws/devel/setup.bash
# shellcheck disable=SC1091
source "$REPO/setup.bash"
chmod +x "$REPO"/scripts/*.py "$REPO"/scripts/*.sh 2>/dev/null || true

cfg_get() {   # cfg_get section.key  -> value from config/experiment.yaml
    python3 - "$REPO" "$1" <<'PY'
import sys
sys.path.insert(0, sys.argv[1] + "/src")
from hearing_pass.config import load_config
print(load_config().get_path(sys.argv[2], ""))
PY
}

cmd="${1:-help}"
[ $# -gt 0 ] && shift

case "$cmd" in
    check)
        echo "== repo: $REPO"
        echo "== ROS_MASTER_URI=$ROS_MASTER_URI ROS_IP=${ROS_IP:-}"
        python3 - "$REPO" <<'PY'
import sys, py_compile, glob
repo = sys.argv[1]
sys.path.insert(0, repo + "/src")
import numpy
print("python %s, numpy %s" % (sys.version.split()[0], numpy.__version__))
bad = 0
for f in sorted(glob.glob(repo + "/src/hearing_pass/*.py") + glob.glob(repo + "/scripts/*.py")):
    try:
        py_compile.compile(f, doraise=True)
    except py_compile.PyCompileError as e:
        bad += 1
        print("COMPILE ERROR", e)
print("compiled OK" if not bad else "%d file(s) do not compile with this Python" % bad)
from hearing_pass.config import load_config, validate
cfg = load_config()
try:
    for w in validate(cfg):
        print("config WARNING:", w)
    print("config OK: v_robot %.2f (limit %.2f), corridor %.2f m, lidar z %.2f, audio %s/%s" % (
        cfg.get_path("robot.v_robot"), cfg.get_path("robot.v_robot_limit"),
        cfg.get_path("corridor.width"), cfg.get_path("tracking.lidar_z"),
        cfg.get_path("audio.mode"), cfg.get_path("audio.aplay_device")))
except Exception as e:
    print("config ERROR:", e)
PY
        echo "== rospack: $(rospack find moborobo_hri 2>&1)"
        if rostopic list >/dev/null 2>&1; then
            for t in /odom /rslidar_points /joy /cmd_vel; do
                if rostopic list 2>/dev/null | grep -qx "$t"; then echo "topic $t: present"; else echo "topic $t: MISSING"; fi
            done
            echo "== /cmd_vel publishers (only joy_to_vel_node expected before launch):"
            rostopic info /cmd_vel 2>/dev/null | sed -n '/Publishers/,/Subscribers/p'
            echo "== rates (3 s):"
            timeout 4 rostopic hz /rslidar_points 2>/dev/null | grep -m1 "average rate" || echo "/rslidar_points: no messages"
            timeout 4 rostopic hz /odom 2>/dev/null | grep -m1 "average rate" || echo "/odom: no messages"
        else
            echo "roscore not reachable at $ROS_MASTER_URI (start it with moborobo.ps1 / ~/mrun.sh roscore)"
        fi
        echo "== audio devices (aplay -L, first 30 lines); config audio.aplay_device = $(cfg_get audio.aplay_device)"
        if command -v aplay >/dev/null; then aplay -L 2>&1 | head -30; else echo "aplay NOT installed (apt install alsa-utils)"; fi
        ;;
    launch)
        exec roslaunch moborobo_hri experiment_robot.launch "$@"
        ;;
    console)
        exec python3 "$REPO/scripts/operator_console.py" "$@"
        ;;
    session)
        [ -f "$REPO/scripts/run_session.py" ] || { echo "scripts/run_session.py missing" >&2; exit 2; }
        exec python3 "$REPO/scripts/run_session.py" "$@"
        ;;
    tracker)
        exec python3 "$REPO/scripts/lidar_person_tracker.py" "$@"
        ;;
    speed)
        exec python3 "$REPO/scripts/measure_robot_speed.py" "$@"
        ;;
    sound)
        dev="${AUDIO_DEVICE:-$(cfg_get audio.aplay_device)}"
        f="${1:-}"
        if [ -z "$f" ]; then
            f="$(ls "$REPO"/stimuli/*sync_chime*.wav "$REPO"/stimuli/*.wav 2>/dev/null | head -1)"
        fi
        [ -n "$f" ] && [ -f "$f" ] || { echo "no WAV file found (give one: sound <file.wav>)" >&2; exit 2; }
        echo "aplay -D $dev $f"
        exec aplay -q -D "$dev" "$f"
        ;;
    shell)
        exec bash -i
        ;;
    help|-h|--help|*)
        sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'
        [ "$cmd" = help ] || [ "$cmd" = -h ] || [ "$cmd" = --help ] || exit 2
        ;;
esac
