#!/bin/bash
# Fake-robot rehearsal of launch/experiment_robot.launch, INSIDE the container (SYNTHETIC).
#
#   docker/sim.sh docker/fakerobot/in_fakerobot.sh SCENARIO      (see run.sh for the host side)
#
# SCENARIO = docker/fakerobot/scenarios/<SCENARIO>.yaml (walks, set, launch_args, drive_args,
# session_args, fake: {private params of fake_robot.py}).  What runs, in this order:
#   roscore on port 11411 (a SEPARATE master, as TODO.md asks for the first test on the robot)
#   fake_robot.py        /odom /rslidar_points /joy <- /cmd_vel     (stand-in for the robot)
#   fake_rec.py          recorder (truth + everything the real nodes publish)
#   scripts/robot_session.sh check                                   (the real pre-flight)
#   scripts/robot_session.sh launch audio_device:=null set:="..."    = experiment_robot.launch
#   scripts/robot_session.sh session 906 --data-dir ...  (run_session.py WITHOUT --sim), with
#        drive_session.py typing the operator's answers
# Output: logs/fakerobot_SYNTHETIC_<SCENARIO>/ (logs, rec/, data/P906/).  Everything is
# SYNTHETIC / MODEL ESTIMATE.  Audio: aplay on the ALSA "null" device (the real aplay code path;
# on the robot it is the USB speaker, audio.aplay_device).
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
FR="$REPO/docker/fakerobot"
SC="${1:?scenario name}"
PART="${FAKEROBOT_PARTICIPANT:-906}"
YAML="$FR/scenarios/$SC.yaml"
[ -f "$YAML" ] || { echo "no scenario $YAML" >&2; exit 2; }
OUT="$REPO/logs/fakerobot_SYNTHETIC_$SC"
[ -e "$OUT" ] && { echo "$OUT exists: remove it or pick another scenario name" >&2; exit 2; }
mkdir -p "$OUT/rec" "$OUT/data"
NOTE="SYNTHETIC / MODEL ESTIMATE: fake-robot rehearsal (docker/fakerobot), scenario $SC, $(date -Is). Simulated robot, LiDAR and person; canned operator answers. NOT study data, participant $PART is not a real participant."
echo "$NOTE" > "$OUT/SYNTHETIC_README.txt"
echo "$NOTE" > "$OUT/data/SYNTHETIC_README.txt"
cp "$YAML" "$OUT/scenario.yaml"

sc_get() { python3 - "$YAML" "$1" "${2:-}" <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1])) or {}
v = d.get(sys.argv[2], sys.argv[3])
print("" if v is None else v)
PY
}
WALKS="$(sc_get walks 0)"
SET="$(sc_get set "")"
LAUNCH_ARGS="$(sc_get launch_args "")"
DRIVE_ARGS="$(sc_get drive_args "")"
SESSION_ARGS="$(sc_get session_args "")"
SESSION_SET="$(sc_get session_set "$SET")"
python3 - "$YAML" "$OUT/fake_params.yaml" "$SET" <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1])) or {}
f = dict(d.get("fake") or {})
f["set"] = sys.argv[3]
yaml.safe_dump(f, open(sys.argv[2], "w"))
PY

export MOBOROBOT_KEEP_ROS_ENV=1 ROS_MASTER_URI=http://127.0.0.1:11411 ROS_IP=127.0.0.1
export PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
RS="$REPO/scripts/robot_session.sh"
PIDS=()
cleanup() {
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
    sleep 2
    for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null; done
    pkill -KILL -x rosmaster 2>/dev/null
}
trap 'cleanup; exit 130' INT TERM

roscore -p 11411 >"$OUT/roscore.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 1 30); do rosnode list >/dev/null 2>&1 && break; sleep 0.5; done
rosnode list >/dev/null 2>&1 || { echo "no roscore" >&2; cleanup; exit 125; }

rosparam load "$OUT/fake_params.yaml" /fake_robot
python3 "$FR/fake_robot.py" >"$OUT/fake_robot.log" 2>&1 &
PIDS+=($!)
python3 "$FR/fake_rec.py" "$OUT/rec" >"$OUT/fake_rec.log" 2>&1 &
PIDS+=($!)
sleep 3
echo "[fakerobot] robot_session.sh check -> $OUT/check.log"
bash "$RS" check >"$OUT/check.log" 2>&1

echo "[fakerobot] robot_session.sh launch audio_device:=null set:=\"$SET\" $LAUNCH_ARGS"
# shellcheck disable=SC2086
setsid bash "$RS" launch audio_device:=null set:="$SET" $LAUNCH_ARGS >"$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!
ok=0
for _ in $(seq 1 60); do
    sleep 1
    kill -0 "$LAUNCH_PID" 2>/dev/null || break
    n="$(rosnode list 2>/dev/null)"
    if echo "$n" | grep -qx /pass_controller; then ok=1; break; fi
done
if [ "$ok" != 1 ] && [ "$(sc_get expect_no_controller 0)" != 1 ]; then
    echo "[fakerobot] pass_controller did not come up; see $OUT/launch.log" >&2
    tail -n 30 "$OUT/launch.log" >&2
fi
sleep 4
rosnode list >"$OUT/rosnode_list.txt" 2>&1
rostopic list -v >"$OUT/rostopic_list.txt" 2>&1
rosparam get /pass_controller >"$OUT/params_pass_controller.txt" 2>&1
rosparam get /lidar_person_tracker >"$OUT/params_tracker.txt" 2>&1

python3 "$REPO/scripts/make_schedule.py" "$PART" --out "$OUT/data/P$(printf %03d "$PART")" \
    >"$OUT/make_schedule.log" 2>&1
SETARGS=()
for kv in $SESSION_SET; do SETARGS+=(--set "$kv"); done
echo "[fakerobot] session: $WALKS walk(s), participant $PART"
# shellcheck disable=SC2086
python3 "$FR/drive_session.py" --walks "$WALKS" $DRIVE_ARGS -- \
    bash "$RS" session "$PART" --data-dir "$OUT/data" --allow-placeholder \
    "${SETARGS[@]}" $SESSION_ARGS 2>&1 | tee "$OUT/session.log" | grep --line-buffered -E \
    "^\[drive\]|outcome=|ERROR|WARNING|Session|BLOCK" 
RC=${PIPESTATUS[0]}
echo "[fakerobot] session exit code $RC"

# Ctrl+C on the launch, as the operator does at the end of the day
kill -INT -- "-$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null
for _ in $(seq 1 20); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.5; done
kill -TERM -- "-$LAUNCH_PID" 2>/dev/null
cleanup
trap - INT TERM
python3 "$FR/analyze.py" "$OUT" >"$OUT/SYNTHETIC_analysis.txt" 2>&1
echo "[fakerobot] analysis: $OUT/SYNTHETIC_analysis.txt"
exit "$RC"
