#!/usr/bin/env bash
# demo_synthetic.sh - end-to-end SYNTHETIC demo of the Hearing the Pass pipeline (T9).
#
#   scripts/demo_synthetic.sh [offline|gazebo] [options] [-- KEY=VALUE ...]
#
# Modes:
#   offline (default)  no ROS needed (works on the Windows laptop in Git Bash):
#                      scripts/demo_offline_session.py (schedule + 30 walks with the controller's
#                      own logic, an ideal robot and the SIM-ONLY reactive person) -> analysis
#   gazebo             needs ROS Noetic + Gazebo 11 (Linux): world from the config ->
#                      roslaunch experiment_from_config.launch (headless) -> make_schedule.py
#                      --synthetic -> run_session.py --sim --human kinematic (30 walks) -> analysis
#
# Options:
#   -p, --participant N   participant number of the SYNTHETIC session (default 901)
#   -d, --data-dir DIR    data folder (default data; the session is DIR/SYNTHETIC_P###)
#   -o, --out DIR         analysis output folder (default results/SYNTHETIC_demo_<mode>_P###)
#   --shipped             use the shipped config/experiment.yaml without the demo overrides
#   -f, --force           replace an existing DIR/SYNTHETIC_P### folder (only SYNTHETIC_ folders)
#   --gui                 gazebo mode: show the Gazebo GUI
#   -- KEY=VALUE ...      config overrides (replace the demo overrides below)
#
# Demo overrides (SIM-ONLY, recorded in session.json): the shipped config is infeasible as
# configured (docs/EXPERIMENT_PROTOCOL.md section 3: v_robot 0.80 < walking 1.0 m/s -> every walk
# no_trigger), so by default the demo runs a configuration in which passes happen:
#   robot.v_robot=1.2 robot.v_robot_limit=1.2 trigger.shift_start=trigger
#   trigger.trigger_gap=2.5 person_sim.v_h=0.5
# These are NOT the study parameters. Everything written is SYNTHETIC (file names, figure titles,
# summary heading). Output: <out>/SYNTHETIC_pilot_summary.md + figures + measures CSVs.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"

MODE=offline
PARTICIPANT=901
DATA_DIR=data
OUT=""
FORCE=0
GUI=false
DEMO_SET=(robot.v_robot=1.2 robot.v_robot_limit=1.2 trigger.shift_start=trigger
          trigger.trigger_gap=2.5 person_sim.v_h=0.5)
USER_SET=()
SHIPPED=0

usage() { sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        offline|gazebo) MODE="$1" ;;
        -p|--participant) PARTICIPANT="$2"; shift ;;
        -d|--data-dir) DATA_DIR="$2"; shift ;;
        -o|--out) OUT="$2"; shift ;;
        -f|--force) FORCE=1 ;;
        --gui) GUI=true ;;
        --shipped) SHIPPED=1 ;;
        -h|--help) usage; exit 0 ;;
        --) shift; USER_SET=("$@"); break ;;
        *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
    esac
    shift
done

if [ ${#USER_SET[@]} -gt 0 ]; then
    SETS=("${USER_SET[@]}")
elif [ "$SHIPPED" = 1 ]; then
    SETS=()
else
    SETS=("${DEMO_SET[@]}")
fi
SET_ARGS=()
for kv in ${SETS[@]+"${SETS[@]}"}; do SET_ARGS+=(--set "$kv"); done

# a Python that really runs (the Windows "python3" alias may only open the Store)
PY="${PYTHON:-}"
if [ -z "$PY" ]; then
    for cand in python3 python; do
        if "$cand" -c 'import numpy, yaml' >/dev/null 2>&1; then PY="$cand"; break; fi
    done
fi
[ -n "$PY" ] || { echo "no Python with numpy + PyYAML found (set PYTHON=...)" >&2; exit 2; }

TAG=$(printf "P%03d" "$PARTICIPANT")
case "$DATA_DIR" in /*|[A-Za-z]:*) ABS_DATA="$DATA_DIR" ;; *) ABS_DATA="$REPO/$DATA_DIR" ;; esac
SESSION="$ABS_DATA/SYNTHETIC_$TAG"
[ -n "$OUT" ] || OUT="results/SYNTHETIC_demo_${MODE}_$TAG"

echo "== SYNTHETIC demo ($MODE), participant $PARTICIPANT -> $SESSION"
if [ ${#SETS[@]} -gt 0 ]; then
    echo "== config overrides (SIM-ONLY, not the study parameters): ${SETS[*]}"
else
    echo "== shipped config (no overrides)"
fi

if [ -e "$SESSION" ]; then
    if [ "$FORCE" = 1 ]; then
        case "$(basename "$SESSION")" in SYNTHETIC_*) rm -rf "$SESSION" ;; *) exit 2 ;; esac
    else
        echo "$SESSION exists: use --force to replace it (or another --participant)" >&2
        exit 2
    fi
fi

if [ "$MODE" = offline ]; then
    "$PY" scripts/demo_offline_session.py "$PARTICIPANT" --data-dir "$ABS_DATA" \
        ${SET_ARGS[@]+"${SET_ARGS[@]}"}
else
    command -v roslaunch >/dev/null 2>&1 || {
        echo "gazebo mode needs ROS Noetic + Gazebo 11 (source /opt/ros/noetic/setup.bash);" \
             "on a machine without ROS use: scripts/demo_synthetic.sh offline" >&2; exit 2; }
    # shellcheck disable=SC1091
    set +u; source "$REPO/setup.bash"; set -u
    "$PY" scripts/make_corridor.py --from-config --human kinematic ${SET_ARGS[@]+"${SET_ARGS[@]}"}
    LOG="$REPO/logs/demo_gazebo_$(date +%Y%m%d_%H%M%S).log"
    mkdir -p "$REPO/logs"
    echo "== starting Gazebo (log: $LOG)"
    roslaunch moborobo_hri experiment_from_config.launch gui:="$GUI" >"$LOG" 2>&1 &
    LAUNCH_PID=$!
    cleanup() { kill -INT "$LAUNCH_PID" 2>/dev/null || true; wait "$LAUNCH_PID" 2>/dev/null || true; }
    trap cleanup EXIT
    for _ in $(seq 1 120); do
        if rosnode list 2>/dev/null | grep -q '^/pass_controller$' \
           && rosservice list 2>/dev/null | grep -q '^/gazebo/reset_simulation$'; then
            break
        fi
        kill -0 "$LAUNCH_PID" 2>/dev/null || { echo "roslaunch died, see $LOG" >&2; exit 1; }
        sleep 1
    done
    rosnode list 2>/dev/null | grep -q '^/pass_controller$' || {
        echo "pass_controller did not come up within 120 s, see $LOG" >&2; exit 1; }
    "$PY" scripts/make_schedule.py "$PARTICIPANT" --synthetic --out "$SESSION"
    # the runner takes the overrides from the controller's launch params (baked into the
    # generated wrapper by make_corridor.py --set), so no --set is repeated here
    "$PY" scripts/run_session.py "$PARTICIPANT" --sim --human kinematic --data-dir "$ABS_DATA"
    cleanup
    trap - EXIT
fi

echo "== analysis -> $OUT"
"$PY" analysis/compute_measures.py "$SESSION" --out "$OUT"

SUMMARY="$OUT/SYNTHETIC_pilot_summary.md"
ok=1
for f in "$SUMMARY" "$OUT/SYNTHETIC_measures_trials.csv" "$OUT/SYNTHETIC_measures_participant_message.csv"; do
    [ -s "$f" ] || { echo "missing output: $f" >&2; ok=0; }
done
ls "$OUT"/SYNTHETIC_*.png >/dev/null 2>&1 || { echo "no SYNTHETIC_*.png figure in $OUT" >&2; ok=0; }
if [ -s "$SUMMARY" ] && ! head -n 1 "$SUMMARY" | grep -q SYNTHETIC; then
    echo "summary heading is not labelled SYNTHETIC: $SUMMARY" >&2; ok=0
fi
[ "$ok" = 1 ] || exit 1
echo "== done: $SUMMARY (SYNTHETIC - simulated data, not results)"
