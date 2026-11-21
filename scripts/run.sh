#!/bin/bash
# Generate the corridor and start Gazebo with Moborobo in one step.
# Arguments before "--" go to make_corridor.py, after it to roslaunch:
#   scripts/run.sh                                   # 2.7 m wide, walking person at x=4
#   scripts/run.sh --width 2.0 --human standing -- gui:=false
#   scripts/run.sh --width 3.0 -- max_v:=1.2 lidar:=rs16
set -e
REPO="$(cd "$(dirname "$0")/.." && pwd)"
source "$REPO/setup.bash"
GEN=(); LAUNCH=()
while [ $# -gt 0 ]; do
    if [ "$1" = "--" ]; then shift; LAUNCH=("$@"); break; fi
    GEN+=("$1"); shift
done
python3 "$REPO/scripts/make_corridor.py" "${GEN[@]}"
exec roslaunch moborobo_hri corridor.launch "${LAUNCH[@]}"
