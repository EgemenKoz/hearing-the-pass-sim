#!/bin/bash
# Host side of the fake-robot rehearsal (SYNTHETIC): one scenario = one container.
#
#   docker/fakerobot/run.sh SCENARIO [SCENARIO ...]     # docker/fakerobot/scenarios/<name>.yaml
#   FAKEROBOT_WAIT=0 docker/fakerobot/run.sh smoke      # do not wait for other containers
#
# Waits (up to 30 min) until no other moborobo-hri:noetic container runs: the nodes use the
# wall clock at the robot's real rates, so a loaded host changes the timing.
# Output: logs/fakerobot_SYNTHETIC_<SCENARIO>/ . Nothing is downloaded; nothing tracked changes.
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE="${SIM_IMAGE:-moborobo-hri:noetic}"
rc=0
for sc in "$@"; do
    if [ "${FAKEROBOT_WAIT:-1}" = 1 ]; then
        for i in $(seq 1 180); do
            [ -z "$(docker ps -q --filter "ancestor=$IMAGE")" ] && break
            [ "$i" = 1 ] && echo "[run.sh] waiting for other $IMAGE containers to finish ..."
            sleep 10
        done
        [ -z "$(docker ps -q --filter "ancestor=$IMAGE")" ] || {
            echo "[run.sh] other containers still running after 30 min: not starting $sc" >&2
            exit 75; }
    fi
    echo "[run.sh] scenario $sc"
    SIM_NAME="fakerobot_$sc" "$REPO/docker/sim.sh" docker/fakerobot/in_fakerobot.sh "$sc" || rc=$?
done
exit $rc
