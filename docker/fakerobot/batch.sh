#!/bin/bash
# Run several fake-robot scenarios, N at a time (default 3), each in its own container
# (own ROS master). SYNTHETIC.   docker/fakerobot/batch.sh [-j N] SCENARIO...
# Waits ONCE for other moborobo-hri:noetic containers to finish, then starts.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
J=3
[ "${1:-}" = "-j" ] && { J="$2"; shift 2; }
IMAGE="${SIM_IMAGE:-moborobo-hri:noetic}"
for i in $(seq 1 180); do
    [ -z "$(docker ps -q --filter "ancestor=$IMAGE")" ] && break
    [ "$i" = 1 ] && echo "[batch] waiting for other $IMAGE containers ..."
    sleep 10
done
[ -z "$(docker ps -q --filter "ancestor=$IMAGE")" ] || { echo "[batch] still busy after 30 min" >&2; exit 75; }
mkdir -p "$HERE/../../logs"
printf '%s\n' "$@" | SIM_DOCKER_ARGS="--cpus 2" FAKEROBOT_WAIT=0 xargs -P "$J" -I{} \
    bash -c '"$0/run.sh" {} > "$0/../../logs/fakerobot_batch_{}.out" 2>&1; echo "[batch] {} exit $?"' "$HERE"
