#!/bin/bash
# Run a command inside the moborobo-hri:noetic container with this repo
# bind-mounted, as the calling host user (files it writes are yours, not root's).
#
#   docker/sim.sh python3 scripts/make_corridor.py --from-config --human kinematic
#   docker/sim.sh docker/in_sim.sh -- python3 scripts/run_session.py 901 --sim --human kinematic
#   docker/sim.sh make test
#   docker/sim.sh                      # interactive shell
#
# Every call is its own container on Docker's default bridge network: its own
# ROS master (11311) and Gazebo master (11345), no fixed name, no published
# ports, so several can run side by side.  The container is removed on exit.
#
# Environment:
#   SIM_IMAGE        image to use            (default moborobo-hri:noetic)
#   SIM_NAME         container name          (default: docker picks one)
#   SIM_DOCKER_ARGS  extra `docker run` args (e.g. "--cpus 2")
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${SIM_IMAGE:-moborobo-hri:noetic}"
MNT=/ws/moborobo_hri

args=(--rm --init -i
      --user "$(id -u):$(id -g)"
      -v "$REPO:$MNT"
      -w "$MNT")
[ -t 0 ] && [ -t 1 ] && args+=(-t)
[ -n "$SIM_NAME" ] && args+=(--name "$SIM_NAME")
# shellcheck disable=SC2206
[ -n "$SIM_DOCKER_ARGS" ] && args+=($SIM_DOCKER_ARGS)

# HOME / ROS_HOME are created at run time by the calling UID under /tmp: rosgraph's
# log-dir setup chowns new directories to their parent's owner, which fails (and
# disables the roslaunch / node log files) below the image's root-owned /home/sim.
args+=(-e HOME=/tmp/simhome -e ROS_HOME=/tmp/simhome/.ros)

[ $# -gt 0 ] || set -- bash
exec docker run "${args[@]}" "$IMAGE" \
    bash -c 'mkdir -p "$ROS_HOME/log" && source "$0/setup.bash" && exec "$@"' "$MNT" "$@"
