# source this file: ROS Noetic + this repo as the package moborobo_hri (no catkin build needed)
[ -n "${ROS_DISTRO:-}" ] || source /opt/ros/noetic/setup.bash
_MOBOROBO_HRI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case ":$ROS_PACKAGE_PATH:" in
    *":$_MOBOROBO_HRI:"*) ;;
    *) export ROS_PACKAGE_PATH="$_MOBOROBO_HRI:$ROS_PACKAGE_PATH" ;;
esac
unset _MOBOROBO_HRI
