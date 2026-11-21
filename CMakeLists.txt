cmake_minimum_required(VERSION 3.0.2)
project(moborobo_hri)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS
  scripts/make_corridor.py scripts/cmd_vel_limiter.py scripts/approach_human.py
  scripts/human_body_follower.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
