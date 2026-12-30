cmake_minimum_required(VERSION 3.0.2)
project(moborobo_hri)
find_package(catkin REQUIRED)
catkin_package()

# The supported way to use this package is IN PLACE: `source setup.bash` adds the repo to
# ROS_PACKAGE_PATH (no catkin build needed; the robot deploy copies the repo, see
# docs/ROBOT_SETUP.md). The scripts import the ROS-free library from <repo>/src and read
# <repo>/config/experiment.yaml, so an installed copy needs the same layout; the rules below only
# make `catkin build` / `catkin_make install` complete and keep the file list documented.

# ROS nodes and tools (rospy), plus the no-ROS tools that are run with rosrun on the robot
catkin_install_python(PROGRAMS
  scripts/make_corridor.py
  scripts/cmd_vel_limiter.py
  scripts/approach_human.py
  scripts/human_body_follower.py
  scripts/pass_controller.py
  scripts/person_model.py
  scripts/lidar_person_tracker.py
  scripts/run_session.py
  scripts/operator_console.py
  scripts/measure_robot_speed.py
  scripts/check_session_log.py
  scripts/make_schedule.py
  scripts/stimuli_check.py
  scripts/feasibility_sweep.py
  scripts/make_placeholder_stimuli.py
  scripts/demo_offline_session.py
  scripts/controller_sweep.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(PROGRAMS
  scripts/run.sh
  scripts/robot_session.sh
  scripts/demo_synthetic.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY config description launch meshes stimuli worlds src
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
