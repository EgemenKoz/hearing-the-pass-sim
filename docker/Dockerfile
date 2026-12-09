# Headless ROS Noetic + Gazebo 11 image for the moborobo_hri corridor sim.
#   docker build -t moborobo-hri:noetic docker/
# The repo itself is NOT copied in; docker/sim.sh bind-mounts it at run time.
#
# DATA QUOTA (2026-12-09): this machine is on a metered connection with ~10 GB left.
# The image is already built. Do NOT edit or reorder the existing RUN layers below
# (that re-downloads ~1.5 GB), do not `docker pull`, do not build with --no-cache,
# do not prune the build cache. If something is missing, add ONE small new RUN
# layer at the very end, and only if the run cannot proceed without it.
FROM ros:noetic-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-gazebo-ros \
        ros-noetic-gazebo-plugins \
        ros-noetic-xacro \
        ros-noetic-robot-state-publisher \
        python3-yaml \
        xvfb xauth libgl1-mesa-dri \
        curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# model://ground_plane and model://sun are not shipped with gazebo11; without
# them gzserver downloads from the online model database on every fresh start.
# Bake them in and switch the online database off.
RUN set -e; base=https://raw.githubusercontent.com/osrf/gazebo_models/master; \
    for m in ground_plane sun; do \
        mkdir -p /opt/gazebo_models/$m; \
        for f in model.config model.sdf; do \
            curl -fsSL "$base/$m/$f" -o "/opt/gazebo_models/$m/$f"; \
        done; \
    done
ENV GAZEBO_MODEL_PATH=/opt/gazebo_models \
    GAZEBO_MODEL_DATABASE_URI=

# --- feat/real-robot-experiment additions (kept as a separate layer so the base
# layer above stays cached) ---
# package.xml exec_depends: rospy std_msgs std_srvs geometry_msgs sensor_msgs
# nav_msgs gazebo_msgs python3-numpy python3-yaml xacro gazebo_ros gazebo_plugins
# robot_state_publisher.  numpy stays the focal apt build (1.17.4) on purpose:
# it is the version in the robot's container, so the rospy scripts are rehearsed
# against the same numpy.  make for the Makefile targets; alsa-utils (aplay) is
# what audio_mode:=aplay calls on the robot; procps/psmisc for in_sim.sh.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-rospy ros-noetic-std-msgs ros-noetic-std-srvs \
        ros-noetic-geometry-msgs ros-noetic-sensor-msgs ros-noetic-nav-msgs \
        ros-noetic-gazebo-msgs ros-noetic-tf ros-noetic-rostopic ros-noetic-rosbag \
        python3-numpy python3-pip python3-dateutil python3-tz \
        python3-matplotlib \
        make alsa-utils procps psmisc \
    && rm -rf /var/lib/apt/lists/*

# analysis/ + tests (requirements.txt), Python 3.8 and numpy 1.17.4 compatible:
# pandas 1.1.5 (numpy >= 1.15.4), scipy 1.5.4 (numpy >= 1.14.5); matplotlib is
# the apt 3.1.2.  --no-deps so pip never replaces the apt numpy.
RUN python3 -m pip install --no-cache-dir --no-deps \
        pandas==1.1.5 scipy==1.5.4 \
        pytest==7.4.4 pluggy==1.5.0 iniconfig==2.0.0 packaging==23.2 \
        exceptiongroup==1.2.2 tomli==2.0.1 \
    && python3 -c "import numpy, pandas, scipy, matplotlib, yaml, pytest; \
print('numpy', numpy.__version__, 'pandas', pandas.__version__, 'scipy', scipy.__version__, \
'matplotlib', matplotlib.__version__, 'yaml', yaml.__version__)"
ENV MPLBACKEND=Agg \
    MPLCONFIGDIR=/tmp/mpl

# git: run_session.py records git commit / branch / dirty in session.json (null without it)
RUN apt-get update && apt-get install -y --no-install-recommends git \
    && rm -rf /var/lib/apt/lists/* \
    && git config --system --add safe.directory '*'

# Any UID may run in the container (sim.sh passes the host user's): HOME and the
# ROS/Gazebo state dirs live in a world-writable place inside the container.
RUN mkdir -p /home/sim && chmod 1777 /home/sim
ENV HOME=/home/sim \
    ROS_HOME=/home/sim/.ros \
    USER=sim \
    PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1

WORKDIR /ws/moborobo_hri
CMD ["bash"]
