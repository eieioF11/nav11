# syntax=docker/dockerfile:1

ARG ROS_DISTRO=jazzy

# ==============================================================================
# Stage 1: Real robot / common workspace environment (no Gazebo / GUI deps)
#   - Source code is NOT cloned or built inside this image.
#   - Mount host ./src to /ros2_ws/src and run colcon build via docker compose.
# ==============================================================================
FROM ros:${ROS_DISTRO}-ros-core AS real

ARG ROS_DISTRO=jazzy
ARG KOIDE3_PPA_DIST=""

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=${ROS_DISTRO}
ENV ROS_WS=/ros2_ws

# 1. Add koide3 PPA for prebuilt GTSAM without TBB (auto-detects ubuntu2204 / ubuntu2404)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates \
      curl \
      gnupg \
    && PPA_DIST="${KOIDE3_PPA_DIST}" \
    && if [ -z "${PPA_DIST}" ]; then \
         PPA_DIST="ubuntu$(. /etc/os-release && echo "${VERSION_ID}" | tr -d '.')"; \
       fi \
    && curl -fsSL "https://koide3.github.io/ppa/${PPA_DIST}/KEY.gpg" \
      | gpg --dearmor -o /usr/share/keyrings/koide3-ppa.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/koide3-ppa.gpg] https://koide3.github.io/ppa/${PPA_DIST} ./" \
      > /etc/apt/sources.list.d/koide3-ppa.list \
    && rm -rf /var/lib/apt/lists/*

# 2. Install build tools, C++ libraries, and ROS 2 dependencies for
#    ros2_common_tools, twist_switcher, simple_slam, simple_localization,
#    mpc_navigation, and nav11_bringup
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-vcstool \
      python3-numpy \
      python3-opencv \
      libomp-dev \
      libeigen3-dev \
      libmetis-dev \
      libgtsam-notbb-dev \
      libpcl-dev \
      libspdlog-dev \
      libtbb-dev \
      libboost-dev \
      libboost-serialization-dev \
      libboost-filesystem-dev \
      libboost-thread-dev \
      libboost-program-options-dev \
      libboost-date-time-dev \
      libboost-timer-dev \
      libboost-chrono-dev \
      libboost-regex-dev \
      ros-${ROS_DISTRO}-ament-cmake-auto \
      ros-${ROS_DISTRO}-ament-index-cpp \
      ros-${ROS_DISTRO}-rclcpp \
      ros-${ROS_DISTRO}-rclcpp-components \
      ros-${ROS_DISTRO}-rclpy \
      ros-${ROS_DISTRO}-rosidl-default-generators \
      ros-${ROS_DISTRO}-rosidl-default-runtime \
      ros-${ROS_DISTRO}-std-msgs \
      ros-${ROS_DISTRO}-std-srvs \
      ros-${ROS_DISTRO}-geometry-msgs \
      ros-${ROS_DISTRO}-nav-msgs \
      ros-${ROS_DISTRO}-sensor-msgs \
      ros-${ROS_DISTRO}-visualization-msgs \
      ros-${ROS_DISTRO}-diagnostic-msgs \
      ros-${ROS_DISTRO}-tf2 \
      ros-${ROS_DISTRO}-tf2-ros \
      ros-${ROS_DISTRO}-tf2-eigen \
      ros-${ROS_DISTRO}-tf2-geometry-msgs \
      ros-${ROS_DISTRO}-laser-geometry \
      ros-${ROS_DISTRO}-message-filters \
      ros-${ROS_DISTRO}-pcl-conversions \
      ros-${ROS_DISTRO}-rosbag2 \
      ros-${ROS_DISTRO}-ros2bag \
      ros-${ROS_DISTRO}-launch-ros \
      ros-${ROS_DISTRO}-ros2cli \
      ros-${ROS_DISTRO}-ros2launch \
      ros-${ROS_DISTRO}-ros2topic \
      ros-${ROS_DISTRO}-ros2service \
      ros-${ROS_DISTRO}-ros2param \
      ros-${ROS_DISTRO}-ros2node \
      ros-${ROS_DISTRO}-ros2pkg \
      ros-${ROS_DISTRO}-ros2run \
    && ldconfig \
    && rm -rf /var/lib/apt/lists/*

# 3. Prepare workspace and mount points
RUN mkdir -p ${ROS_WS}/src ${ROS_WS}/build ${ROS_WS}/install ${ROS_WS}/log ${ROS_WS}/data_log \
      /root/map /root/rosbag

COPY ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /root/.bashrc \
    && echo "if [ -f ${ROS_WS}/install/setup.bash ]; then source ${ROS_WS}/install/setup.bash; fi" >> /root/.bashrc

WORKDIR ${ROS_WS}

# WebViewer ports: simple_slam (8080), mpc_navigation (8081), simple_localization (8082)
EXPOSE 8080 8081 8082

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["ros2", "launch", "nav11_bringup", "autonomous_navigation.launch.py", "use_sim:=false"]

# ==============================================================================
# Stage 2: Simulation environment (adds Gazebo, ros_gz, RViz2, OpenGL)
# ==============================================================================
FROM real AS sim

ARG ROS_DISTRO=jazzy
ARG SIM_ROS_PACKAGES=""

RUN apt-get update \
    && SIM_PKGS="${SIM_ROS_PACKAGES:-ros-${ROS_DISTRO}-ros-gz-sim ros-${ROS_DISTRO}-ros-gz-bridge ros-${ROS_DISTRO}-rviz2}" \
    && apt-get install -y --no-install-recommends \
      ${SIM_PKGS} \
      libgl1 \
      libglx-mesa0 \
      libegl1 \
      libgles2 \
      mesa-utils \
      libx11-6 \
      libxext6 \
      libxrender1 \
      libxi6 \
    && rm -rf /var/lib/apt/lists/*

CMD ["ros2", "launch", "nav11_bringup", "autonomous_navigation.launch.py", "use_sim:=true"]
