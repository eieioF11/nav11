# syntax=docker/dockerfile:1

# ==============================================================================
# Stage 1: Real robot / common workspace environment (no Gazebo / GUI deps)
#   - Source code is NOT cloned or built inside this image.
#   - Mount host ./src to /ros2_ws/src and run colcon build via docker compose.
# ==============================================================================
FROM ros:jazzy-ros-core AS real

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy
ENV ROS_WS=/ros2_ws

# 1. Add koide3 PPA for prebuilt GTSAM without TBB (amd64 & arm64)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates \
      curl \
      gnupg \
    && curl -fsSL https://koide3.github.io/ppa/ubuntu2404/KEY.gpg \
      | gpg --dearmor -o /usr/share/keyrings/koide3-ppa.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/koide3-ppa.gpg] https://koide3.github.io/ppa/ubuntu2404 ./" \
      > /etc/apt/sources.list.d/koide3-ppa.list \
    && rm -rf /var/lib/apt/lists/*

# 2. Install build tools, C++ libraries, and ROS 2 Jazzy dependencies for
#    ros2_common_tools, twist_switcher, simple_slam, simple_localization,
#    mpc_navigation, and nav11_bringup
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-vcstool \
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
      ros-jazzy-ament-cmake-auto \
      ros-jazzy-ament-index-cpp \
      ros-jazzy-rclcpp \
      ros-jazzy-rclcpp-components \
      ros-jazzy-rclpy \
      ros-jazzy-rosidl-default-generators \
      ros-jazzy-rosidl-default-runtime \
      ros-jazzy-std-msgs \
      ros-jazzy-std-srvs \
      ros-jazzy-geometry-msgs \
      ros-jazzy-nav-msgs \
      ros-jazzy-sensor-msgs \
      ros-jazzy-visualization-msgs \
      ros-jazzy-diagnostic-msgs \
      ros-jazzy-tf2 \
      ros-jazzy-tf2-ros \
      ros-jazzy-tf2-eigen \
      ros-jazzy-tf2-geometry-msgs \
      ros-jazzy-laser-geometry \
      ros-jazzy-message-filters \
      ros-jazzy-pcl-conversions \
      ros-jazzy-rosbag2 \
      ros-jazzy-ros2bag \
      ros-jazzy-launch-ros \
      ros-jazzy-ros2cli \
      ros-jazzy-ros2launch \
      ros-jazzy-ros2topic \
      ros-jazzy-ros2service \
      ros-jazzy-ros2param \
      ros-jazzy-ros2node \
      ros-jazzy-ros2pkg \
      ros-jazzy-ros2run \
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
# Stage 2: Simulation environment (adds Gazebo Harmonic, ros_gz, RViz2, OpenGL)
# ==============================================================================
FROM real AS sim

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz-sim \
      ros-jazzy-ros-gz-bridge \
      ros-jazzy-rviz2 \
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
