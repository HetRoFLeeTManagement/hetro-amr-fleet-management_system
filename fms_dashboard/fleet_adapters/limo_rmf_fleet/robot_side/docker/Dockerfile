# Robot container (runs ON the Jetson Orin Nano, arm64 Humble on the
# untouched Ubuntu 20.04 host). Per AgileX humble-dev docs: Humble runs in
# Docker on the robot — do NOT flash the Jetson.
FROM ros:humble

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-nav2-bringup ros-humble-nav2-amcl ros-humble-nav2-map-server \
    ros-humble-rmw-cyclonedds-cpp ros-humble-tf2-ros git \
    python3-colcon-common-extensions build-essential \
 && rm -rf /var/lib/apt/lists/*

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=42

WORKDIR /ws/src
# limo_ros2 humble branch (driver + limo_bringup incl. limo_localization)
RUN git clone -b humble https://github.com/agilexrobotics/limo_ros2.git
# YDLIDAR SDK + upstream humble ROS2 driver (works for TG30 AND T-mini Pro)
RUN git clone https://github.com/YDLIDAR/YDLidar-SDK.git \
 && cd YDLidar-SDK && mkdir build && cd build \
 && cmake .. && make -j2 && make install
RUN git clone -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git

WORKDIR /ws
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install \
    --packages-skip limo_car 2>/dev/null || \
    (. /opt/ros/humble/setup.sh && colcon build --symlink-install)

RUN mkdir -p /opt/limo_rmf
COPY rmf_watchdog.py /opt/limo_rmf/rmf_watchdog.py
COPY limo_rmf_bringup_launch.py /opt/limo_rmf/limo_rmf_bringup_launch.py
COPY maps /opt/limo_rmf/maps
COPY nav2_params.yaml /opt/limo_rmf/nav2_params.yaml

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
