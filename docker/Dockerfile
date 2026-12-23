# ROS 2 Jazzy + Gazebo Harmonic + PX4 SITL + Micro XRCE-DDS Agent + YOLO
FROM osrf/ros:jazzy-desktop

ARG PX4_TAG=v1.18.0
ARG PX4_MSGS_BRANCH=1.18
ARG XRCE_AGENT_TAG=v2.4.3
# Dibatasi agar laptop 14 GB tidak kehabisan RAM saat kompilasi
ARG JOBS=4

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-vision-msgs \
      ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rqt-image-view \
      astyle bc build-essential ccache cmake file git libssl-dev libxml2-dev libxml2-utils \
      ninja-build rsync unzip zip wget ca-certificates \
      cppzmq-dev libunwind-dev libeigen3-dev libopencv-dev pkg-config protobuf-compiler \
      libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
      gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly \
      python3-pip python3-venv python3-dev python3-setuptools python3-wheel \
      python3-numpy python3-scipy python3-opencv python3-yaml python3-pytest \
      mesa-utils \
 && rm -rf /var/lib/apt/lists/*

# Jembatan DDS antara PX4 dan ROS 2
RUN git clone -q --depth 1 --branch ${XRCE_AGENT_TAG} https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/agent \
 && cmake -S /tmp/agent -B /tmp/agent/build -DCMAKE_BUILD_TYPE=Release \
 && cmake --build /tmp/agent/build -j ${JOBS} \
 && cmake --install /tmp/agent/build && ldconfig /usr/local/lib && rm -rf /tmp/agent

# PX4 SITL + plugin Gazebo. Submodule diambil CMake sesuai kebutuhan target sitl.
RUN git clone -q --depth 1 --branch ${PX4_TAG} https://github.com/PX4/PX4-Autopilot.git /opt/PX4-Autopilot \
 && cd /opt/PX4-Autopilot \
 && pip3 install --no-cache-dir --break-system-packages -r Tools/setup/requirements.txt "numpy==1.26.4" "pandas<3" \
 && source /opt/ros/jazzy/setup.bash \
 && export GZ_DISTRO=harmonic CMAKE_BUILD_PARALLEL_LEVEL=${JOBS} \
 && make px4_sitl_default -j${JOBS} \
 && cmake --build build/px4_sitl_default --target px4_gz_plugins -j ${JOBS} \
 && test -f build/px4_sitl_default/src/modules/simulation/gz_plugins/libMotorFailurePlugin.so

# Definisi pesan PX4, branch harus sama dengan versi PX4 di atas
RUN mkdir -p /opt/px4_ros/src \
 && git clone -q --depth 1 --branch release/${PX4_MSGS_BRANCH} https://github.com/PX4/px4_msgs.git /opt/px4_ros/src/px4_msgs \
 && cd /opt/px4_ros && source /opt/ros/jazzy/setup.bash \
 && MAKEFLAGS=-j${JOBS} colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log

# YOLO di venv terpisah. NumPy < 2 karena rclpy dan OpenCV bawaan ROS dikompilasi untuk NumPy 1.
RUN python3 -m venv --system-site-packages /opt/yolo \
 && /opt/yolo/bin/pip install --no-cache-dir "numpy==1.26.4" "opencv-python==4.11.0.86" ultralytics==8.4.253 \
 && /opt/yolo/bin/python -c "import cv2, numpy, torch, ultralytics; print(torch.__version__)"

# OpenVINS (odometri kamera + IMU). Resminya hanya sampai Humble: di Jazzy header *.h ini sudah menjadi *.hpp.
# Perubahan kedua (VioManager.h): aslinya odometri baru terbit setelah drone bergerak, padahal PX4 butuh posisi
# untuk lepas landas.
ARG OPENVINS_COMMIT=69488123ed9362dd44b6f28e7f4680abbff1442b
RUN apt-get update && apt-get install -y --no-install-recommends libceres-dev \
      libboost-date-time-dev libboost-filesystem-dev libboost-system-dev libboost-thread-dev \
 && rm -rf /var/lib/apt/lists/* \
 && git clone -q https://github.com/rpng/open_vins.git /opt/openvins/src/open_vins \
 && cd /opt/openvins && git -C src/open_vins checkout -q ${OPENVINS_COMMIT} \
 && sed -i -E 's#<((tf2_geometry_msgs|image_transport|cv_bridge)/[a-z0-9_]+)\.h>#<\1.hpp>#' \
      src/open_vins/ov_msckf/src/ros/ROS2Visualizer.h src/open_vins/ov_msckf/src/ros/ROSVisualizerHelper.h \
 && sed -i 's/return is_initialized_vio && timelastupdate != -1;/return is_initialized_vio;/' \
      src/open_vins/ov_msckf/src/core/VioManager.h \
 && grep -q 'return is_initialized_vio;' src/open_vins/ov_msckf/src/core/VioManager.h \
 && source /opt/ros/jazzy/setup.bash \
 && MAKEFLAGS=-j${JOBS} colcon build --executor sequential --packages-select ov_core ov_init ov_msckf \
      --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log
