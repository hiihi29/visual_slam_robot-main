FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    python3-colcon-common-extensions \
    python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

# ROS Humble's ros_gz packages select Gazebo Fortress (ignition-gazebo6).
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ros-gz \
    ros-humble-robot-localization \
    ros-humble-rviz2 \
    libgl1-mesa-dri \
    libglx-mesa0 \
    mesa-utils \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-joint-state-publisher-gui \
    ros-humble-robot-state-publisher \
    ros-humble-xacro \
    && rm -rf /var/lib/apt/lists/*

# Bringup opens keyboard control in a terminal in the same container.
RUN apt-get -o Acquire::Retries=2 -o Acquire::http::Timeout=25 update \
    && apt-get -o Acquire::Retries=2 -o Acquire::http::Timeout=25 install -y --no-install-recommends \
       ros-humble-teleop-twist-keyboard xterm \
    && rm -rf /var/lib/apt/lists/*

# Dependencies for colcon launch tests and exporting the architecture diagram.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ament-cmake-pytest \
    ros-humble-launch-testing-ament-cmake \
    python3-pytest python3-yaml python3-matplotlib \
    python3-opencv python3-numpy python3-scipy python3-pil fonts-dejavu-core \
    && rm -rf /var/lib/apt/lists/*

# RGB-D visual odometry and RTAB-Map, in the same Humble container as Gazebo.
RUN apt-get -o Acquire::Retries=2 -o Acquire::http::Timeout=25 update \
    && apt-get -o Acquire::Retries=2 -o Acquire::http::Timeout=25 install -y --no-install-recommends \
       ros-humble-rtabmap-odom ros-humble-rtabmap-slam \
       ros-humble-rtabmap-launch ros-humble-rtabmap-viz \
    && rm -rf /var/lib/apt/lists/*

# Interactive shells opened with `docker compose exec dev bash` load ROS.
RUN printf '\nsource /opt/ros/humble/setup.bash\nif [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi\n' >> /etc/bash.bashrc

WORKDIR /ros2_ws

CMD ["sleep", "infinity"]
