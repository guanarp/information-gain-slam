FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# Install ROS 2 Jazzy navigation, SLAM, Gazebo Harmonic, TurtleBot3, visualization, and dev tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    git \
    curl \
    tmux \
    vim \
    mesa-utils \
    libgl1 \
    libegl1 \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-pip \
    python3-numpy \
    python3-scipy \
    python3-pytest \
    python3-skimage \
    python3-matplotlib \
    python3-yaml \
    ros-jazzy-ros-gz \
    ros-jazzy-ament-index-python \
    ros-jazzy-nav2-common \
    ros-jazzy-ros2bag \
    ros-jazzy-rosbag2-py \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-turtlebot3-description \
    ros-jazzy-turtlebot3-gazebo \
    ros-jazzy-turtlebot3-teleop \
    ros-jazzy-turtlebot3-navigation2 \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-rviz2 \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-xacro \
    ros-jazzy-tf2-tools \
    ros-jazzy-tf-transformations \
    ros-jazzy-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

COPY docker/cyclonedds.xml /etc/cyclonedds.xml
COPY docker/turtlebot3.env /etc/turtlebot3.env
COPY docker/entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
