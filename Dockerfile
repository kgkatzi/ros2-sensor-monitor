FROM ros:humble-ros-base

ARG USERNAME=ros
ARG UID=1000
ARG GID=1000

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        python3-colcon-common-extensions \
        ros-humble-ament-cmake-gtest \
        ros-humble-ros-gz-sim \
        ros-humble-ros-gz-bridge \
        ros-humble-xacro \
        ros-humble-robot-state-publisher \
        ros-humble-teleop-twist-keyboard \
        ros-humble-tf2-tools \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        ros-humble-slam-toolbox \
        ros-humble-rviz2 \
        ros-humble-cv-bridge \
        libopencv-dev \
        ros-humble-rqt-image-view \
        ros-humble-image-view \
        liburdfdom-tools \
        graphviz \
        libgl1-mesa-dri \
        mesa-utils \
    && rm -rf /var/lib/apt/lists/*
    
RUN groupadd --gid ${GID} ${USERNAME} \
    && useradd --uid ${UID} --gid ${GID} --create-home --shell /bin/bash ${USERNAME}

RUN echo "source /opt/ros/humble/setup.bash" >> /home/${USERNAME}/.bashrc \
    && echo "[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash" >> /home/${USERNAME}/.bashrc

WORKDIR /ws
RUN chown ${USERNAME}:${USERNAME} /ws

USER ${USERNAME}

CMD ["bash"]