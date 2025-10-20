FROM nvidia/cuda:12.1.0-cudnn8-runtime-ubuntu20.04

# Setup
RUN apt-get update \
 && export TZ="America/New_York" \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y keyboard-configuration \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y tzdata \
 && DEBIAN_FRONTEND=noninteractive apt-get install -y locales \
 && ln -fs "/usr/share/zoneinfo/$TZ" /etc/localtime \
 && dpkg-reconfigure --frontend noninteractive tzdata \
 && apt-get clean \
 && apt-get install -y --no-install-recommends \
 lsb-release \
 libgl1-mesa-dri

ARG DEBIAN_FRONTEND=noninteractive
RUN dpkg-reconfigure locales

# Install the basics
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
 vim tmux cmake gcc g++ git build-essential sudo wget curl zip unzip
 
# Install ROS Noetic
RUN sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list' \
 && sudo curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add - \
 && sudo apt-get update \
 && sudo apt-get install -y \
    python3-catkin-tools \
    python3-rosdep \
    python3-rosinstall \
    ros-noetic-desktop-full

RUN sudo rosdep init \
 && sudo apt-get clean

RUN rosdep update

RUN sudo apt-get install -y python3-pip

# Install Mediapipe and dependencies
RUN sudo apt-get update \
 && sudo apt-get install -y \
    libglib2.0-0 libsm6 libxext6 libxrender-dev libgl1-mesa-glx \
    python3-opencv python3-pyqt5 python3-pyqt5.qtsvg qt5-default

RUN pip3 install --no-cache-dir \
    mediapipe opencv-python numpy==1.23 pandas==1.5.3 scipy matplotlib pyqtgraph

# Add a user
ARG user_id
ARG username=dtc
ENV USER=${username}
ENV USER_HOME=/home/${USER}

RUN useradd -U --uid ${user_id} -ms /bin/bash ${USER} \
 && echo "${USER}:${USER}" | chpasswd \
 && adduser ${USER} sudo \
 && echo "${USER} ALL=NOPASSWD: ALL" >> /etc/sudoers.d/${USER}

# Set locales
RUN sed -i -e 's/# en_US.UTF-8 UTF-8/en_US.UTF-8 UTF-8/' /etc/locale.gen && \
    locale-gen
ENV LC_ALL en_US.UTF-8
ENV LANG en_US.UTF-8
ENV LANGUAGE en_US:en

USER ${USER}

# Create workspace and copy your packages
RUN mkdir -p ${USER_HOME}/ws/src
COPY ./src ${USER_HOME}/ws/src/

# Fix permissions
RUN sudo chown -R ${USER}:${USER} ${USER_HOME}/ws

# Grant device access
RUN sudo adduser ${USER} dialout
RUN sudo adduser ${USER} tty 
RUN sudo adduser ${USER} plugdev

# Setup environment
ARG NAME
ENV ROBOT=$NAME
RUN sudo chown ${USER}:${USER} ${USER_HOME}/.bashrc \
 && /bin/sh -c 'echo ". /opt/ros/noetic/setup.bash" >> ${USER_HOME}/.bashrc' \
 && /bin/sh -c 'echo "source ~/ws/devel/setup.bash" >> ${USER_HOME}/.bashrc' \
 && echo 'export PS1="\[$(tput setaf 2; tput bold)\]\u\[$(tput setaf 7)\]@\[$(tput setaf 3)\]\h\[$(tput setaf 7)\]:\[$(tput setaf 4)\]\W\[$(tput setaf 7)\]$ \[$(tput sgr0)\]"' >> ~/.bashrc

# Copy entrypoint
USER root
COPY ./entrypoint.bash ${USER_HOME}/entrypoint.bash
RUN chmod +x ${USER_HOME}/entrypoint.bash
USER dtc

# Build the ROS workspace 
ENV RUN=true

RUN rosdep update && \
    bash -c '  source /opt/ros/noetic/setup.bash && \
              cd /home/dtc/ws && \
              rosdep install --from-paths src --ignore-src -r -y && \
              catkin config --extend /opt/ros/noetic && \
              catkin build --no-status -DCMAKE_BUILD_TYPE=Release'

# Set the entrypoint
ENTRYPOINT ["/bin/bash", "/home/dtc/entrypoint.bash"]
