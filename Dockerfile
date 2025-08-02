# Use official ROS2 Humble base image with desktop lite
FROM osrf/ros:humble-desktop

# Set environment variables
ENV DEBIAN_FRONTEND=noninteractive
ENV DISPLAY=:1
ENV VNC_PORT=5901
ENV NO_VNC_PORT=6080

# Install system dependencies
RUN apt-get update && apt-get install -y \
    # VNC and desktop environment
    xfce4 \
    xfce4-goodies \
    tightvncserver \
    novnc \
    websockify \
    # Development tools
    git \
    curl \
    wget \
    vim \
    nano \
    python3-pip \
    python3-colcon-common-extensions \
    # ROS2 development tools
    ros-humble-moveit \
    ros-humble-moveit-visual-tools \
    ros-humble-moveit-servo \
    ros-humble-moveit-planners-ompl \
    ros-humble-moveit-simple-controller-manager \
    ros-humble-moveit-setup-assistant \
    ros-humble-joint-state-publisher-gui \
    ros-humble-robot-state-publisher \
    ros-humble-rviz2 \
    ros-humble-rqt \
    ros-humble-rqt-common-plugins \
    # Additional useful packages
    ros-humble-gazebo-ros-pkgs \
    ros-humble-demo-nodes-cpp \
    ros-humble-demo-nodes-py \
    && rm -rf /var/lib/apt/lists/*

# Configure VNC for root user
RUN mkdir -p /root/.vnc

# Create VNC startup script
RUN echo '#!/bin/bash\n\
export USER=root\n\
export HOME=/root\n\
unset SESSION_MANAGER\n\
unset DBUS_SESSION_BUS_ADDRESS\n\
xrdb $HOME/.Xresources\n\
xsetroot -solid grey\n\
startxfce4 &\n' > /root/.vnc/xstartup && \
    chmod +x /root/.vnc/xstartup

# Setup ROS2 environment in bashrc
RUN sed -i 's/^#force_color_prompt=yes/force_color_prompt=yes/' /root/.bashrc && \
    echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc && \
    echo 'if [ -f /root/workspace/install/setup.bash ]; then source /root/workspace/install/setup.bash; fi' >> /root/.bashrc && \
    echo 'export DISPLAY=:1' >> /root/.bashrc && \
    echo 'cd /root/workspace' >> /root/.bashrc

# Create workspace directory
RUN mkdir -p /root/workspace

# Create startup script
RUN echo '#!/bin/bash\n\
# Set environment variables\n\
export USER=root\n\
export HOME=/root\n\
\n\
# Start VNC server\n\
vncserver :1 -geometry 1280x800 -depth 24\n\
\n\
# Start noVNC\n\
websockify --web /usr/share/novnc 6080 localhost:5901 &\n\
\n\
# Keep container running\n\
tail -f /dev/null\n' > /start.sh && \
    chmod +x /start.sh

# Expose ports
EXPOSE 5901 6080

# Set working directory
WORKDIR /root/workspace

# Start services
CMD ["/start.sh"]
