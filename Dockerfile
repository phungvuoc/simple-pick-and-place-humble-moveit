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
    xfce4-terminal \
    tigervnc-standalone-server \
    tigervnc-common \
    novnc \
    websockify \
    x11-xserver-utils \
    dbus-x11 \
    xfonts-base \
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
    # ROS2 Control packages (missing dependencies)
    ros-humble-controller-manager \
    ros-humble-joint-state-broadcaster \
    ros-humble-joint-trajectory-controller \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-moveit-configs-utils \
    # Additional useful packages
    ros-humble-gazebo-ros-pkgs \
    ros-humble-demo-nodes-cpp \
    ros-humble-demo-nodes-py \
    && rm -rf /var/lib/apt/lists/*

# Configure VNC for root user
RUN mkdir -p /root/.vnc

# Set VNC password (using a simple password, or set up passwordless)
RUN echo "password" | vncpasswd -f > /root/.vnc/passwd && \
    chmod 600 /root/.vnc/passwd

# Create VNC startup script
RUN echo '#!/bin/bash\n\
export USER=root\n\
export HOME=/root\n\
export DISPLAY=:1\n\
unset SESSION_MANAGER\n\
unset DBUS_SESSION_BUS_ADDRESS\n\
\n\
# Start DBus\n\
if [ -z "$DBUS_SESSION_BUS_ADDRESS" ]; then\n\
    eval $(dbus-launch --sh-syntax --exit-with-session)\n\
fi\n\
\n\
# Load X resources if available\n\
[ -r $HOME/.Xresources ] && xrdb $HOME/.Xresources\n\
\n\
# Set background\n\
xsetroot -solid grey\n\
\n\
# Start window manager\n\
exec startxfce4\n' > /root/.vnc/xstartup && \
    chmod +x /root/.vnc/xstartup

# Setup ROS2 environment in bashrc
RUN sed -i 's/^#force_color_prompt=yes/force_color_prompt=yes/' /root/.bashrc && \
    echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc && \
    echo 'if [ -f /root/workspace/install/setup.bash ]; then source /root/workspace/install/setup.bash; fi' >> /root/.bashrc && \
    echo 'export DISPLAY=:1' >> /root/.bashrc && \
    echo 'cd /root/workspace' >> /root/.bashrc && \
    echo '# Auto-start VNC services if not running (with delay)' >> /root/.bashrc && \
    echo 'if ! pgrep -f "websockify.*6080" > /dev/null 2>&1; then' >> /root/.bashrc && \
    echo '    echo "VNC services not detected, starting..."' >> /root/.bashrc && \
    echo '    nohup /start-vnc.sh > /dev/null 2>&1 &' >> /root/.bashrc && \
    echo 'else' >> /root/.bashrc && \
    echo '    echo "VNC services already running. Access at: http://localhost:6080/vnc.html"' >> /root/.bashrc && \
    echo 'fi' >> /root/.bashrc

# Create workspace directory
RUN mkdir -p /root/workspace

# Create startup script
RUN echo '#!/bin/bash\n\
# Set environment variables\n\
export USER=root\n\
export HOME=/root\n\
export DISPLAY=:1\n\
\n\
# Kill any existing VNC servers\n\
vncserver -kill :1 2>/dev/null || true\n\
\n\
# Wait a moment for cleanup\n\
sleep 2\n\
\n\
# Start VNC server with TigerVNC (localhost only)\n\
vncserver :1 -geometry 1920x1080 -depth 24 -localhost yes\n\
\n\
# Wait for VNC server to start\n\
sleep 3\n\
\n\
# Start noVNC web interface\n\
websockify --web /usr/share/novnc 6080 localhost:5901 &\n\
\n\
echo "VNC services started successfully!"\n\
echo "Access noVNC at: http://localhost:6080/vnc.html"\n\
echo "VNC password: password"\n' > /start.sh && \
    chmod +x /start.sh

# Create a script that runs VNC services in background
RUN echo '#!/bin/bash\n\
# Set environment variables\n\
export USER=root\n\
export HOME=/root\n\
export DISPLAY=:1\n\
\n\
# Check if services are already running\n\
if pgrep -f "websockify.*6080" > /dev/null 2>&1; then\n\
    echo "VNC services already running!"\n\
    echo "Access noVNC at: http://localhost:6080/vnc.html"\n\
    echo "VNC password: password"\n\
    exit 0\n\
fi\n\
\n\
# Kill any existing VNC servers\n\
vncserver -kill :1 2>/dev/null || true\n\
pkill -f "websockify.*6080" 2>/dev/null || true\n\
\n\
# Wait a moment for cleanup\n\
sleep 2\n\
\n\
# Start VNC server with TigerVNC (localhost only)\n\
vncserver :1 -geometry 1920x1080 -depth 24 -localhost yes\n\
\n\
# Wait for VNC server to start\n\
sleep 5\n\
\n\
# Check if VNC is accessible (more reliable than process check)\n\
if [ ! -f /tmp/.X1-lock ]; then\n\
    echo "WARNING: VNC server may not have started properly"\n\
    # Continue anyway as the server message showed it started\n\
fi\n\
\n\
# Start noVNC in background\n\
nohup websockify --web /usr/share/novnc 6080 localhost:5901 > /tmp/websockify.log 2>&1 &\n\
\n\
# Wait and verify websockify started\n\
sleep 2\n\
if pgrep -f "websockify.*6080" > /dev/null 2>&1; then\n\
    echo "VNC services started successfully!"\n\
    echo "Access noVNC at: http://localhost:6080/vnc.html"\n\
    echo "VNC password: password"\n\
else\n\
    echo "ERROR: WebSockify failed to start!"\n\
    exit 1\n\
fi\n' > /start-vnc.sh && \
    chmod +x /start-vnc.sh

# Expose ports
EXPOSE 6080

# Create a VNC health check script
RUN echo '#!/bin/bash\n\
echo "=== VNC Health Check ==="\n\
echo "VNC Server: $(pgrep -f "Xtigervnc.*:1" > /dev/null && echo "✓ Running" || echo "✗ Not running")"\n\
echo "WebSockify: $(pgrep -f "websockify.*6080" > /dev/null && echo "✓ Running" || echo "✗ Not running")"\n\
echo "Ports:"\n\
netstat -tln | grep -E "(5901|6080)" | head -2\n\
echo "Access: http://localhost:6080/vnc.html (password: password)"\n' > /check-vnc.sh && \
    chmod +x /check-vnc.sh

# Set working directory
WORKDIR /root/workspace
