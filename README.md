# ROS2 Humble Dev Container with MoveIt and VNC

This dev container provides a complete ROS2 Humble development environment with MoveIt and browser-based VNC access.

## Features

- **ROS2 Humble**: Desktop lite installation with development tools
- **MoveIt**: Motion planning framework for ROS2
- **VNC Access**: Desktop environment accessible through web browser
- **Development Tools**: VS Code extensions for ROS2 development

## Quick Start

1. Open this folder in VS Code
2. When prompted, click "Reopen in Container" or use Command Palette: `Dev Containers: Reopen in Container`
3. Wait for the container to build (first time may take several minutes)
4. Access the desktop environment at: http://localhost:6080
5. No password required - direct access to the desktop

## Included Packages

- ROS2 Humble Desktop (lite version for faster builds)
- MoveIt planning framework
- MoveIt Setup Assistant (GUI tool for robot configuration)
- Gazebo simulation
- RViz2 visualization
- RQt tools and plugins
- Python3 and Colcon build tools

## Usage

### Terminal Access
Every terminal automatically sources ROS2 setup:
```bash
# ROS2 is already sourced - ready to use!
ros2 topic list
```

### Building ROS2 Packages
```bash
# Create a workspace
mkdir -p ~/workspace/src
cd ~/workspace

# Build packages
colcon build
source install/setup.bash
```

### Using MoveIt
```bash
# Launch MoveIt demo
ros2 launch moveit2_tutorials demo.launch.py
```

### MoveIt Setup Assistant
```bash
# Launch the Setup Assistant GUI (requires VNC desktop)
ros2 launch moveit_setup_assistant setup_assistant.launch.py
```

### VNC Access
- **Web Browser**: http://localhost:6080 (recommended)
- **VNC Client**: localhost:5901
- **Password**: None (passwordless access)

## Ports

- `5901`: VNC Server
- `6080`: noVNC Web Interface (auto-opens in browser)

## VS Code Extensions

The following extensions are automatically installed:
- C/C++ tools
- Python support
- ROS extension
- CMake tools
- XML and YAML support

## Troubleshooting

### VNC Not Working
If the desktop doesn't appear:
1. Open terminal in VS Code
2. Restart VNC: `vncserver -kill :1 && vncserver :1`
3. Refresh browser page

### ROS2 Commands Not Found
The environment should be automatically sourced, but if needed:
```bash
source /opt/ros/humble/setup.bash
```
