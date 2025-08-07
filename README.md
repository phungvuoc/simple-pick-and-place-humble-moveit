# Van Robot ROS2 MoveIt Project

## 1. Introduction

This project provides a ROS2-Humble-based simulation and motion planning environment for a 6-axis robotic arm ("van_robot") using MoveIt. It includes robot description, MoveIt configuration, motion planning services, and visualization tools. The system supports planning to arbitrary poses, smooth trajectory generation, obstacle avoidance, and pick-and-place operations. This is an implementation  of the task interview from Sereact for the position Robotics Engineer.

## 2. Usage

### 2.1. Setup

1. **Install Docker and Visual Studio Code (VS Code)**
2. **Install the Dev Container extension in VS Code**
3. **Start Docker and click on "Reopen in Container" in VS Code**
4. **Access the visualization in your browser at http://localhost:6080/vnc.html (passwort is "password")**

### 2.2. Usage example:

#### In the first terminal:
- **Build the project:**
  ```sh
  cd /root/workspace
  colcon build --symlink-install
  ```
- **Launch to get robot description and visualize robot in RViz:**
  ```sh
  ros2 launch van_robot_moveit_config demo.launch.py
  ```

#### In the second terminal:
- **Run the node to start ROS service to get user input:**
  ```sh
  ros2 run van_robot_core my_node.py
  ```
- **Or for a simple pick and place, run the python script:**
  ```sh
  python3 /root/workspace/src/van_robot/van_robot_core/scripts/core_planner.py
  ```

#### In the third terminal:
- **Plan from the current pose to the target pose (Cartesian position and orientation):**
  ```sh
  ros2 service call /plan_to_pose van_robot_core/srv/PlanToPose "{x: 0.365, y: 0.256, z: 0.455, roll: 30.0, pitch: 90.0, yaw: 45.0}"
  ```
- **Plan and execute:**
  ```sh
  ros2 service call /plan_and_execute_to_pose van_robot_core/srv/PlanAndExecuteToPose "{x: 0.0, y: 0.0, z: 0.680, roll: -35.0, pitch: 90.0, yaw: 45.0}"
  ```
- **Add a simple box obstacle:**
  ```sh
  ros2 service call /add_box_obstacle van_robot_core/srv/AddBoxObstacle "{x: 0.6, y: 0.0, z: 0.3, size_x: 0.2, size_y: 0.1, size_z: 0.6}"
  ```
> **Note:**  
> Before running any ROS2 commands in each terminal, make sure to source the following setup files:
> ```sh
> source /opt/ros/humble/setup.bash
> source /root/workspace/install/setup.bash
> ```

## 3. Explanation

### 3.1. Environment

- **Docker & Dev Containers**: Ensures a consistent and reproducible development environment across different systems.
- **ROS2 Humble**: Provides the middleware for robot communication, node management, and service handling.
- **MoveIt**: Used for motion planning, kinematics, and collision checking.  
  Because there is no `moveit_py` Python API available in ROS2 Humble, the custom planning is implemented using ROS2 services and Python nodes that interact with MoveIt through ROS interfaces.
- **RViz**: Visualization tool for robot state, planned trajectories, and obstacles.

### 3.2. Packages

- **van_robot_support**: Contains the robot's URDF/XACRO description, RViz configuration, and launch files for basic visualization.
Example to view robot only:
  ```sh
  ros2 launch van_robot_support view_robot.launch.py
  ```
- **van_robot_moveit_config**: Provides MoveIt configuration, planners, controllers, and launch files for motion planning and execution. This package was created using the
- **van_robot_core**: Implements Python nodes and ROS2 services for planning, execution, and obstacle management.

### 3.3. Robot Arm Structure

- 6-axis robotic arm modeled after the KUKA KR6 R900 sixx; the mesh is simplified for simulation.
- Links: `base_link`, `link_1` ... `link_6`, `tool0` (end effector).
- Joints: `joint_1` ... `joint_6` (all revolute).
- Robot structure and kinematics are defined in URDF/XACRO files: `van_robot.urdf.xacro` of the package **van_robot_support** and files in **config** of **van_robot_moveit_config**.

### 3.4. Plan to Pose

- The `/plan_to_pose` service accepts a target pose (Cartesian position in x, y, z, and orientation in roll, pitch, yaw).

Core method of `CorePlanner`: `plan_to_pose_in_joint_space`
- Takes the target pose in Cartesian coordinates and performs:
  1. Validation that the target position is within workspace limits.
  2. Reachability check using inverse kinematics.
  3. Verification that the solution respects joint limits.
  4. Creation of appropriate constraints for MoveIt planning.
  5. Motion planning using the configured default planner (RRTConnect from OMPL) with collision checking from MoveIt.
  6. Validation of the generated plan for safety.

- Example usage:
  ```sh
  ros2 service call /plan_to_pose van_robot_core/srv/PlanToPose "{x: ..., y: ..., z: ..., roll: ..., pitch: ..., yaw: ...}"
  ```

### 3.5. Smooth Movement

- Although MoveIt already smooths the generated joint trajectory, an additional method, `_smooth_joint_positions`, is implemented using B-spline interpolation for further smoothing.
- According to the task requirements, the methods `_smooth_positions` and `_smooth_orientations` are also implemented using linear interpolation in Cartesian space.
- For simple pick-and-place tasks, where the exact path of the end effector is not critical, smoothing in Cartesian space is not recommended. This is because it introduces complexity due to the need for inverse kinematics. For 6-axis robot arms, motion planning in joint space is generally more practical.
- However, for tasks that require high path accuracy, such as continuous welding, planning and smoothing in Cartesian space is recommended.

### 3.6. Execution and Visualization

- Trajectories can be executed using the `/plan_and_execute_to_pose` service.
- RViz provides real-time visualization of the robot, planned paths, and obstacles.
- Users can monitor execution and verify motion plans visually.
- Check the "loop Animation" option in RViz to see the planned trajectory animation.

### 3.7. Obstacle Avoidance

- Obstacles can be added dynamically to the planning scene using the `/add_box_obstacle` service.
- The planner automatically avoids all known obstacles during trajectory generation.
- Example usage:
  ```sh
  ros2 service call /add_box_obstacle van_robot_core/srv/AddBoxObstacle "{x: ..., y: ..., z: ..., size_x: ..., size_y: ..., size_z: ...}"
  ```

### 3.8. Pick and Place

- A simple pick-and-place routine with collision avoidance is implemented in the `simple_pick_and_place` function of `core_planner.py`. This example uses predefined poses and ground truth positions, without any vision-based object detection.
- The simulation of picking up or placing objects (i.e., grasping and releasing) is not implemented. Simulating these actions would require advanced force control and grasp simulation, which are beyond the current my current knowledge and time constraints of this task.