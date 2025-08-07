install docker, vs code
install dev container in vs code

start docker
open in container

open terminal of vs code

cd /root/workspace

colcon build --symlink-install
ros2 launch van_robot_moveit_config demo.launch.py

new terminal
python3 /root/workspace/src/van_robot/van_robot_core/scripts/core_planner.py

or 
ros2 run van_robot_core my_node.py


new terminal:
ros2 service call /plan_to_pose van_robot_core/srv/PlanToPose "{x: 0.365, y: 0.256, z: 0.455, roll: 30.0, pitch: 90.0, yaw: 45.0}"

ros2 service call /plan_and_execute_to_pose van_robot_core/srv/PlanAndExecuteToPose "{x: 0.0, y: 0.0, z: 0.680, roll: -35.0, pitch: 90.0, yaw: 45.0}"

ros2 service call /add_box_obstacle van_robot_core/srv/AddBoxObstacle "{x: 0.6, y: 0.0, z: 0.3, size_x: 0.2, size_y: 0.1, size_z: 0.6}"