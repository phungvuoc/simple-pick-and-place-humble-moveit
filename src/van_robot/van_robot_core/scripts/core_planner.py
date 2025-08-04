#!/usr/bin/env python3

import time
import threading
import rclpy
import geometry_msgs.msg
import numpy as np
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState
from robot_config import RobotConfig
from pose_tuple import PoseTuple


class CorePlanner(Node):
    def __init__(self):
        super().__init__("core_planner")
        self.logger = self.get_logger()

        # Declare parameters that match the launch file
        self.declare_parameter("base_frame", "world")

        # Get parameters
        self.base_frame = (
            self.get_parameter("base_frame").get_parameter_value().string_value
        )

        # Load robot configuration
        self.robot_config = RobotConfig()

        # Validate configuration
        valid, issues = self.robot_config.validate_configuration()
        if not valid:
            self.logger.error(f"Invalid robot configuration: {issues}")
            raise RuntimeError("Invalid robot configuration")

        # Action client for move group
        self._move_group_client = ActionClient(self, MoveGroup, "/move_action")

        # Service clients
        self._planning_scene_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )
        self._fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik")

        # Current state tracking
        self._current_joint_state = None

        # Joint state subscriber
        self._joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10
        )

        # Print configuration for verification
        self.robot_config.print_configuration()
        self.logger.info(
            f"Core planner initialized for planning group: {self.robot_config.planning_group}"
        )

    def _wait_for_services(self):
        """Wait for MoveIt services to be available"""
        self.logger.info("Waiting for MoveIt services...")

        services = [
            (self._move_group_client, "Move group action server"),
            (self._planning_scene_client, "Planning scene service"),
            (self._fk_client, "Forward kinematics service"),
            (self._ik_client, "Inverse kinematics service"),
        ]

        for service, name in services:
            if hasattr(service, "wait_for_server"):
                if not service.wait_for_server(timeout_sec=10.0):
                    self.logger.error(f"{name} not available")
                    return False
            else:
                if not service.wait_for_service(timeout_sec=10.0):
                    self.logger.error(f"{name} not available")
                    return False

        self.logger.info("All MoveIt services are ready")
        return True

    def _joint_state_callback(self, msg):
        """Callback for joint state updates"""
        self._current_joint_state = msg

    def _wait_for_joint_states(self, timeout=5.0):
        """Wait for joint state messages to arrive"""
        self.logger.info("Waiting for joint states...")
        start_time = self.get_clock().now()

        while self._current_joint_state is None:
            rclpy.spin_once(self, timeout_sec=0.1)

            # Check timeout
            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
            if elapsed > timeout:
                self.logger.error(f"Timeout waiting for joint states after {timeout}s")
                return False

        self.logger.info("Joint states received")
        return True

    def _get_current_pose(self):
        """Get current end effector pose using forward kinematics"""
        if self._current_joint_state is None:
            self.logger.warn("No joint states available")
            return None
        
        # Create FK request
        fk_request = GetPositionFK.Request()
        fk_request.header.frame_id = self.base_frame
        fk_request.header.stamp = self.get_clock().now().to_msg()
        fk_request.fk_link_names = [self.robot_config.end_effector_link]
        
        # Set corrected joint state
        fk_request.robot_state.joint_state = self._current_joint_state

        # Call FK service synchronously
        try:
            response = self._fk_client.call(fk_request)
            if response and len(response.pose_stamped) > 0:
                geometry_pose = response.pose_stamped[0].pose
                return PoseTuple.from_geometry_msg(geometry_pose)
            
        except Exception as e:
            self.logger.error(f"FK service call failed: {e}")

        return None
    
    def plan_to_pose(self, target_pose):
        """Plan motion to a target pose"""
        # Implementation for pose-based planning
        pass

    def plan_to_joint_state(self, joint_values):
        """Plan motion to target joint values"""
        # Implementation for joint-based planning
        pass

    def execute_plan(self, plan):
        """Execute a motion plan"""
        # Implementation for plan execution
        pass

    def setup(self):
        """Setup MoveIt components"""
        self.logger.info("Setting up MoveIt components...")

        if not self._wait_for_services():
            self.logger.error("Required services not available")
            return False

        # Wait for joint states to arrive
        if not self._wait_for_joint_states():
            self.logger.error("Failed to receive joint states")
            return False

        self.logger.info("MoveIt setup complete")
        return True

    def start(self, base_frame):
        """Start the main application logic"""
        self.logger.info(f"Starting core planner with base frame: {base_frame}")

        # Test getting current pose
        current_pose = self._get_current_pose()
        if current_pose:
            self.logger.info(f"Current end effector pose: {current_pose}")
        else:
            self.logger.warn("Could not get current pose")


if __name__ == "__main__":
    rclpy.init()

    try:
        # Create the CorePlanner node
        planner = CorePlanner()

        # Get base frame parameter
        base_frame = (
            planner.get_parameter("base_frame").get_parameter_value().string_value
        )

        # Wait for the vision node to receive data
        time.sleep(5.0)

        # Start spinning in a background thread so MoveIt internals can execute
        def worker():
            rclpy.spin(planner)

        worker_thread = threading.Thread(target=worker)
        worker_thread.daemon = True
        worker_thread.start()

        # Perform MoveIt initialization
        if not planner.setup():
            planner.logger.error("Setup failed")
            exit(1)

        # Start the main application logic
        planner.start(base_frame)

        # Keep the main thread alive
        try:
            while rclpy.ok():
                time.sleep(0.1)
        except KeyboardInterrupt:
            planner.logger.info("Shutting down core planner")

    except Exception as e:
        if "planner" in locals():
            planner.logger.error(f"Error in core planner: {e}")
        else:
            print(f"Error creating planner: {e}")
    finally:
        # Shutdown ROS
        rclpy.shutdown()

        # Wait for the background worker to terminate
        if "worker_thread" in locals():
            worker_thread.join(timeout=2.0)

        if "planner" in locals():
            planner.destroy_node()
