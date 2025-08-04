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
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, JointConstraint, WorkspaceParameters
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from shape_msgs.msg import SolidPrimitive
from robot_config import RobotConfig
from pose_tuple import PoseTuple


class CorePlanner(Node):
    def __init__(self):
        super().__init__("core_planner")
        self.logger = self.get_logger()

        # Declare parameters that match the launch file
        self.declare_parameter("base_frame", "world")
        self.declare_parameter("default_planner", "RRTConnect")
        
        # Get parameters
        self.base_frame = (
            self.get_parameter("base_frame").get_parameter_value().string_value
        )
        self.default_planner = (
            self.get_parameter("default_planner").get_parameter_value().string_value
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

        self.logger.info(
            f"Core planner initialized for planning group: {self.robot_config.planning_group}, default planner: {self.default_planner}"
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

    def _joint_state_callback(self, msg):
        """Callback for joint state updates"""
        self._current_joint_state = msg

    def _get_pose_from_joint_states(self, joint_state: JointState):
        """Get the end effector pose from the joint states using FK"""
        if joint_state is None:
            self.logger.warn("Joint state unavailable for pose calculation")
            return None
        # Create FK request
        fk_request = GetPositionFK.Request()
        fk_request.header.frame_id = self.base_frame
        fk_request.header.stamp = self.get_clock().now().to_msg()
        fk_request.fk_link_names = [self.robot_config.end_effector_link]
        fk_request.robot_state.joint_state = joint_state
        # Call FK service synchronously
        try:
            response = self._fk_client.call(fk_request)
            if response and len(response.pose_stamped) > 0:
                geometry_pose = response.pose_stamped[0].pose
                return PoseTuple.from_geometry_msg(geometry_pose)
        except Exception as e:
            self.logger.error(f"FK service call failed: {e}")
        return None

    def _get_current_pose(self):
        """Get current end effector pose using forward kinematics"""
        if self._current_joint_state is None:
            self.logger.warn("Current joint state is not available")
            return None
            
        pose = self._get_pose_from_joint_states(self._current_joint_state)
        if pose is None:
            self.logger.error("Failed to compute current pose from joint state")
            return None

        return pose

    def _check_pose_within_workspace(self, pose: PoseTuple):
        """Check that the target pose is in workspace limits"""
        if pose is None:
            return False
            
        # Check position bounds (reasonable workspace)
        position = pose.position
        
        # Check with workspace limits from robot configuration
        workspace_limits = self.robot_config.get_workspace_limits()
        if not (workspace_limits['x_min'] <= position[0] <= workspace_limits['x_max'] and
                workspace_limits['y_min'] <= position[1] <= workspace_limits['y_max'] and
                workspace_limits['z_min'] <= position[2] <= workspace_limits['z_max']):
            self.logger.warn(f"Target position outside expected workspace: {position}")
            return False
            
        # Check quaternion validity
        quat = pose.orientation
        quat_norm = np.linalg.norm(quat)
        if abs(quat_norm - 1.0) > 0.1:
            self.logger.warn(f"Invalid quaternion (norm={quat_norm}): {quat}")
            return False
            
        return True
    
    def _check_ik_reachability(self, target_pose: PoseTuple):
        """Check if target pose is reachable using inverse kinematics"""
        # Create IK request
        ik_request = GetPositionIK.Request()
        ik_request.ik_request.group_name = self.robot_config.planning_group
        ik_request.ik_request.robot_state.joint_state = self._current_joint_state
        ik_request.ik_request.avoid_collisions = True
        ik_request.ik_request.timeout.sec = 2
        
        # Set target pose
        pose_stamped = geometry_msgs.msg.PoseStamped()
        pose_stamped.header.frame_id = self.base_frame
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.pose = target_pose.to_geometry_msg()
        
        ik_request.ik_request.pose_stamped = pose_stamped
        ik_request.ik_request.ik_link_name = self.robot_config.end_effector_link
        
        try:
            response = self._ik_client.call(ik_request)
            
            if response and response.solution.joint_state.position:
                return response.solution
                
            else:
                self.logger.warn("No IK solution found")
                return None
                
        except Exception as e:
            self.logger.error(f"IK service call failed: {e}")
            return None
  
    def _set_goal_planning_only(self, goal):
        """Configure goal for planning only (no execution)"""
        goal.planning_options.plan_only = True
        goal.planning_options.look_around = False
        goal.planning_options.look_around_attempts = 0
        goal.planning_options.max_safe_execution_cost = 0.0
        goal.planning_options.replan = False
        goal.planning_options.replan_attempts = 0
        goal.planning_options.replan_delay = 0.0
    
    def _send_goal_to_move_group(self, goal, planning_type=""):
        """Send planning goal to move group and return the validated plan"""
        try:
            # Send goal and wait for acceptance
            future = self._move_group_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            goal_handle = future.result()
            
            if not goal_handle.accepted:
                self.logger.error(f"{planning_type} planning goal was rejected")
                return None
                
            # Wait for planning result
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=15.0)
            if result_future.result() is None:
                self.logger.error(f"{planning_type} planning timed out")
                return None
            # Return the result
            return result_future

        except Exception as e:
            self.logger.error(f"Exception during {planning_type.lower()} planning: {e}")
            return None

    def _log_planning_error(self, error_code, planning_type=""):
        """Log detailed error information for planning failures"""
        error_messages = {
            -1: "PLANNING_FAILED - The planner could not find a solution",
            -2: "INVALID_MOTION_PLAN - The motion plan is invalid",
            -3: "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE - Environment changed",
            -4: "CONTROL_FAILED - Control/execution failed",
            -5: "UNABLE_TO_ACQUIRE_SENSOR_DATA - Sensor data unavailable", 
            -6: "TIMED_OUT - Planning timed out",
            -10: "START_STATE_IN_COLLISION - Start state in collision",
            -12: "GOAL_IN_COLLISION - Goal state in collision",
            -14: "GOAL_CONSTRAINTS_VIOLATED - Goal constraints violated",
            -15: "INVALID_GROUP_NAME - Invalid planning group name",
            -16: "INVALID_GOAL_CONSTRAINTS - Invalid goal constraints",
            -17: "INVALID_ROBOT_STATE - Invalid robot state",
            -31: "NO_IK_SOLUTION - No inverse kinematics solution"
        }
        
        error_msg = error_messages.get(error_code, f"Unknown error code: {error_code}")
        self.logger.error(f"{planning_type} planning failed with error code {error_code}: {error_msg}")
        
        # Additional debugging for specific errors
        if error_code == -4:  # CONTROL_FAILED
            self.logger.error("CONTROL_FAILED suggests an issue with the planning request setup")
            self.logger.error("Check planning group name, end effector link, and goal constraints")
        elif error_code == -15:  # INVALID_GROUP_NAME
            self.logger.error(f"Invalid planning group: '{self.robot_config.planning_group}'")
        elif error_code == -31:  # NO_IK_SOLUTION
            self.logger.error("Target pose is not reachable by the robot")

    def _create_move_group_goal(self, target_pose):
        """Create a MoveGroup goal for Cartesian planning"""
        goal = MoveGroup.Goal()
        goal.request.group_name = self.robot_config.planning_group
        goal.request.num_planning_attempts = 10
        goal.request.allowed_planning_time = 10.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1
        goal.request.planner_id = self.default_planner
        
        # Create pose constraint
        pose_constraint = self._create_pose_constraint(target_pose)
        goal.request.goal_constraints.append(pose_constraint)
        
        # Set workspace constraints
        workspace_limits = self.robot_config.get_workspace_limits()
        workspace_params = WorkspaceParameters()
        workspace_params.header.frame_id = self.base_frame
        workspace_params.min_corner.x = workspace_limits['x_min']
        workspace_params.min_corner.y = workspace_limits['y_min']
        workspace_params.min_corner.z = workspace_limits['z_min']
        workspace_params.max_corner.x = workspace_limits['x_max']
        workspace_params.max_corner.y = workspace_limits['y_max']
        workspace_params.max_corner.z = workspace_limits['z_max']
        goal.request.workspace_parameters = workspace_params
        
        return goal

    def _validate_joint_limits(self, joint_positions):
        """Validate that joint positions are within limits"""
        if not self.robot_config.joint_limits_config:
            self.logger.warn("No joint limits configuration available")
            return True
            
        joint_limits = self.robot_config.joint_limits_config.get('joint_limits', {})
        joint_names = self.robot_config.joint_names
        
        for i, joint_name in enumerate(joint_names):
            if i >= len(joint_positions):
                break
                
            joint_config = joint_limits.get(joint_name, {})
            if not joint_config.get('has_position_limits', False):
                continue
                
            position = joint_positions[i]
            min_pos = joint_config.get('min_position', -np.inf)
            max_pos = joint_config.get('max_position', np.inf)
            
            if not (min_pos <= position <= max_pos):
                self.logger.warn(f"Joint {joint_name} position {position} violates limits [{min_pos}, {max_pos}]")
                return False
                
        return True
    
    def _create_pose_constraint(self, target_pose: PoseTuple):
        """Create pose constraints for MoveIt planning"""
        constraints = Constraints()
        
        # Position constraint with sphere tolerance
        pos_constraint = PositionConstraint()
        pos_constraint.header.frame_id = self.base_frame
        pos_constraint.link_name = self.robot_config.end_effector_link
        
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.05]  # 5cm radius tolerance
        pos_constraint.constraint_region.primitives.append(sphere)
        
        target_point = geometry_msgs.msg.Pose()
        target_point.position.x = float(target_pose.position[0])
        target_point.position.y = float(target_pose.position[1])
        target_point.position.z = float(target_pose.position[2])
        pos_constraint.constraint_region.primitive_poses.append(target_point)
        pos_constraint.weight = 1.0
        
        # Orientation constraint with relaxed tolerances
        orient_constraint = OrientationConstraint()
        orient_constraint.header.frame_id = self.base_frame
        orient_constraint.link_name = self.robot_config.end_effector_link
        orient_constraint.orientation.x = float(target_pose.orientation[0])
        orient_constraint.orientation.y = float(target_pose.orientation[1])
        orient_constraint.orientation.z = float(target_pose.orientation[2])
        orient_constraint.orientation.w = float(target_pose.orientation[3])
        
        # Relaxed orientation tolerances (0.2 radians ≈ 11.5 degrees)
        orient_constraint.absolute_x_axis_tolerance = 0.2
        orient_constraint.absolute_y_axis_tolerance = 0.2
        orient_constraint.absolute_z_axis_tolerance = 0.2
        orient_constraint.weight = 1.0
        
        constraints.position_constraints.append(pos_constraint)
        constraints.orientation_constraints.append(orient_constraint)
        
        return constraints
    
    def _validate_plan(self, plan):
        """Validate that the generated plan is safe and reasonable"""
        if not plan or not plan.joint_trajectory.points:
            return False
            
        points = plan.joint_trajectory.points
        if len(points) < 1:
            return False
            
        # Check that all waypoints have valid joint positions
        for i, point in enumerate(points):
            if not self._validate_joint_limits(point.positions):
                self.logger.warn(f"Waypoint {i} violates joint limits")
                return False
                
        # Check velocity limits if specified
        joint_limits = self.robot_config.joint_limits_config.get('joint_limits', {})
        for i, point in enumerate(points):
            if not point.velocities:
                continue
                
            for j, velocity in enumerate(point.velocities):
                if j >= len(self.robot_config.joint_names):
                    break
                    
                joint_name = self.robot_config.joint_names[j]
                joint_config = joint_limits.get(joint_name, {})
                
                if joint_config.get('has_velocity_limits', False):
                    max_vel = joint_config.get('max_velocity', np.inf)
                    if abs(velocity) > max_vel:
                        self.logger.warn(f"Waypoint {i} joint {joint_name} velocity {velocity} exceeds limit {max_vel}")
                        return False
                        
        self.logger.info("Plan validation successful")
        return True
    
    def plan_to_pose(self, target_pose: PoseTuple):
        """
        Plan motion to a target pose with comprehensive validation.
        
        This method:
        1. Validates the target position is within workspace limits
        2. Checks reachability using inverse kinematics
        3. Ensures the solution respects joint limits
        4. Creates appropriate constraints for MoveIt planning
        5. Validates the generated plan for safety
        
        Args:
            target_pose (PoseTuple): Target end-effector pose
            
        Returns:
            Plan object if successful, None if planning fails
        """
        self.logger.info(f"Planning to target pose: {target_pose}")
        current_pose = self._get_current_pose()
        if current_pose is None:
            return None
        
        # Check if target pose is within workspace limits
        if not self._check_pose_within_workspace(target_pose):
            return None
                
        # Check reachability with inverse kinematics
        ik_solution = self._check_ik_reachability(target_pose)
        if ik_solution is None:
            return None
        
        # Validate IK solution against joint limits
        joint_positions = ik_solution.joint_state.position
        if not self._validate_joint_limits(joint_positions):
            self.logger.warn("IK solution violates joint limits")
            return None
            
        self.logger.info("IK solution found and within joint limits")
        
        # Create planning goal with configured constraints
        goal = self._create_move_group_goal(target_pose)
        # Configure for planning only
        self._set_goal_planning_only(goal)
        # Set start state
        goal.request.start_state.joint_state = self._current_joint_state
        goal.request.start_state.is_diff = False
        self.logger.info("Sending planning request to MoveIt...")
        result_future = self._send_goal_to_move_group(goal)
        if result_future is None:
            return None

        # Check and validate planning result
        result = result_future.result()
        error_code = result.result.error_code.val
        if error_code == 1:  # SUCCESS
            self.logger.info(f"Planning successful!")
            plan = result.result.planned_trajectory
            # Validate the generated plan
            if self._validate_plan(plan):
                self.logger.info(f"Plan contains {len(plan.joint_trajectory.points)} waypoints")
                return plan
            else:
                self.logger.error("Generated plan failed validation")
                return None
        else:
            self._log_planning_error(error_code, "Cartesian")
            return None
        return None

    def _create_joint_goal(self, joint_values):
        """Create a MoveGroup goal for joint space planning"""
        goal = MoveGroup.Goal()
        goal.request.group_name = self.robot_config.planning_group
        goal.request.num_planning_attempts = 10
        goal.request.allowed_planning_time = 10.0
        goal.request.max_velocity_scaling_factor = 0.1
        goal.request.max_acceleration_scaling_factor = 0.1
        goal.request.planner_id = self.default_planner
        
        # Create joint constraints
        joint_constraints = Constraints()
        for joint_name, joint_value in zip(self.robot_config.joint_names, joint_values):
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = joint_name
            joint_constraint.position = float(joint_value)
            joint_constraint.tolerance_above = 0.01
            joint_constraint.tolerance_below = 0.01
            joint_constraint.weight = 1.0
            joint_constraints.joint_constraints.append(joint_constraint)
            
        goal.request.goal_constraints.append(joint_constraints)
        return goal

    def plan_to_joint_state(self, joint_values):
        """
        Plan motion to target joint values.
        
        Args:
            joint_values (list): Target joint positions
            
        Returns:
            Plan object if successful, None if planning fails
        """
        if len(joint_values) != len(self.robot_config.joint_names):
            self.logger.error(f"Joint values length {len(joint_values)} doesn't match expected {len(self.robot_config.joint_names)}")
            return None
            
        if not self._validate_joint_limits(joint_values):
            self.logger.error("Target joint values violate joint limits")
            return None
            
        # Create MoveGroup goal with planning-only configuration
        goal = self._create_joint_goal(joint_values)
        self.logger.info(f"Planning to joint values: {joint_values}")
        # Configure for planning only
        self._set_goal_planning_only(goal)
        # Set start state
        goal.request.start_state.joint_state = self._current_joint_state
        goal.request.start_state.is_diff = False
        
        # Send planning goal to MoveIt
        result_future = self._send_goal_to_move_group(goal)
        if result_future is None:
            self.logger.error("Joint space planning failed")
            return None
            
        # Check and validate planning result
        result = result_future.result()
        error_code = result.result.error_code.val
        if error_code == 1:  # SUCCESS
            self.logger.info("Joint space planning successful!")
            plan = result.result.planned_trajectory
            # Validate the generated plan
            if self._validate_plan(plan):
                self.logger.info(f"Plan contains {len(plan.joint_trajectory.points)} waypoints")
                return plan
            else:
                self.logger.error("Generated plan failed validation")
                return None
        else:
            self._log_planning_error(error_code, "Joint space")
            return None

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

        # Get current Cartesian pose of end effector
        current_pose = self._get_current_pose()
        if current_pose:
            self.logger.info(f"Current Cartesian pose of end effector: {current_pose}")
            
            # Plan to a target pose slightly offset from current
            home_joint_positions = self.robot_config.get_home_joint_positions()
            home_joint_states = JointState()
            home_joint_states.name = self.robot_config.joint_names
            home_joint_states.position = home_joint_positions
            target_pose = self._get_pose_from_joint_states(home_joint_states)

            self.logger.info(f"Target pose: {target_pose}")
            
            # # Try Cartesian planning first
            # self.logger.info("Attempting Cartesian space planning...")
            # plan = self.plan_to_pose(target_pose)
            
            # if plan:
            #     self.logger.info("Cartesian planning successful!")
            # else:
            #     self.logger.warn("Cartesian planning failed - trying joint space planning as fallback...")
                
            # Try joint space planning as fallback
            joint_plan = self.plan_to_joint_state(home_joint_positions)
            
            if joint_plan:
                self.logger.info("Joint space planning successful! Plan can be executed with execute_plan()")
            else:
                self.logger.error("Both Cartesian and joint space planning failed")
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
