#!/usr/bin/env python3

import time
import threading
import rclpy
import geometry_msgs.msg
import numpy as np
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetPositionIK
from moveit_msgs.msg import (
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    JointConstraint,
    WorkspaceParameters,
)
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from shape_msgs.msg import SolidPrimitive
from robot_config import RobotConfig
from pose_tuple import PoseTuple
from tf2_ros import Buffer
from tf2_ros import TransformListener
from scipy import interpolate
from moveit_msgs.msg import PlanningScene, CollisionObject
from shape_msgs.msg import SolidPrimitive


class CorePlanner(Node):
    def __init__(self):
        super().__init__("core_planner")
        self.logger = self.get_logger()
        self._init_parameters()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Load robot configuration
        self.robot_config = RobotConfig()
        valid, issues = self.robot_config.validate_configuration()
        if not valid:
            self.logger.error(f"Invalid robot configuration: {issues}")
            raise RuntimeError("Invalid robot configuration")

        # Action client for move group
        self._move_group_client = ActionClient(self, MoveGroup, "/move_action")
        self._execute_client = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory"
        )

        # Service clients
        self._planning_scene_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )
        self._fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik")

        # Current state subscriber and tracking
        self._joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10
        )
        self._current_joint_state = None

        # Wait for services to be available
        if not self._wait_for_services():
            raise RuntimeError("Required MoveIt services are not available")

        # Wait for joint states
        if not self._wait_for_joint_states():
            raise RuntimeError("Joint states are not available")

        # Publisher for planning scene updates
        self._planning_scene_pub = self.create_publisher(
            PlanningScene, "/planning_scene", 10
        )

        self.logger.info("Core planner initialized with plan_to_pose service")

    def _init_parameters(self):
        """Initialize parameters for the planner"""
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

    def _wait_for_services(self):
        """Wait for MoveIt services to be available"""
        self.logger.info("Waiting for MoveIt services...")

        services = [
            (self._move_group_client, "Move group action server"),
            (self._execute_client, "Execute trajectory action server"),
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

            self.logger.info(f"{name} is ready")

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

    def _get_current_pose(self):
        """Get current end effector pose using transform"""
        # Check if transform is available before lookup
        try:
            if not self.tf_buffer.can_transform(
                self.base_frame,
                self.robot_config.end_effector_link,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            ):
                self.logger.error(
                    f"Transform from '{self.robot_config.end_effector_link}' to '{self.base_frame}' is not available in TF tree."
                )
                return None

            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.robot_config.end_effector_link,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
            pose = PoseTuple.from_transform(transform.transform)
            return pose
        except Exception as e:
            self.logger.error(f"TF lookup failed: {e}")
            return None

    def _get_pose_from_fk(self, joint_state: JointState):
        """Get end effector pose using forward kinematics"""
        if joint_state is None:
            self.logger.warn("Current joint state is not available")
            return None

        # Create FK request
        fk_request = GetPositionFK.Request()
        fk_request.fk_link_names = [self.robot_config.end_effector_link]
        fk_request.robot_state.joint_state = joint_state
        fk_request.header.frame_id = self.base_frame

        try:
            self.logger.debug("Calling FK service...")
            future = self._fk_client.call_async(fk_request)
            rclpy.spin_until_future_complete(self, future)

            response = future.result()
            if response and response.pose_stamped:
                pose_stamped = response.pose_stamped[0]
                return PoseTuple.from_geometry_msg(pose_stamped.pose)
            else:
                self.logger.warn("No FK solution found")
                return None

        except Exception as e:
            self.logger.error(f"FK service call failed: {e}")
            return None

    def _check_pose_within_workspace(self, pose: PoseTuple):
        """Check that the target pose is in workspace limits"""
        if pose is None:
            return False

        # Check position bounds (reasonable workspace)
        position = pose.position

        # Check with workspace limits from robot configuration
        workspace_limits = self.robot_config.get_workspace_limits()
        if not (
            workspace_limits["x_min"] <= position[0] <= workspace_limits["x_max"]
            and workspace_limits["y_min"] <= position[1] <= workspace_limits["y_max"]
            and workspace_limits["z_min"] <= position[2] <= workspace_limits["z_max"]
        ):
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
        ik_request.ik_request.timeout.sec = 5

        # Set target pose
        pose_stamped = geometry_msgs.msg.PoseStamped()
        pose_stamped.header.frame_id = self.base_frame
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.pose = target_pose.to_geometry_msg()

        ik_request.ik_request.pose_stamped = pose_stamped
        ik_request.ik_request.ik_link_name = self.robot_config.end_effector_link

        try:
            self.logger.debug("Calling IK service...")
            future = self._ik_client.call_async(ik_request)
            rclpy.spin_until_future_complete(self, future)

            response = future.result()
            if response and response.solution.joint_state.position:
                self.logger.debug("IK service call successful")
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
            -31: "NO_IK_SOLUTION - No inverse kinematics solution",
        }

        error_msg = error_messages.get(error_code, f"Unknown error code: {error_code}")
        self.logger.error(
            f"{planning_type} planning failed with error code {error_code}: {error_msg}"
        )

        # Additional debugging for specific errors
        if error_code == -4:  # CONTROL_FAILED
            self.logger.error(
                "CONTROL_FAILED suggests an issue with the planning request setup"
            )
            self.logger.error(
                "Check planning group name, end effector link, and goal constraints"
            )
        elif error_code == -15:  # INVALID_GROUP_NAME
            self.logger.error(
                f"Invalid planning group: '{self.robot_config.planning_group}'"
            )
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
        workspace_params.min_corner.x = workspace_limits["x_min"]
        workspace_params.min_corner.y = workspace_limits["y_min"]
        workspace_params.min_corner.z = workspace_limits["z_min"]
        workspace_params.max_corner.x = workspace_limits["x_max"]
        workspace_params.max_corner.y = workspace_limits["y_max"]
        workspace_params.max_corner.z = workspace_limits["z_max"]
        goal.request.workspace_parameters = workspace_params

        return goal

    def _validate_joint_limits(self, joint_positions):
        """Validate that joint positions are within limits"""
        if not self.robot_config.joint_limits_config:
            self.logger.warn("No joint limits configuration available")
            return True

        joint_limits = self.robot_config.joint_limits_config.get("joint_limits", {})
        joint_names = self.robot_config.joint_names

        for i, joint_name in enumerate(joint_names):
            if i >= len(joint_positions):
                break

            joint_config = joint_limits.get(joint_name, {})
            if not joint_config.get("has_position_limits", False):
                continue

            position = joint_positions[i]
            min_pos = joint_config.get("min_position", -np.inf)
            max_pos = joint_config.get("max_position", np.inf)

            if not (min_pos <= position <= max_pos):
                self.logger.warn(
                    f"Joint {joint_name} position {position} violates limits [{min_pos}, {max_pos}]"
                )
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
        joint_limits = self.robot_config.joint_limits_config.get("joint_limits", {})
        for i, point in enumerate(points):
            if not point.velocities:
                continue

            for j, velocity in enumerate(point.velocities):
                if j >= len(self.robot_config.joint_names):
                    break

                joint_name = self.robot_config.joint_names[j]
                joint_config = joint_limits.get(joint_name, {})

                if joint_config.get("has_velocity_limits", False):
                    max_vel = joint_config.get("max_velocity", np.inf)
                    if abs(velocity) > max_vel:
                        self.logger.warn(
                            f"Waypoint {i} joint {joint_name} velocity {velocity} exceeds limit {max_vel}"
                        )
                        return False

        self.logger.info("Plan validation successful")
        return True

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

    def _smooth_positions(self, positions):
        """
        Smooth a trajectory of 3D positions using linear interpolation
        """
        MIN_NUMBER_SMOOTHING = 5  # Min number of positions
        if len(positions) < MIN_NUMBER_SMOOTHING:
            self.logger.warn(
                f"Not enough positions for smoothing ({len(positions)} < {MIN_NUMBER_SMOOTHING}), returning original positions"
            )
            return positions

        # Check if positions is an array of 3D points
        positions = np.array(positions)
        if positions.ndim != 2 or positions.shape[1] != 3:
            self.logger.error(
                f"Expected array of 3D points, got shape {positions.shape}"
            )
            return positions

        # Apply smoothing using linear interpolation
        # Create parameter array for interpolation
        t = np.linspace(0, 1, len(positions))

        # Create interpolation functions for each axis
        interp_x = interpolate.interp1d(t, positions[:, 0], kind="linear")
        interp_y = interpolate.interp1d(t, positions[:, 1], kind="linear")
        interp_z = interpolate.interp1d(t, positions[:, 2], kind="linear")

        # Evaluate smoothed trajectory at same parameter values
        smoothed_x = interp_x(t)
        smoothed_y = interp_y(t)
        smoothed_z = interp_z(t)

        # Combine back to original format (Nx3)
        smoothed_positions = np.column_stack([smoothed_x, smoothed_y, smoothed_z])

        return smoothed_positions

    def _smooth_orientations(self, orientations):
        """
        Smooth a trajectory of orientations using linear interpolation
        """
        MIN_NUMBER_SMOOTHING = 5  # Min number of orientations
        if len(orientations) < MIN_NUMBER_SMOOTHING:
            self.logger.warn(
                f"Not enough orientations for smoothing ({len(orientations)} < {MIN_NUMBER_SMOOTHING}), returning original orientations"
            )
            return orientations

        # Check if orientations is an array of quaternions
        orientations = np.array(orientations)
        if orientations.ndim != 2 or orientations.shape[1] != 4:
            self.logger.error(
                f"Expected array of quaternions, got shape {orientations.shape}"
            )
            return orientations

        # Apply smoothing using linear interpolation
        # Create parameter array for interpolation
        t = np.linspace(0, 1, len(orientations))

        # Create interpolation functions for each quaternion component
        interp_qx = interpolate.interp1d(t, orientations[:, 0], kind="linear")
        interp_qy = interpolate.interp1d(t, orientations[:, 1], kind="linear")
        interp_qz = interpolate.interp1d(t, orientations[:, 2], kind="linear")
        interp_qw = interpolate.interp1d(t, orientations[:, 3], kind="linear")

        # Evaluate smoothed trajectory at same parameter values
        smoothed_qx = interp_qx(t)
        smoothed_qy = interp_qy(t)
        smoothed_qz = interp_qz(t)
        smoothed_qw = interp_qw(t)

        # Combine back to original format (Nx4)
        smoothed_orientations = np.column_stack(
            [smoothed_qx, smoothed_qy, smoothed_qz, smoothed_qw]
        )
        return smoothed_orientations

    def _smooth_joint_positions(self, joint_positions):
        """
        Smooth a trajectory of joint positions using B-spline interpolation.
        """
        MIN_NUMBER_SMOOTHING = 5  # Min number of waypoints
        if len(joint_positions) < MIN_NUMBER_SMOOTHING:
            self.logger.warn(
                f"Not enough waypoints for smoothing ({len(joint_positions)} < {MIN_NUMBER_SMOOTHING}), returning original positions"
            )
            return joint_positions

        # Convert to numpy array
        joint_positions = np.array(joint_positions)
        if joint_positions.ndim != 2 or joint_positions.shape[1] != 6:
            self.logger.error(
                f"Expected 2D array of joint positions, got shape {joint_positions.shape}"
            )
            return joint_positions

        num_waypoints, num_joints = joint_positions.shape
        self.logger.info(
            f"Smoothing trajectory with {num_waypoints} waypoints and {num_joints} joints using B-spline"
        )

        # Prepare data for splprep: shape (num_joints, num_waypoints)
        data = joint_positions.T

        try:
            # B-spline parameterization
            tck, _ = interpolate.splprep(data, s=0, k=min(3, num_waypoints - 1))
            t = np.linspace(0, 1, num_waypoints)
            smoothed = np.array(
                interpolate.splev(t, tck)
            ).T  # shape (num_waypoints, num_joints)
        except Exception as e:
            self.logger.error(f"B-spline interpolation failed: {e}")
            return joint_positions

        return smoothed

    def plan_to_joint_state(self, joint_values):
        """
        Plan motion to target joint values.

        Args:
            joint_values (list): Target joint positions

        Returns:
            Plan object if successful, None if planning fails
        """
        if len(joint_values) != len(self.robot_config.joint_names):
            self.logger.error(
                f"Joint values length {len(joint_values)} doesn't match expected {len(self.robot_config.joint_names)}"
            )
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
                self.logger.info(
                    f"Plan contains {len(plan.joint_trajectory.points)} waypoints"
                )
                return plan
            else:
                self.logger.error("Generated plan failed validation")
                return None
        else:
            self._log_planning_error(error_code, "Joint space")
            return None

    def plan_to_pose_in_joint_space(self, target_pose: PoseTuple):
        """
        Plan motion to a target pose using the default planner from MoveIt’s move_group.
        This method plans the motion in joint space, not in Cartesian space.

        This method:
        1. Validates the target position is within workspace limits
        2. Checks reachability using inverse kinematics
        3. Ensures the solution respects joint limits
        4. Creates appropriate constraints for MoveIt planning
        5. Uses the configured default planner for motion planning
        6. Validates the generated plan for safety
        Note:
            All obstacles added to the planning scene (e.g., via add_box_obstacle) are automatically considered by MoveIt during planning.
            You do not need to manually check for collisions in this method; MoveIt will avoid all obstacles present in the planning scene.

        Args:
            target_pose (PoseTuple): Target end-effector pose

        Returns:
            Plan object if successful, None if planning fails
        """
        current_pose = self._get_current_pose()
        if current_pose is None:
            return None
        self.logger.info(f"Current pose: {current_pose}")
        self.logger.info(f"Planning to target pose: {target_pose}")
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
                self.logger.info(
                    f"Plan contains {len(plan.joint_trajectory.points)} waypoints"
                )
                return plan
            else:
                self.logger.error("Generated plan failed validation")
                return None
        else:
            self._log_planning_error(error_code, "Cartesian")
            return None
        return None

    def path_planning_to_pose_with_smoothing_in_cartesian(self, target_pose: PoseTuple):
        """
        Plan motion to a target pose in Cartesian space with smoothing.
        This method plans the motion in Cartesian space, applies smoothing to the Cartesian positions and orientations,
        and returns a list of smoothed poses in Cartesian space.
        """

        plan = self.plan_to_pose_in_joint_space(target_pose)
        if plan is None:
            return None

        # Extract Cartesian poses from the joint trajectory using forward kinematics
        poses = []
        for point in plan.joint_trajectory.points:
            joint_state = JointState()
            joint_state.name = self.robot_config.joint_names
            joint_state.position = point.positions
            pose = self._get_pose_from_fk(joint_state)
            if pose is None:
                self.logger.warn("Failed to get pose from FK, skipping waypoint")
                continue
            poses.append(pose)

        self.logger.info(f"Original trajectory has {len(poses)} poses")

        if len(poses) < 2:
            self.logger.warn(
                "Not enough valid poses for smoothing, returning original plan"
            )
            return plan

        # Extract positions and orientations for smoothing
        positions = [pose.position for pose in poses]
        orientations = [pose.orientation for pose in poses]

        # Apply smoothing to Cartesian positions and orientations
        smoothed_positions = self._smooth_positions(positions)
        smoothed_orientations = self._smooth_orientations(orientations)

        # Create smoothed poses
        smoothed_poses = []
        for i in range(len(smoothed_positions)):
            smoothed_pose = PoseTuple(
                position=smoothed_positions[i], orientation=smoothed_orientations[i]
            )
            self.logger.info(f"Smoothed pose {i}: {smoothed_pose}")
            smoothed_poses.append(smoothed_pose)

        return smoothed_poses

    def plan_to_pose_with_smoothing_in_joint_space(self, target_pose: PoseTuple):
        """
        Plan motion to a target pose using joint space planning with smoothing.
        This method plans the motion in joint space, applies smoothing to the trajectory,
        and returns a validated plan.

        Args:
            target_pose (PoseTuple): Target end-effector pose

        Returns:
            Plan object if successful, None if planning fails
        """
        # Get current joint state
        if not self._wait_for_joint_states():
            return None

        # Plan to the target pose in joint space
        plan = self.plan_to_pose_in_joint_space(target_pose)
        if plan is None:
            return None

        # Smooth the joint positions in the trajectory
        smoothed_positions = self._smooth_joint_positions(
            [point.positions for point in plan.joint_trajectory.points]
        )

        # Update the plan with smoothed joint positions
        for i, point in enumerate(plan.joint_trajectory.points):
            if i < len(smoothed_positions):
                point.positions = [float(x) for x in smoothed_positions[i]]

        # Validate the smoothed plan
        if not self._validate_plan(plan):
            self.logger.error("Smoothed plan failed validation")
            return None

        self.logger.info(
            f"Smoothed plan contains {len(plan.joint_trajectory.points)} waypoints"
        )
        return plan

    def plan_and_execute_to_pose(self, target_pose: PoseTuple):
        """Plan and Execute motion to a target pose in joint space with smoothing."""
        plan = self.plan_to_pose_with_smoothing_in_joint_space(target_pose)
        if plan is None:
            self.logger.error("Planning failed, cannot execute")
            return False

        # Send the trajectory to the execute client
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = plan  # Use the full RobotTrajectory

        try:
            future = self._execute_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.logger.error("Execution goal was rejected")
                return False

            self.logger.info("Execution goal accepted, waiting for result...")

            # Wait for execution result
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)
            result = result_future.result()

            if result and result.result.error_code.val == 1:  # SUCCESS
                self.logger.info("Execution successful")
                return True
            else:
                error_code = result.result.error_code.val if result else "No result"
                self.logger.error(f"Execution failed with error code: {error_code}")
                return False
        except Exception as e:
            self.logger.error(f"Execution failed with exception: {e}")
            return False

    def add_box_obstacle(self, box_pose: PoseTuple, size: tuple, id: str = None):
        """
        Add a box obstacle to the planning scene.
        Args:
            box_pose (PoseTuple): Pose of the box in the planning scene
            size (tuple): Size of the box (length, width, height)
        """
        if not self._planning_scene_client:
            self.logger.error("Planning scene client is not initialized")
            return False

        # Create a CollisionObject message for the box
        collision_object = CollisionObject()
        collision_object.header.frame_id = self.base_frame
        collision_object.id = (
            id if id is not None else f"user_box_{int(time.time()*1000)}"
        )

        # Define the box primitive
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [float(size[0]), float(size[1]), float(size[2])]
        collision_object.primitives.append(box)

        # Set the pose of the box
        pose_msg = geometry_msgs.msg.Pose()
        pose_msg.position.x = float(box_pose.position[0])
        pose_msg.position.y = float(box_pose.position[1])
        pose_msg.position.z = float(box_pose.position[2])
        pose_msg.orientation.x = float(box_pose.orientation[0])
        pose_msg.orientation.y = float(box_pose.orientation[1])
        pose_msg.orientation.z = float(box_pose.orientation[2])
        pose_msg.orientation.w = float(box_pose.orientation[3])
        collision_object.primitive_poses.append(pose_msg)

        collision_object.operation = CollisionObject.ADD

        # Create and publish the PlanningScene diff
        planning_scene = PlanningScene()
        planning_scene.is_diff = True
        planning_scene.world.collision_objects.append(collision_object)

        # Publish the planning scene update
        self._planning_scene_pub.publish(planning_scene)
        self.logger.info(
            f"Added box obstacle at {box_pose.position} with size {size} (id={collision_object.id})"
        )

        return True

    def add_multiple_box_obstacles(self, obstacles):
        """
        Add multiple box obstacles to the planning scene in a single PlanningScene diff.
        Args:
            obstacles (list): List of (PoseTuple, size, id) tuples
        """
        planning_scene = PlanningScene()
        planning_scene.is_diff = True

        for pose_tuple, size, id in obstacles:
            collision_object = CollisionObject()
            collision_object.header.frame_id = self.base_frame
            collision_object.id = (
                id if id is not None else f"user_box_{int(time.time()*1000)}"
            )

            box = SolidPrimitive()
            box.type = SolidPrimitive.BOX
            box.dimensions = [float(size[0]), float(size[1]), float(size[2])]
            collision_object.primitives.append(box)

            pose_msg = geometry_msgs.msg.Pose()
            pose_msg.position.x = float(pose_tuple.position[0])
            pose_msg.position.y = float(pose_tuple.position[1])
            pose_msg.position.z = float(pose_tuple.position[2])
            pose_msg.orientation.x = float(pose_tuple.orientation[0])
            pose_msg.orientation.y = float(pose_tuple.orientation[1])
            pose_msg.orientation.z = float(pose_tuple.orientation[2])
            pose_msg.orientation.w = float(pose_tuple.orientation[3])
            collision_object.primitive_poses.append(pose_msg)

            collision_object.operation = CollisionObject.ADD
            planning_scene.world.collision_objects.append(collision_object)

        self._planning_scene_pub.publish(planning_scene)
        self.logger.info(f"Added {len(obstacles)} box obstacles to the planning scene.")


def define_obstacles():
    # Prepare all obstacles
    obstacles = []
    # Add workspace boundary obstacles to the planning scene
    default_obstacle_orientation = (0.0, 0.0, 0.0, 1.0)

    # Wall on the left side
    obstacle_wall_left_size = (1.58, 0.05, 1)
    obstacle_wall_left_pose = (0.29, -0.5, 0.5)
    obstacles.append(
        (
            PoseTuple(
                position=obstacle_wall_left_pose,
                orientation=default_obstacle_orientation,
            ),
            obstacle_wall_left_size,
            "wall_left",
        )
    )

    # Wall behind
    obstacle_wall_behind_size = (0.05, 1, 1)
    obstacle_wall_behind_pose = (-0.5, 0.0, 0.5)
    obstacles.append(
        (
            PoseTuple(
                position=obstacle_wall_behind_pose,
                orientation=default_obstacle_orientation,
            ),
            obstacle_wall_behind_size,
            "wall_behind",
        )
    )

    # Wall on the right side
    obstacle_wall_right_size = (1.58, 0.05, 1)
    obstacle_wall_right_pose = (0.29, 0.5, 0.5)
    obstacles.append(
        (
            PoseTuple(
                position=obstacle_wall_right_pose,
                orientation=default_obstacle_orientation,
            ),
            obstacle_wall_right_size,
            "wall_right",
        )
    )

    # Table
    obstacle_table_size = (0.08, 0.8, 0.085)
    obstacle_table_pose = (0.571602051, 0.0, 0.085 / 2)
    obstacles.append(
        (
            PoseTuple(
                position=obstacle_table_pose, orientation=default_obstacle_orientation
            ),
            obstacle_table_size,
            "table",
        )
    )

    # Add a box obstacle in the center
    obstacle_box_center_size = (0.2, 0.1, 0.5)
    obstacle_box_center_pose = (0.6, 0.1, 0.5)
    obstacles.append(
        (
            PoseTuple(
                position=obstacle_box_center_pose,
                orientation=default_obstacle_orientation,
            ),
            obstacle_box_center_size,
            "box_center",
        )
    )
    return obstacles


def simple_pick_and_place(planner: CorePlanner):
    obstacles = define_obstacles()
    home_pose = PoseTuple.from_xyz_rpy_degrees(
        x=0.625, y=0.0, z=0.890, roll_deg=0.0, pitch_deg=90.0, yaw_deg=0.0
    )
    pick_pose = PoseTuple.from_xyz_rpy_degrees(
        x=0.590, y=-0.150, z=0.100, roll_deg=0.0, pitch_deg=-180.0, yaw_deg=0.0
    )
    place_pose = PoseTuple.from_xyz_rpy_degrees(
        x=0.590, y=0.250, z=0.100, roll_deg=0.0, pitch_deg=-180.0, yaw_deg=0.0
    )

    # Add obstacles to the planning scene
    planner.add_multiple_box_obstacles(obstacles)
    time.sleep(3)

    # # Plan and execute to home pose
    # planner.logger.info("Planning and executing to home pose...")
    # success = planner.plan_and_execute_to_pose(home_pose)
    # if not success:
    #     planner.logger.error("Failed to move to home pose")
    #     return

    # planner.logger.info("Successfully moved to home pose")
    # time.sleep(3)

    # Plan and execute to pick pose
    planner.logger.info("Planning and executing to pick pose...")
    success = planner.plan_and_execute_to_pose(pick_pose)
    if not success:
        planner.logger.error("Failed to move to pick pose")
        return

    planner.logger.info("Successfully moved to pick pose")
    time.sleep(3)

    # Plan and execute to place pose
    planner.logger.info("Planning and executing to place pose...")
    success = planner.plan_and_execute_to_pose(place_pose)
    if not success:
        planner.logger.error("Failed to move to place pose")
        return

    planner.logger.info("Successfully moved to place pose")
    time.sleep(3)

    # # Return to home pose
    # planner.logger.info("Planning and executing back to home pose...")
    # success = planner.plan_and_execute_to_pose(home_pose)
    # if not success:
    #     planner.logger.error("Failed to return to home pose")
    #     return
    # planner.logger.info("Successfully returned to home pose")


if __name__ == "__main__":
    rclpy.init()
    # Create and run the CorePlanner node
    planner = CorePlanner()
    try:
        simple_pick_and_place(planner)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()
