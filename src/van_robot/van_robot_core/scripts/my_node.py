#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from van_robot_core.srv import PlanToPose, PlanAndExecuteToPose, AddBoxObstacle
from core_planner import CorePlanner
from pose_tuple import PoseTuple

class MyNode(Node):
    def __init__(self):
        super().__init__("my_node")
        self.planner = CorePlanner()  # Not a ROS node, just a helper class
        self._plan_to_pose_service = self.create_service(
            PlanToPose,
            'plan_to_pose',
            self.plan_to_pose_service_callback
        )
        self._plan_and_execute_to_pose_service = self.create_service(
            PlanAndExecuteToPose,
            'plan_and_execute_to_pose',
            self.plan_and_execute_to_pose_service_callback
        )
        self.obstacle_srv = self.create_service(
            AddBoxObstacle, 'add_box_obstacle', self.add_box_obstacle_callback
        )

    def plan_to_pose_service_callback(self, request, response):
        self.get_logger().info(
            f"Received planning request: x={request.x:.3f}, y={request.y:.3f}, z={request.z:.3f}, "
            f"roll={request.roll:.3f}, pitch={request.pitch:.3f}, yaw={request.yaw:.3f}"
        )
        target_pose = PoseTuple.from_xyz_rpy_degrees(
            x=request.x, y=request.y, z=request.z,
            roll_deg=request.roll, pitch_deg=request.pitch, yaw_deg=request.yaw
        )
        plan = self.planner.plan_to_pose_with_smoothing_in_joint_space(target_pose)
        if plan is not None:
            response.success = True
            response.waypoints = len(plan.joint_trajectory.points)
            response.message = f"Planning successful! Generated {response.waypoints} waypoints."
        else:
            response.success = False
            response.waypoints = 0
            response.message = "Planning failed. Check logs for detailed error information."
        return response
    
    def plan_and_execute_to_pose_service_callback(self, request, response):
        self.get_logger().info(
            f"Received planning and execution request: x={request.x:.3f}, y={request.y:.3f}, z={request.z:.3f}, "
            f"roll={request.roll:.3f}, pitch={request.pitch:.3f}, yaw={request.yaw:.3f}"
        )
        target_pose = PoseTuple.from_xyz_rpy_degrees(
            x=request.x, y=request.y, z=request.z,
            roll_deg=request.roll, pitch_deg=request.pitch, yaw_deg=request.yaw
        )
        success = self.planner.plan_and_execute_to_pose(target_pose)
        response.success = success
        response.message = "Execution completed successfully." if success else "Execution failed."
        return response

    def add_box_obstacle_callback(self, request, response):
        self.get_logger().info(
            f"Adding box obstacle at x={request.x}, y={request.y}, z={request.z}, "
            f"size_x={request.size_x}, size_y={request.size_y}, size_z={request.size_z}"
        )
        # Create pose and size tuples
        box_pose = PoseTuple(
            (request.x, request.y, request.z),
            (0.0, 0.0, 0.0, 1.0)  # Default orientation (no rotation)
        )
        size = (request.size_x, request.size_y, request.size_z)
        success = self.planner.add_box_obstacle(box_pose, size)
        response.success = success
        response.message = "Box obstacle added successfully." if success else "Failed to add box obstacle."
        return response

def main(args=None):
    rclpy.init(args=args)
    node = MyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()