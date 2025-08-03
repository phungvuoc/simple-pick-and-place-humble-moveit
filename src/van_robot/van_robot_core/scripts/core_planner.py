#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.logging import get_logger
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    PlanningOptions,
    Constraints,
    WorkspaceParameters,
    RobotState,
)
from moveit_msgs.srv import GetPlanningScene
import geometry_msgs.msg
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState
import tf2_ros
import tf2_geometry_msgs
import numpy as np


class CorePlanner(Node):
    def __init__(self):
        super().__init__("core_planner")
        self.logger = self.get_logger()

        # Action client for move group
        self._move_group_client = ActionClient(self, MoveGroup, "/move_action")

        # Service client for planning scene
        self._planning_scene_client = self.create_client(GetPlanningScene, "/get_planning_scene")

        self.logger.info("Core planner initialized")

    def wait_for_services(self):
        """Wait for MoveIt services to be available"""
        self.logger.info("Waiting for MoveIt services...")

        if not self._move_group_client.wait_for_server(timeout_sec=10.0):
            self.logger.error("Move group action server not available")
            return False

        if not self._planning_scene_client.wait_for_service(timeout_sec=10.0):
            self.logger.error("Planning scene service not available")
            return False

        self.logger.info("MoveIt services are ready")
        return True


if __name__ == '__main__':
    rclpy.init()
    planner = CorePlanner()
    
    if not planner.wait_for_services():
        planner.logger.error('Required services not available')
        exit(1)
    
    try:
        # Wait a bit for joint states to arrive
        time.sleep(2.0)
        # planner.run_cartesian_planner()
    except KeyboardInterrupt:
        planner.logger.info('Shutting down core planner')
    finally:
        planner.destroy_node()
        rclpy.shutdown()
