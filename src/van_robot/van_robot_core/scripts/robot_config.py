#!/usr/bin/env python3

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from rclpy.logging import get_logger
from sensor_msgs.msg import JointState


class RobotConfig:
    """Robot configuration loader and manager"""
    
    def __init__(self, robot_name="van_robot", moveit_config_package="van_robot_moveit_config"):
        self.robot_name = robot_name
        self.moveit_config_package = moveit_config_package
        self.logger = get_logger('robot_config')
        
        # Configuration data
        self.planning_group = None
        self.end_effector_link = None
        self.joint_names = []
        self.moveit_config = None
        self.controllers_config = None
        self.workspace_limits = None
        self.joint_limits_config = None
        self.home_joint_positions = None
        
        # Load configuration
        self._load_configuration()
    
    def _load_configuration(self):
        """Load all robot configuration from MoveIt config files"""
        try:
            # Get MoveIt configuration
            self.moveit_config = MoveItConfigsBuilder(
                self.robot_name, 
                package_name=self.moveit_config_package
            ).to_moveit_configs()
            
            # Get package directory
            package_share_dir = get_package_share_directory(self.moveit_config_package)
            
            # Load controllers configuration
            controllers_file = os.path.join(package_share_dir, 'config', 'moveit_controllers.yaml')
            self.controllers_config = self._load_yaml_file(controllers_file)
            
            # Load workspace limits (simplified example, can be calculated from documentation)
            self.workspace_limits = {
                'x_min': -1.5,
                'x_max': 1.5,
                'y_min': -1.5,
                'y_max': 1.5,
                'z_min': -0.5,
                'z_max': 2.0
            }
            
            # Load joint limits configuration
            joint_limits_file = os.path.join(package_share_dir, 'config', 'joint_limits.yaml')
            self.joint_limits_config = self._load_yaml_file(joint_limits_file)
            
            # Load home joint positions (simplified example)
            self.home_joint_positions = [
                0.0,      # joint_1
                -1.5707,  # joint_2
                1.5707,   # joint_3
                0.0,      # joint_4
                0.0,      # joint_5
                0.0       # joint_6
            ]
            
            # Extract specific configuration values
            self._extract_robot_parameters()
            
            self.logger.info(f"Successfully loaded robot configuration for {self.robot_name}")
            
        except Exception as e:
            self.logger.error(f"Failed to load robot configuration: {e}")
            self._set_fallback_configuration()
    
    def _load_yaml_file(self, file_path):
        """Load a YAML file safely"""
        try:
            with open(file_path, 'r') as file:
                return yaml.safe_load(file)
        except Exception as e:
            self.logger.warn(f"Failed to load {file_path}: {e}")
            return {}
    
    def _extract_robot_parameters(self):
        """Extract specific robot parameters from configuration"""
        # Default planning group
        self.planning_group = "arm"
        
        # Default end effector
        self.end_effector_link = "tool0"
        
        # Extract joint names from controllers config
        if self.controllers_config:
            try:
                controller_manager = self.controllers_config.get('moveit_simple_controller_manager', {})
                arm_controller = controller_manager.get('arm_controller', {})
                self.joint_names = arm_controller.get('joints', [])
            except Exception as e:
                self.logger.warn(f"Failed to extract joint names: {e}")
                self.joint_names = []
    
    def _set_fallback_configuration(self):
        """Set fallback configuration if loading fails"""
        self.logger.warn("Using fallback robot configuration")
        self.planning_group = "arm"
        self.end_effector_link = "tool0"
        self.joint_names = [
            "joint_1", "joint_2", "joint_3",
            "joint_4", "joint_5", "joint_6"
        ]
    
    def get_planning_group(self):
        """Get the default planning group name"""
        return self.planning_group
    
    def get_end_effector_link(self):
        """Get the end effector link name"""
        return self.end_effector_link
    
    def get_joint_names(self):
        """Get the list of joint names for the planning group"""
        return self.joint_names.copy()
    
    def get_moveit_config(self):
        """Get the complete MoveIt configuration"""
        return self.moveit_config
    
    def get_controllers_config(self):
        """Get the controllers configuration"""
        return self.controllers_config
    
    def get_workspace_limits(self):
        """Get workspace limits"""
        return self.workspace_limits
    
    def get_joint_limits_config(self):
        """Get the joint limits configuration"""
        return self.joint_limits_config
    
    def get_home_joint_positions(self):
        """Get home joint positions"""
        return self.home_joint_positions
    
    def validate_configuration(self):
        """Validate that the configuration is complete and valid"""
        issues = []
        
        if not self.planning_group:
            issues.append("Missing planning group")
        
        if not self.end_effector_link:
            issues.append("Missing end effector link")
        
        if not self.joint_names:
            issues.append("Missing joint names")
        
        if not self.moveit_config:
            issues.append("Missing MoveIt configuration")
        
        return len(issues) == 0, issues
    
    def print_configuration(self):
        """Print the current configuration for debugging"""
        self.logger.info("=== Robot Configuration ===")
        self.logger.info(f"Robot name: {self.robot_name}")
        self.logger.info(f"Planning group: {self.planning_group}")
        self.logger.info(f"End effector: {self.end_effector_link}")
        self.logger.info(f"Joint names: {self.joint_names}")
        self.logger.info(f"Number of joints: {len(self.joint_names)}")
        
        valid, issues = self.validate_configuration()
        if valid:
            self.logger.info("Configuration is valid ✓")
        else:
            self.logger.warn(f"Configuration issues: {issues}")
            