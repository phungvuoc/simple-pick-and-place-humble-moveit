#!/usr/bin/env python3

import unittest
import numpy as np
import math
from geometry_msgs.msg import Pose
import sys
import os

# Add the scripts directory to the path to import pose_tuple
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))

from pose_tuple import PoseTuple


class TestPoseTuple(unittest.TestCase):
    """Simple unit tests for the PoseTuple class"""

    def test_position_basic(self):
        """Test basic position functionality"""
        # Test default initialization
        pose = PoseTuple()
        self.assertEqual(pose.x, 0.0)
        self.assertEqual(pose.y, 0.0)
        self.assertEqual(pose.z, 0.0)
        
        # Test setting position
        pose.x = 1.5
        pose.y = 2.5
        pose.z = 3.5
        
        self.assertEqual(pose.x, 1.5)
        self.assertEqual(pose.y, 2.5)
        self.assertEqual(pose.z, 3.5)
        
        # Test position array
        np.testing.assert_array_equal(pose.position, np.array([1.5, 2.5, 3.5]))

    def test_orientation_from_euler_degrees(self):
        """Test orientation using Euler angles in degrees - specific case [0°, 90°, 0°]"""
        pose = PoseTuple()
        
        # Set position
        pose.x = 1.0
        pose.y = 2.0
        pose.z = 3.0
        
        # Set orientation to [0°, 90°, 0°] (rotation around Y-axis)
        target_euler_deg = np.array([0.0, 90.0, 0.0])
        pose.euler_degrees = target_euler_deg
        
        # Test that the Euler angles are preserved
        retrieved_euler_deg = pose.euler_degrees
        np.testing.assert_array_almost_equal(retrieved_euler_deg, target_euler_deg, decimal=2)
        
        # Test position is preserved
        self.assertEqual(pose.x, 1.0)
        self.assertEqual(pose.y, 2.0)
        self.assertEqual(pose.z, 3.0)
        
        print(f"Position: [{pose.x:.3f}, {pose.y:.3f}, {pose.z:.3f}]")
        print(f"Orientation: [{retrieved_euler_deg[0]:.2f}°, {retrieved_euler_deg[1]:.2f}°, {retrieved_euler_deg[2]:.2f}°]")

    def test_orientation_from_quaternion(self):
        """Test orientation using quaternion input"""
        pose = PoseTuple()
        
        # Set position
        pose.x = 1.0
        pose.y = 2.0  
        pose.z = 3.0
        
        # Set orientation using quaternion for 90° rotation around Y-axis
        # For 90° rotation around Y: [0, sin(45°), 0, cos(45°)] = [0, 0.707, 0, 0.707]
        target_quat = np.array([0.0, 0.7071068, 0.0, 0.7071068])
        pose.quaternion = target_quat
        
        # Test quaternion is preserved
        retrieved_quat = pose.quaternion
        np.testing.assert_array_almost_equal(retrieved_quat, target_quat, decimal=6)
        
        # Test Euler angles (should be approximately [0°, 90°, 0°])
        euler_deg = pose.euler_degrees
        print(f"Quaternion input: {target_quat}")
        print(f"Resulting Euler angles: [{euler_deg[0]:.2f}°, {euler_deg[1]:.2f}°, {euler_deg[2]:.2f}°]")
        
        # The Y rotation should be around 90 degrees
        self.assertAlmostEqual(abs(euler_deg[1]), 90.0, delta=5.0)

    def test_create_from_xyz_rpy_degrees(self):
        """Test creating pose from individual position and rotation values"""
        x, y, z = 1.0, 2.0, 3.0
        roll, pitch, yaw = 0.0, 90.0, 0.0
        
        pose = PoseTuple.from_xyz_rpy_degrees(x, y, z, roll, pitch, yaw)
        
        # Test position
        self.assertEqual(pose.x, x)
        self.assertEqual(pose.y, y)
        self.assertEqual(pose.z, z)
        
        # Test orientation
        euler_deg = pose.euler_degrees
        print(f"Created pose from XYZ+RPY:")
        print(f"Position: [{pose.x:.3f}, {pose.y:.3f}, {pose.z:.3f}]")
        print(f"Orientation: [{euler_deg[0]:.2f}°, {euler_deg[1]:.2f}°, {euler_deg[2]:.2f}°]")

    def test_geometry_msg_conversion(self):
        """Test conversion to/from geometry_msgs/Pose"""
        # Create pose with specific values
        original_pose = PoseTuple.from_xyz_rpy_degrees(1.0, 2.0, 3.0, 0.0, 90.0, 0.0)
        
        # Convert to geometry_msgs
        geometry_pose = original_pose.to_geometry_msg()
        
        # Check that it's the correct type
        self.assertIsInstance(geometry_pose, Pose)
        
        # Convert back to PoseTuple
        converted_pose = PoseTuple.from_geometry_msg(geometry_pose)
        
        # Test position is preserved
        self.assertAlmostEqual(converted_pose.x, 1.0, places=6)
        self.assertAlmostEqual(converted_pose.y, 2.0, places=6)
        self.assertAlmostEqual(converted_pose.z, 3.0, places=6)
        
        print(f"Original: {original_pose}")
        print(f"Converted: {converted_pose}")

    def test_copy_functionality(self):
        """Test copying poses"""
        original = PoseTuple.from_xyz_rpy_degrees(1.0, 2.0, 3.0, 0.0, 90.0, 0.0)
        copied = original.copy()
        
        # Test that values are equal
        self.assertEqual(copied.x, original.x)
        self.assertEqual(copied.y, original.y)
        self.assertEqual(copied.z, original.z)
        np.testing.assert_array_equal(copied.orientation, original.orientation)
        
        # Test that they are independent
        copied.x = 999.0
        self.assertNotEqual(original.x, 999.0)

    def test_string_representation(self):
        """Test string representation"""
        pose = PoseTuple.from_xyz_rpy_degrees(1.234, 2.345, 3.456, 0.0, 90.0, 0.0)
        str_repr = str(pose)
        
        print(f"String representation: {str_repr}")
        
        # Check that it contains expected elements
        self.assertIn("PoseTuple", str_repr)
        self.assertIn("pos=", str_repr)
        self.assertIn("ori=", str_repr)


if __name__ == '__main__':
    # Run the tests with verbose output
    unittest.main(verbosity=2)
