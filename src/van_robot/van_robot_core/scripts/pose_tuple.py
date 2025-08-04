#!/usr/bin/env python3

import math
import numpy as np
from dataclasses import dataclass
from typing import Tuple
import geometry_msgs.msg
from geometry_msgs.msg import Pose
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import Transform
from scipy.spatial.transform import Rotation

@dataclass
class PoseTuple:
    """Data class for robot pose with position and orientation as numpy arrays"""

    # Position as numpy array [x, y, z]
    position: np.ndarray = None

    # Orientation as quaternion numpy array [x, y, z, w]
    orientation: np.ndarray = None

    def __post_init__(self):
        """Initialize default values after dataclass creation"""
        if self.position is None:
            self.position = np.array([0.0, 0.0, 0.0])
        if self.orientation is None:
            self.orientation = np.array([0.0, 0.0, 0.0, 1.0])  # Identity quaternion

    @property
    def x(self) -> float:
        """Get x position"""
        return float(self.position[0])

    @x.setter
    def x(self, value: float):
        """Set x position"""
        self.position[0] = value

    @property
    def y(self) -> float:
        """Get y position"""
        return float(self.position[1])

    @y.setter
    def y(self, value: float):
        """Set y position"""
        self.position[1] = value

    @property
    def z(self) -> float:
        """Get z position"""
        return float(self.position[2])

    @z.setter
    def z(self, value: float):
        """Set z position"""
        self.position[2] = value

    @property
    def qx(self) -> float:
        """Get quaternion x component"""
        return float(self.orientation[0])

    @qx.setter
    def qx(self, value: float):
        """Set quaternion x component"""
        self.orientation[0] = value

    @property
    def qy(self) -> float:
        """Get quaternion y component"""
        return float(self.orientation[1])

    @qy.setter
    def qy(self, value: float):
        """Set quaternion y component"""
        self.orientation[1] = value

    @property
    def qz(self) -> float:
        """Get quaternion z component"""
        return float(self.orientation[2])

    @qz.setter
    def qz(self, value: float):
        """Set quaternion z component"""
        self.orientation[2] = value

    @property
    def qw(self) -> float:
        """Get quaternion w component"""
        return float(self.orientation[3])

    @qw.setter
    def qw(self, value: float):
        """Set quaternion w component"""
        self.orientation[3] = value

    @property
    def quaternion(self) -> np.ndarray:
        """Get quaternion as numpy array [x, y, z, w]"""
        return self.orientation.copy()

    @quaternion.setter
    def quaternion(self, quat: np.ndarray):
        """Set quaternion from numpy array [x, y, z, w]"""
        self.orientation = np.array(quat)

    @property
    def euler(self) -> np.ndarray:
        """Get orientation as Euler angles [roll, pitch, yaw] in radians"""
        rotation = Rotation.from_quat(self.orientation)
        euler_angles = rotation.as_rotvec()
        return euler_angles

    @euler.setter
    def euler(self, angles: np.ndarray):
        """Set orientation from Euler angles [roll, pitch, yaw] in radians"""
        rotation = Rotation.from_rotvec(angles)
        self.orientation = rotation.as_quat()

    @property
    def euler_degrees(self) -> np.ndarray:
        """Get orientation as Euler angles [roll, pitch, yaw] in degrees"""
        return np.degrees(self.euler)

    @euler_degrees.setter
    def euler_degrees(self, angles: np.ndarray):
        """Set orientation from Euler angles [roll, pitch, yaw] in degrees"""
        self.euler = np.radians(angles)

    @classmethod
    def from_transform(cls, transform: geometry_msgs.msg.Transform):
        """Create PoseTuple from geometry_msgs/Transform message"""
        position = np.array([
            transform.translation.x,
            transform.translation.y,
            transform.translation.z
        ])
        orientation = np.array([
            transform.rotation.x,
            transform.rotation.y,
            transform.rotation.z,
            transform.rotation.w
        ])
        return cls(position=position, orientation=orientation)

    def to_geometry_msg(self) -> geometry_msgs.msg.Pose:
        """Convert to geometry_msgs/Pose message"""
        pose = geometry_msgs.msg.Pose()
        pose.position.x = float(self.position[0])
        pose.position.y = float(self.position[1])
        pose.position.z = float(self.position[2])
        pose.orientation.x = float(self.orientation[0])
        pose.orientation.y = float(self.orientation[1])
        pose.orientation.z = float(self.orientation[2])
        pose.orientation.w = float(self.orientation[3])
        return pose

    @classmethod
    def from_geometry_msg(cls, pose: geometry_msgs.msg.Pose) -> "PoseTuple":
        """Create PoseTuple from geometry_msgs/Pose message"""
        position = np.array([pose.position.x, pose.position.y, pose.position.z])
        orientation = np.array(
            [
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            ]
        )
        return cls(position=position, orientation=orientation)

    @classmethod
    def from_position_euler_rad(
        cls, position: np.ndarray, euler: np.ndarray
    ) -> "PoseTuple":
        """Create PoseTuple from position and Euler angles (radians)"""
        pose = cls(position=np.array(position))
        pose.euler = np.array(euler)
        return pose

    @classmethod
    def from_position_euler_degrees(
        cls, position: np.ndarray, euler_deg: np.ndarray
    ) -> "PoseTuple":
        """Create PoseTuple from position and Euler angles (degrees)"""
        pose = cls(position=np.array(position))
        pose.euler_degrees = np.array(euler_deg)
        return pose

    @classmethod
    def from_xyz_rpy_rad(
        cls, x: float, y: float, z: float, roll: float, pitch: float, yaw: float
    ) -> "PoseTuple":
        """Create PoseTuple from individual position and Euler angles (radians)"""
        position = np.array([x, y, z])
        euler = np.array([roll, pitch, yaw])
        return cls.from_position_euler_rad(position, euler)

    @classmethod
    def from_xyz_rpy_degrees(
        cls,
        x: float,
        y: float,
        z: float,
        roll_deg: float,
        pitch_deg: float,
        yaw_deg: float,
    ) -> "PoseTuple":
        """Create PoseTuple from individual position and Euler angles (degrees)"""
        position = np.array([x, y, z])
        euler_deg = np.array([roll_deg, pitch_deg, yaw_deg])
        return cls.from_position_euler_degrees(position, euler_deg)

    def copy(self) -> "PoseTuple":
        """Create a copy of this pose"""
        return PoseTuple(
            position=self.position.copy(), orientation=self.orientation.copy()
        )

    def __str__(self) -> str:
        """String representation"""
        euler_deg = self.euler_degrees
        return (
            f"PoseTuple(pos=[{self.x:.3f}, {self.y:.3f}, {self.z:.3f}], "
            f"ori=[{euler_deg[0]:.2f}°, {euler_deg[1]:.2f}°, {euler_deg[2]:.2f}°])"
        )