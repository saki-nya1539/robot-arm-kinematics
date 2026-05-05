"""
3D Visualization for Robotic Arm
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.animation import FuncAnimation
from robot_arm import RoboticArm

class RobotVisualizer:
    """Visualize robot arm in 3D"""
    
    def __init__(self, robot: RoboticArm):
        self.robot = robot
        self.fig = None
        self.ax = None
    
    def plot_robot(self, joint_angles: np.ndarray, target_pose: np.ndarray = None):
        """
        Plot robot configuration
        
        Args:
            joint_angles: Current joint angles
            target_pose: Optional target pose to visualize
        """
        # Compute forward kinematics for all joints
        positions = [np.array([0, 0, 0])]  # Base position
        
        T = np.eye(4)
        for i, theta in enumerate(joint_angles):
            dh = self.robot.dh_params[i]
            dh.theta = theta
            T = T @ self.robot._dh_transform(dh)
            positions.append(T[:3, 3])
        
        positions = np.array(positions)
        
        # Create figure
        self.fig = plt.figure(figsize=(12, 10))
        self.ax = self.fig.add_subplot(111, projection='3d')
        
        # Plot robot links
        self.ax.plot(positions[:, 0], positions[:, 1], positions[:, 2], 
                    'b-o', linewidth=3, markersize=8, label='Robot Arm')
        
        # Plot end-effector
        ee_pos = positions[-1]
        self.ax.scatter(*ee_pos, color='red', s=100, marker='*', label='End-Effector')
        
        # Plot target if provided
        if target_pose is not None:
            target_pos = target_pose[:3, 3]
            self.ax.scatter(*target_pos, color='green', s=100, marker='s', label='Target')
        
        # Plot axes
        self.ax.set_xlabel('X (m)', fontsize=12)
        self.ax.set_ylabel('Y (m)', fontsize=12)
        self.ax.set_zlabel('Z (m)', fontsize=12)
        self.ax.set_title('6-Axis Robot Arm Kinematics', fontsize=14)
        self.ax.legend()
        
        # Set equal aspect ratio
        max_range = np.array([positions[:, 0].max()-positions[:, 0].min(),
                             positions[:, 1].max()-positions[:, 1].min(),
                             positions[:, 2].max()-positions[:, 2].min()]).max() / 2.0
        
        mid_x = (positions[:, 0].max()+positions[:, 0].min()) * 0.5
        mid_y = (positions[:, 1].max()+positions[:, 1].min()) * 0.5
        mid_z = (positions[:, 2].max()+positions[:, 2].min()) * 0.5
        
        self.ax.set_xlim(mid_x - max_range, mid_x + max_range)
        self.ax.set_ylim(mid_y - max_range, mid_y + max_range)
        self.ax.set_zlim(mid_z - max_range, mid_z + max_range)
        
        plt.tight_layout()
        return self.fig
    
    def plot_trajectory(self, joint_angles_list: np.ndarray):
        """
        Plot trajectory of end-effector
        
        Args:
            joint_angles_list: Nx6 array of joint angles
        """
        trajectories = []
        
        for joint_angles in joint_angles_list:
            T = self.robot.forward_kinematics(joint_angles)
            trajectories.append(T[:3, 3])
        
        trajectories = np.array(trajectories)
        
        self.fig = plt.figure(figsize=(12, 10))
        self.ax = self.fig.add_subplot(111, projection='3d')
        
        # Plot trajectory
        self.ax.plot(trajectories[:, 0], trajectories[:, 1], trajectories[:, 2], 
                    'r-', linewidth=2, label='End-Effector Trajectory')
        self.ax.scatter(trajectories[0, 0], trajectories[0, 1], trajectories[0, 2],
                       color='green', s=100, marker='o', label='Start')
        self.ax.scatter(trajectories[-1, 0], trajectories[-1, 1], trajectories[-1, 2],
                       color='red', s=100, marker='s', label='End')
        
        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.set_zlabel('Z (m)')
        self.ax.set_title('End-Effector Trajectory')
        self.ax.legend()
        
        plt.tight_layout()
        return self.fig