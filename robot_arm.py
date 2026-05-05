"""
Robot Arm Kinematics Library
6-axis robotic arm with forward and inverse kinematics
Author: [Your Name]
"""

import numpy as np
from typing import Tuple, List
from dataclasses import dataclass
from scipy.optimize import minimize

@dataclass
class DHParameter:
    """Denavit-Hartenberg Parameter"""
    a: float      # Link length
    d: float      # Link offset
    alpha: float  # Link twist
    theta: float  # Joint angle

class RoboticArm:
    """
    6-Axis Robotic Arm Kinematics
    Standard UR-type robot configuration
    """
    
    def __init__(self, dh_params: List[DHParameter]):
        """
        Initialize robot with DH parameters
        
        Args:
            dh_params: List of 6 DHParameter objects
        """
        if len(dh_params) != 6:
            raise ValueError("Require exactly 6 DH parameters for 6-axis robot")
        
        self.dh_params = dh_params
        self.joint_angles = np.zeros(6)
        
    def _dh_transform(self, dh: DHParameter) -> np.ndarray:
        """
        Compute 4x4 homogeneous transformation matrix from DH parameter
        
        Args:
            dh: DHParameter object
            
        Returns:
            4x4 transformation matrix
        """
        c_theta = np.cos(dh.theta)
        s_theta = np.sin(dh.theta)
        c_alpha = np.cos(dh.alpha)
        s_alpha = np.sin(dh.alpha)
        
        T = np.array([
            [c_theta, -s_theta * c_alpha, s_theta * s_alpha, dh.a * c_theta],
            [s_theta, c_theta * c_alpha, -c_theta * s_alpha, dh.a * s_theta],
            [0, s_alpha, c_alpha, dh.d],
            [0, 0, 0, 1]
        ])
        return T
    
    def forward_kinematics(self, joint_angles: np.ndarray) -> np.ndarray:
        """
        Compute end-effector pose from joint angles (Forward Kinematics)
        
        Args:
            joint_angles: 1D array of 6 joint angles in radians
            
        Returns:
            4x4 homogeneous transformation matrix
        """
        if len(joint_angles) != 6:
            raise ValueError("Require 6 joint angles")
        
        T = np.eye(4)
        
        for i, theta in enumerate(joint_angles):
            dh = self.dh_params[i]
            dh.theta = theta
            T = T @ self._dh_transform(dh)
        
        return T
    
    def get_end_effector_pose(self, joint_angles: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        Get end-effector position and orientation
        
        Args:
            joint_angles: 1D array of 6 joint angles
            
        Returns:
            Tuple of (position [3], rotation_matrix [3x3])
        """
        T = self.forward_kinematics(joint_angles)
        position = T[:3, 3]
        rotation = T[:3, :3]
        return position, rotation
    
    def jacobian(self, joint_angles: np.ndarray, delta: float = 1e-6) -> np.ndarray:
        """
        Compute Jacobian matrix numerically
        
        Args:
            joint_angles: Current joint angles
            delta: Finite difference delta
            
        Returns:
            6x6 Jacobian matrix
        """
        jacobian = np.zeros((6, 6))
        
        # Get current pose
        T_current = self.forward_kinematics(joint_angles)
        p_current = T_current[:3, 3]
        R_current = T_current[:3, :3]
        
        for i in range(6):
            # Perturb joint i
            q_perturb = joint_angles.copy()
            q_perturb[i] += delta
            
            T_perturb = self.forward_kinematics(q_perturb)
            p_perturb = T_perturb[:3, 3]
            R_perturb = T_perturb[:3, :3]
            
            # Numerical differentiation for position
            dp = (p_perturb - p_current) / delta
            jacobian[:3, i] = dp
            
            # Numerical differentiation for orientation (angle-axis)
            dR = R_perturb @ R_current.T
            
            # Extract angle-axis representation
            angle = np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))
            if angle > 1e-6:
                axis = np.array([
                    dR[2, 1] - dR[1, 2],
                    dR[0, 2] - dR[2, 0],
                    dR[1, 0] - dR[0, 1]
                ]) / (2 * np.sin(angle))
                omega = angle * axis / delta
            else:
                omega = np.zeros(3)
            
            jacobian[3:6, i] = omega
        
        return jacobian
    
    def inverse_kinematics(self, target_pose: np.ndarray, 
                          initial_guess: np.ndarray = None,
                          method: str = 'SLSQP') -> Tuple[np.ndarray, bool]:
        """
        Solve inverse kinematics using numerical optimization
        
        Args:
            target_pose: 4x4 target transformation matrix
            initial_guess: Initial joint angle guess (default: zeros)
            method: Optimization method ('SLSQP', 'L-BFGS-B', etc.)
            
        Returns:
            Tuple of (joint_angles, success_flag)
        """
        if initial_guess is None:
            initial_guess = np.zeros(6)
        
        target_pos = target_pose[:3, 3]
        target_rot = target_pose[:3, :3]
        
        def objective(q):
            """Minimize position and orientation error"""
            T = self.forward_kinematics(q)
            current_pos = T[:3, 3]
            current_rot = T[:3, :3]
            
            # Position error
            pos_error = np.linalg.norm(target_pos - current_pos)
            
            # Orientation error (Frobenius norm of rotation difference)
            rot_error = np.linalg.norm(target_rot - current_rot)
            
            return pos_error + 0.5 * rot_error
        
        result = minimize(
            objective,
            initial_guess,
            method=method,
            options={'maxiter': 1000}
        )
        
        return result.x, result.success
    
    def get_joint_limits(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        Get joint angle limits (rad)
        Standard UR robot limits
        
        Returns:
            Tuple of (lower_limits, upper_limits)
        """
        lower = np.array([-np.pi, -np.pi, -np.pi, -np.pi, -np.pi, -np.pi])
        upper = np.array([np.pi, np.pi, np.pi, np.pi, np.pi, np.pi])
        return lower, upper


def create_ur_robot() -> RoboticArm:
    """
    Create UR10-like 6-axis robot configuration
    
    Returns:
        RoboticArm instance with UR-type DH parameters
    """
    # UR10 DH Parameters (approximate)
    dh_params = [
        DHParameter(a=0.0,     d=0.1273, alpha=np.pi/2,   theta=0),
        DHParameter(a=-0.612,  d=0.0,    alpha=0,         theta=0),
        DHParameter(a=-0.5723, d=0.163941, alpha=0,       theta=0),
        DHParameter(a=0.0,     d=0.1157, alpha=np.pi/2,   theta=0),
        DHParameter(a=0.0,     d=0.0921, alpha=-np.pi/2,  theta=0),
        DHParameter(a=0.0,     d=0.0921, alpha=0,         theta=0),
    ]
    return RoboticArm(dh_params)