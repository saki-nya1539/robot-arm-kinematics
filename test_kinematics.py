"""
Unit Tests for Robot Kinematics
"""

import numpy as np
import pytest
from robot_arm import RoboticArm, create_ur_robot, DHParameter

class TestRobotKinematics:
    """Test suite for kinematics"""
    
    @pytest.fixture
    def robot(self):
        return create_ur_robot()
    
    def test_forward_kinematics_zero_config(self, robot):
        """Test FK at zero configuration"""
        joint_angles = np.zeros(6)
        T = robot.forward_kinematics(joint_angles)
        
        assert T.shape == (4, 4)
        assert np.allclose(T[3, :], [0, 0, 0, 1])
    
    def test_jacobian_shape(self, robot):
        """Test Jacobian matrix shape"""
        joint_angles = np.zeros(6)
        J = robot.jacobian(joint_angles)
        
        assert J.shape == (6, 6)
    
    def test_inverse_kinematics_convergence(self, robot):
        """Test inverse kinematics convergence"""
        # Define target pose (identity + 1m offset in x)
        target_pose = np.eye(4)
        target_pose[0, 3] = 1.0
        
        q_solution, success = robot.inverse_kinematics(target_pose)
        
        assert len(q_solution) == 6
        assert success
    
    def test_inverse_kinematics_validation(self, robot):
        """Test that IK solution produces correct FK"""
        # Random joint angles
        q_initial = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
        
        # Forward kinematics
        T_target = robot.forward_kinematics(q_initial)
        
        # Inverse kinematics
        q_solution, success = robot.inverse_kinematics(T_target, q_initial)
        
        # Verify FK with solution
        T_result = robot.forward_kinematics(q_solution)
        
        # Check position error
        pos_error = np.linalg.norm(T_target[:3, 3] - T_result[:3, 3])
        assert pos_error < 1e-4

if __name__ == "__main__":
    pytest.main([__file__, "-v"])