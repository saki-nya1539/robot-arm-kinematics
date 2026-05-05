"""
Main demonstration of Robot Arm Kinematics
"""

import numpy as np
from robot_arm import create_ur_robot
from visualization import RobotVisualizer
import matplotlib.pyplot as plt

def demo_forward_kinematics():
    """Demo: Forward Kinematics"""
    print("=" * 60)
    print("DEMO 1: Forward Kinematics")
    print("=" * 60)
    
    robot = create_ur_robot()
    joint_angles = np.array([0.5, -0.8, 0.3, 0.1, 0.2, 0.0])
    
    T = robot.forward_kinematics(joint_angles)
    pos, rot = robot.get_end_effector_pose(joint_angles)
    
    print(f"\nJoint Angles (rad): {joint_angles}")
    print(f"\nEnd-Effector Position:\n{pos}")
    print(f"\nRotation Matrix:\n{rot}")
    print(f"\nHomogeneous Transform:\n{T}")
    
    # Visualization
    visualizer = RobotVisualizer(robot)
    visualizer.plot_robot(joint_angles)
    plt.show()

def demo_inverse_kinematics():
    """Demo: Inverse Kinematics"""
    print("\n" + "=" * 60)
    print("DEMO 2: Inverse Kinematics")
    print("=" * 60)
    
    robot = create_ur_robot()
    
    # Define target pose
    target_pose = np.eye(4)
    target_pose[0, 3] = 0.5  # 0.5m in x
    target_pose[1, 3] = 0.3  # 0.3m in y
    target_pose[2, 3] = 0.8  # 0.8m in z
    
    print(f"\nTarget Position:\n{target_pose[:3, 3]}")
    
    # Solve IK
    q_solution, success = robot.inverse_kinematics(target_pose)
    
    if success:
        print(f"\nSolution found!")
        print(f"Joint Angles: {q_solution}")
        
        # Verify
        T_verify = robot.forward_kinematics(q_solution)
        print(f"\nVerification - Achieved Position:\n{T_verify[:3, 3]}")
        print(f"Position Error: {np.linalg.norm(target_pose[:3, 3] - T_verify[:3, 3]):.6f} m")
        
        # Visualization
        visualizer = RobotVisualizer(robot)
        visualizer.plot_robot(q_solution, target_pose)
        plt.show()
    else:
        print("No solution found!")

def demo_jacobian():
    """Demo: Jacobian Matrix"""
    print("\n" + "=" * 60)
    print("DEMO 3: Jacobian Matrix")
    print("=" * 60)
    
    robot = create_ur_robot()
    joint_angles = np.zeros(6)
    
    J = robot.jacobian(joint_angles)
    
    print(f"\nJacobian at zero configuration:\n{J}")
    print(f"\nJacobian Rank: {np.linalg.matrix_rank(J)}")
    print(f"Jacobian Determinant: {np.linalg.det(J[:6, :6]):.6f}")

if __name__ == "__main__":
    demo_forward_kinematics()
    demo_inverse_kinematics()
    demo_jacobian()