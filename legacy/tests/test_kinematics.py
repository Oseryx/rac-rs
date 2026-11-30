import math
import unittest

from dh_kinematics import DHParam, dh_transform, forward_kinematics, matrix_to_rpy


class TestDHKinematics(unittest.TestCase):

    def test_identity_dh_transform(self):
        """A zero DH parameter link should yield the 4x4 identity matrix."""
        T = dh_transform(theta=0.0, d=0.0, a=0.0, alpha=0.0)
        expected = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]
        for i in range(4):
            for j in range(4):
                self.assertAlmostEqual(T[i][j], expected[i][j], places=6)

    def test_pure_translation_and_rotation(self):
        """Test standard DH transform with a known translation and rotation."""
        # theta = 90 deg (pi/2), d = 2.0, a = 1.0, alpha = 0
        T = dh_transform(theta=math.pi / 2, d=2.0, a=1.0, alpha=0.0)
        # cos(90)=0, sin(90)=1
        # [ 0, -1, 0, 0 ]
        # [ 1,  0, 0, 1 ]  (a * sin(theta) = 1 * 1 = 1)
        # [ 0,  0, 1, 2 ]
        # [ 0,  0, 0, 1 ]
        self.assertAlmostEqual(T[0][0], 0.0, places=6)
        self.assertAlmostEqual(T[0][1], -1.0, places=6)
        self.assertAlmostEqual(T[0][3], 0.0, places=6)  # a * cos(90) = 0
        self.assertAlmostEqual(T[1][0], 1.0, places=6)
        self.assertAlmostEqual(T[1][1], 0.0, places=6)
        self.assertAlmostEqual(T[1][3], 1.0, places=6)  # a * sin(90) = 1
        self.assertAlmostEqual(T[2][2], 1.0, places=6)
        self.assertAlmostEqual(T[2][3], 2.0, places=6)  # d = 2

    def test_2link_planar_forward_kinematics(self):
        """Test a 2-DOF planar robot arm with links of lengths 1.0 and 0.5."""
        arm = [
            DHParam(theta=0.0, d=0.0, a=1.0, alpha=0.0, joint_type="revolute"),
            DHParam(theta=0.0, d=0.0, a=0.5, alpha=0.0, joint_type="revolute"),
        ]

        # Case 1: theta1 = 0, theta2 = 0 -> Arm stretched along X-axis
        result = forward_kinematics(arm, joint_values=[0.0, 0.0], degrees=True)
        self.assertEqual(len(result.positions), 3)  # base, joint1, end-effector
        # base is (0, 0, 0)
        self.assertAlmostEqual(result.positions[0][0], 0.0, places=6)
        self.assertAlmostEqual(result.positions[0][1], 0.0, places=6)
        self.assertAlmostEqual(result.positions[0][2], 0.0, places=6)
        # joint 1 origin is at (1.0, 0, 0)
        self.assertAlmostEqual(result.positions[1][0], 1.0, places=6)
        self.assertAlmostEqual(result.positions[1][1], 0.0, places=6)
        self.assertAlmostEqual(result.positions[1][2], 0.0, places=6)
        # end-effector is at (1.5, 0, 0)
        self.assertAlmostEqual(result.end_effector_pos[0], 1.5, places=6)
        self.assertAlmostEqual(result.end_effector_pos[1], 0.0, places=6)
        self.assertAlmostEqual(result.end_effector_pos[2], 0.0, places=6)

        # Case 2: theta1 = 90 deg, theta2 = 0 -> Arm pointing along Y-axis
        result = forward_kinematics(arm, joint_values=[90.0, 0.0], degrees=True)
        self.assertAlmostEqual(result.end_effector_pos[0], 0.0, places=6)
        self.assertAlmostEqual(result.end_effector_pos[1], 1.5, places=6)
        self.assertAlmostEqual(result.end_effector_pos[2], 0.0, places=6)

        # Case 3: theta1 = 90 deg, theta2 = 90 deg
        # First link goes to (0, 1, 0), second link turns 90 deg left along -X
        # End effector at (-0.5, 1.0, 0)
        result = forward_kinematics(arm, joint_values=[90.0, 90.0], degrees=True)
        self.assertAlmostEqual(result.end_effector_pos[0], -0.5, places=6)
        self.assertAlmostEqual(result.end_effector_pos[1], 1.0, places=6)
        self.assertAlmostEqual(result.end_effector_pos[2], 0.0, places=6)

    def test_prismatic_joint(self):
        """Test forward kinematics with a prismatic joint (variable d)."""
        arm = [
            DHParam(theta=0.0, d=0.0, a=0.0, alpha=0.0, joint_type="prismatic"),
        ]
        result = forward_kinematics(arm, joint_values=[2.5], degrees=True)
        # Joint extends along Z by 2.5
        self.assertAlmostEqual(result.end_effector_pos[0], 0.0, places=6)
        self.assertAlmostEqual(result.end_effector_pos[1], 0.0, places=6)
        self.assertAlmostEqual(result.end_effector_pos[2], 2.5, places=6)

    def test_intermediate_positions_and_rpy(self):
        """Test DH dog-leg intermediate points (d along z_{i-1}) and RPY extraction."""
        arm = [
            DHParam(theta=90.0, d=0.5, a=1.0, alpha=0.0, joint_type="revolute"),
        ]
        result = forward_kinematics(arm, degrees=True)
        self.assertEqual(len(result.intermediate_positions), 1)
        # First translate d=0.5 along z_0 -> (0, 0, 0.5)
        self.assertAlmostEqual(result.intermediate_positions[0][0], 0.0, places=6)
        self.assertAlmostEqual(result.intermediate_positions[0][1], 0.0, places=6)
        self.assertAlmostEqual(result.intermediate_positions[0][2], 0.5, places=6)

        # Pure Z rotation of 90 deg -> yaw=90, roll=0, pitch=0
        roll, pitch, yaw = matrix_to_rpy(result.transforms[-1], degrees=True)
        self.assertAlmostEqual(roll, 0.0, places=6)
        self.assertAlmostEqual(pitch, 0.0, places=6)
        self.assertAlmostEqual(yaw, 90.0, places=6)


if __name__ == "__main__":
    unittest.main()
