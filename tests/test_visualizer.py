import unittest
import matplotlib
matplotlib.use("Agg")  # Headless backend for testing

from dh_kinematics import DHParam
from presets import get_preset
from visualizer import RobotVisualizer


class TestVisualizer(unittest.TestCase):

    def test_visualizer_initialization(self):
        arm = get_preset("2dof_planar")
        viz = RobotVisualizer(arm, title="Test 2-DOF Arm")
        self.assertIsNotNone(viz.fig)
        self.assertIsNotNone(viz.ax)
        self.assertEqual(len(viz.sliders), 2)

    def test_slider_update_updates_positions(self):
        arm = get_preset("2dof_planar")
        viz = RobotVisualizer(arm, title="Test 2-DOF Arm")

        # Initial end-effector (theta1=0, theta2=0 -> x=1.8, y=0, z=0)
        self.assertAlmostEqual(viz.current_result.end_effector_pos[0], 1.8, places=4)

        # Simulate slider change: theta1 = 90 deg
        viz.on_slider_change(None)
        viz.sliders[0].set_val(90.0)

        # End-effector should now be at x=0, y=1.8, z=0
        self.assertAlmostEqual(viz.current_result.end_effector_pos[0], 0.0, places=4)
        self.assertAlmostEqual(viz.current_result.end_effector_pos[1], 1.8, places=4)

    def test_reset_button(self):
        arm = get_preset("2dof_planar")
        viz = RobotVisualizer(arm, title="Test 2-DOF Arm")

        viz.sliders[0].set_val(45.0)
        self.assertEqual(viz.sliders[0].val, 45.0)

        viz.reset(None)
        self.assertEqual(viz.sliders[0].val, 0.0)


if __name__ == "__main__":
    unittest.main()
