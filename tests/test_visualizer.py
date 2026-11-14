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
        viz.sliders[1].set_val(-30.0)
        self.assertEqual(viz.sliders[0].val, 45.0)
        self.assertEqual(viz.sliders[1].val, -30.0)

        viz.reset(None)
        self.assertEqual(viz.sliders[0].val, 0.0)
        self.assertEqual(viz.sliders[1].val, 0.0)
        self.assertAlmostEqual(viz.current_result.end_effector_pos[0], 1.8, places=4)

    def test_toggle_frames_updates_visibility_and_button_label(self):
        arm = get_preset("3dof_spatial")
        viz = RobotVisualizer(arm, title="Test 3-DOF Arm")

        self.assertTrue(viz.show_frames)
        self.assertEqual(viz.btn_frames.label.get_text(), "Frames: ON")
        self.assertGreater(len(viz.frame_lines_x[0].get_xdata()), 0)

        viz.toggle_frames(None)
        self.assertFalse(viz.show_frames)
        self.assertEqual(viz.btn_frames.label.get_text(), "Frames: OFF")
        self.assertEqual(len(viz.frame_lines_x[0].get_xdata()), 0)

        viz.toggle_frames(None)
        self.assertTrue(viz.show_frames)
        self.assertEqual(viz.btn_frames.label.get_text(), "Frames: ON")

    def test_zlim_supports_negative_reach_and_light_mode_renders(self):
        arm = get_preset("stanford")
        viz = RobotVisualizer(arm, title="Stanford Light", dark_mode=False, preset_name="stanford")
        z_min, z_max = viz.ax.get_zlim()
        self.assertLess(z_min, 0.0)
        self.assertGreater(z_max, 0.0)
        viz.fig.canvas.draw()

    def test_preset_switching_rebuilds_sliders_and_artists(self):
        arm = get_preset("2dof_planar")
        viz = RobotVisualizer(arm, preset_name="2dof_planar")
        self.assertEqual(len(viz.sliders), 2)

        viz.load_preset("puma560")
        self.assertEqual(viz.active_preset, "puma560")
        self.assertEqual(viz.num_joints, 6)
        self.assertEqual(len(viz.sliders), 6)
        self.assertEqual(len(viz.d_offset_lines), 6)
        self.assertEqual(len(viz.frame_lines_x), 7)
        viz.fig.canvas.draw()

    def test_trail_dog_leg_and_camera_views(self):
        arm = get_preset("scara")
        viz = RobotVisualizer(arm, preset_name="scara")

        # Moving a slider appends to EE trail
        viz.sliders[0].set_val(45.0)
        self.assertGreaterEqual(len(viz.trail_points), 2)

        # Toggling trail clears and updates button label
        viz.toggle_trail(None)
        self.assertFalse(viz.show_trail)
        self.assertEqual(viz.btn_trail.label.get_text(), "Trail: OFF")
        self.assertEqual(len(viz.trail_points), 0)

        # Toggling DH dog-leg mode switches to direct chord
        viz.toggle_dog_leg(None)
        self.assertFalse(viz.dog_leg_mode)
        self.assertEqual(viz.btn_dh_mode.label.get_text(), "DH: Direct")
        self.assertGreater(len(viz.direct_link_line.get_xdata()), 0)

        # Camera quick-view updates elevation and azimuth
        viz.set_view(90.0, -90.0)
        self.assertAlmostEqual(viz.ax.elev, 90.0)
        self.assertAlmostEqual(viz.ax.azim, -90.0)


if __name__ == "__main__":
    unittest.main()
