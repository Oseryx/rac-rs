import json
import os
import tempfile
import unittest

from dh_kinematics import forward_kinematics
from presets import PRESETS, get_preset, list_presets, load_from_json, save_to_json


class TestPresets(unittest.TestCase):

    def test_preset_names_exist(self):
        presets = list_presets()
        self.assertIn("2dof_planar", presets)
        self.assertIn("3dof_spatial", presets)
        self.assertIn("puma560", presets)
        self.assertIn("ur5", presets)
        self.assertIn("scara", presets)

    def test_presets_forward_kinematics_valid(self):
        """All presets should run through forward_kinematics without error."""
        for name in list_presets():
            arm = get_preset(name)
            self.assertGreater(len(arm), 0, f"Preset {name} is empty")
            result = forward_kinematics(arm, degrees=True)
            self.assertEqual(len(result.positions), len(arm) + 1)
            # Ensure no NaNs or Infs
            for pos in result.positions:
                for coord in pos:
                    self.assertFalse(math_is_invalid(coord), f"Invalid coordinate {coord} in preset {name}")

    def test_json_roundtrip(self):
        """Test exporting DH parameters to JSON and loading them back."""
        original_arm = get_preset("2dof_planar")
        with tempfile.NamedTemporaryFile("w+", suffix=".json", delete=False) as f:
            temp_path = f.name

        try:
            save_to_json(original_arm, temp_path)
            loaded_arm = load_from_json(temp_path)
            self.assertEqual(len(loaded_arm), len(original_arm))
            for orig, loaded in zip(original_arm, loaded_arm):
                self.assertAlmostEqual(orig.theta, loaded.theta)
                self.assertAlmostEqual(orig.d, loaded.d)
                self.assertAlmostEqual(orig.a, loaded.a)
                self.assertAlmostEqual(orig.alpha, loaded.alpha)
                self.assertEqual(orig.joint_type, loaded.joint_type)
        finally:
            if os.path.exists(temp_path):
                os.remove(temp_path)


def math_is_invalid(val: float) -> bool:
    import math
    return math.isnan(val) or math.isinf(val)


if __name__ == "__main__":
    unittest.main()
