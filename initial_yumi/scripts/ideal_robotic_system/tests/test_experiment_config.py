import json
import tempfile
import unittest
from pathlib import Path

from ideal_robotic_system.experiment_config import load_experiment_config


class ExperimentConfigTests(unittest.TestCase):
    def test_missing_config_has_no_override(self):
        config = load_experiment_config(Path("does-not-exist.json"))
        self.assertIsNone(config.forced_initial_cube_xy)
        self.assertEqual(config.cube_mass_kg, 0.040)

    def test_loads_forced_xy(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps({"forced_initial_cube_xy": [0.33, -0.19]}), encoding="utf-8")
            self.assertEqual(load_experiment_config(path).forced_initial_cube_xy, (0.33, -0.19))

    def test_loads_bounded_robustness_conditions(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "conditions.json"
            path.write_text(json.dumps({
                "cube_mass_kg": 0.06, "cube_color_rgb": [1, 0, 0],
                "static_friction": 0.8, "dynamic_friction": 0.6,
            }), encoding="utf-8")
            config = load_experiment_config(path)
            self.assertEqual(config.cube_color_rgb, (1.0, 0.0, 0.0))
            self.assertEqual(config.cube_mass_kg, 0.06)


if __name__ == "__main__":
    unittest.main()
