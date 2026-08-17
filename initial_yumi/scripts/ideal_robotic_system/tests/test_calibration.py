import unittest

from pydantic import ValidationError

from ideal_robotic_system.calibration import RigidTransform, transform_position


class CalibrationTests(unittest.TestCase):
    def test_identity_and_translation(self):
        transform = RigidTransform(
            source_frame="world", target_frame="base", translation_m=(1, 2, 3),
            rotation_xyzw=(0, 0, 0, 1),
        )
        self.assertEqual(transform_position((0.5, 0.5, 0.5), transform), (1.5, 2.5, 3.5))

    def test_rejects_non_normalized_rotation(self):
        with self.assertRaises(ValidationError):
            RigidTransform(
                source_frame="a", target_frame="b", translation_m=(0, 0, 0),
                rotation_xyzw=(0, 0, 0, 2),
            )


if __name__ == "__main__":
    unittest.main()
