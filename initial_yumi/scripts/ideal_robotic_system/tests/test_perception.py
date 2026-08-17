import math
import unittest

from pydantic import ValidationError

from ideal_robotic_system.perception import (
    ObjectObservation,
    ObservationPolicy,
    PoseSensorModel,
    validate_observation,
)


class PerceptionValidationTests(unittest.TestCase):
    def setUp(self):
        self.policy = ObservationPolicy(
            expected_frame_id="world",
            maximum_age_s=0.5,
            minimum_confidence=0.9,
            workspace_x_m=(0.3, 0.4),
            workspace_y_m=(-0.25, -0.05),
            workspace_z_m=(0.0, 0.2),
        )

    def observation(self, **changes):
        values = {
            "object_id": "cube",
            "position_m": (0.33, -0.19, 0.0175),
            "orientation_xyzw": (0.0, 0.0, 0.0, 1.0),
            "frame_id": "world",
            "timestamp_s": 100.0,
            "confidence": 1.0,
            "source": "test",
        }
        values.update(changes)
        return ObjectObservation(**values)

    def test_accepts_fresh_observation(self):
        decision = validate_observation(self.observation(), self.policy, now_s=100.1)
        self.assertTrue(decision.allowed)

    def test_rejects_stale_and_wrong_frame(self):
        self.assertEqual(
            validate_observation(self.observation(), self.policy, now_s=101.0).reason,
            "stale_observation",
        )
        self.assertEqual(
            validate_observation(self.observation(frame_id="camera"), self.policy, now_s=100.1).reason,
            "unexpected_coordinate_frame",
        )

    def test_rejects_workspace_and_non_finite_data(self):
        outside = self.observation(position_m=(0.5, -0.19, 0.0175))
        self.assertEqual(validate_observation(outside, self.policy, 100.1).reason, "object_outside_x_workspace")
        invalid = self.observation(position_m=(math.nan, -0.19, 0.0175))
        self.assertEqual(validate_observation(invalid, self.policy, 100.1).reason, "non_finite_observation")

    def test_pydantic_rejects_invalid_confidence(self):
        with self.assertRaises(ValidationError):
            self.observation(confidence=1.1)

    def test_sensor_model_rejects_negative_noise(self):
        with self.assertRaises(ValidationError):
            PoseSensorModel(position_noise_std_m=-0.001, latency_s=0.02, confidence=0.99)


if __name__ == "__main__":
    unittest.main()
