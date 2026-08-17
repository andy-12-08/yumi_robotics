import unittest

from ideal_robotic_system.camera_perception import CameraFrame, PoseDetection, RgbdCameraPerception


class Source:
    def capture(self):
        return CameraFrame(frame_id="camera", timestamp_s=10.0, color=object(), depth=object(), camera_info={})


class Estimator:
    def __init__(self, object_id="cube"):
        self.object_id = object_id

    def estimate(self, object_id, frame):
        return PoseDetection(
            object_id=self.object_id,
            position_m=(0.33, -0.19, 0.0175),
            orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
            confidence=0.95,
        )


class CameraPerceptionTests(unittest.TestCase):
    def test_converts_detection_without_ground_truth_dependency(self):
        observation = RgbdCameraPerception(Source(), Estimator()).observe("cube")
        self.assertEqual(observation.frame_id, "camera")
        self.assertEqual(observation.timestamp_s, 10.0)
        self.assertEqual(observation.source, "rgbd_pose_estimator")
        self.assertAlmostEqual(observation.confidence, 0.95)

    def test_rejects_wrong_detection_identity(self):
        with self.assertRaisesRegex(ValueError, "wrong object_id"):
            RgbdCameraPerception(Source(), Estimator("other")).observe("cube")


if __name__ == "__main__":
    unittest.main()
