import unittest

try:
    import numpy as np
except ModuleNotFoundError:
    np = None

from ideal_robotic_system.camera_perception import CameraFrame
from ideal_robotic_system.isaac_rgbd import BlueCubeRgbdPoseEstimator, ChromaticCubeRgbdPoseEstimator


class FakeCamera:
    def get_world_points_from_image_coords(self, pixels, depth, device=None):
        return np.column_stack((pixels[:, 0] * 0.001, pixels[:, 1] * 0.001, depth))

    def get_world_pose(self):
        return np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0, 0.0])


@unittest.skipUnless(np is not None, "NumPy is supplied by Isaac Sim, not the host environment")
class IsaacRgbdEstimatorTests(unittest.TestCase):
    def test_segments_blue_and_uses_depth_projection(self):
        rgb = np.zeros((20, 20, 3), dtype=float)
        rgb[5:15, 6:16, 2] = 1.0
        depth = np.ones((20, 20), dtype=float) * 0.5
        frame = CameraFrame(frame_id="world", timestamp_s=1.0, color=rgb, depth=depth, camera_info={})
        detection = BlueCubeRgbdPoseEstimator(FakeCamera(), minimum_pixels=20).estimate("cube", frame)
        self.assertAlmostEqual(detection.position_m[0], 0.0105, places=4)
        self.assertAlmostEqual(detection.position_m[1], 0.0225, places=4)
        self.assertAlmostEqual(detection.position_m[2], 0.4825, places=4)

    def test_rejects_missing_segmentation(self):
        frame = CameraFrame(
            frame_id="world", timestamp_s=1.0, color=np.zeros((10, 10, 3)),
            depth=np.ones((10, 10)), camera_info={},
        )
        with self.assertRaisesRegex(LookupError, "segmentation"):
            BlueCubeRgbdPoseEstimator(FakeCamera()).estimate("cube", frame)

    def test_configurable_color_segments_red_object(self):
        rgb = np.zeros((20, 20, 3), dtype=float)
        rgb[5:15, 6:16, 0] = 1.0
        depth = np.ones((20, 20), dtype=float) * 0.5
        frame = CameraFrame(frame_id="world", timestamp_s=1.0, color=rgb, depth=depth, camera_info={})
        detection = ChromaticCubeRgbdPoseEstimator(
            FakeCamera(), minimum_pixels=20, target_rgb=(1.0, 0.0, 0.0)
        ).estimate("cube", frame)
        self.assertEqual(detection.object_id, "cube")

    def test_achromatic_target_fails_closed(self):
        frame = CameraFrame(
            frame_id="world", timestamp_s=1.0,
            color=np.ones((20, 20, 3), dtype=float) * 0.35,
            depth=np.ones((20, 20), dtype=float) * 0.5, camera_info={},
        )
        estimator = ChromaticCubeRgbdPoseEstimator(
            FakeCamera(), target_rgb=(0.35, 0.35, 0.35)
        )
        with self.assertRaisesRegex(LookupError, "chromatic contrast"):
            estimator.estimate("cube", frame)


if __name__ == "__main__":
    unittest.main()
