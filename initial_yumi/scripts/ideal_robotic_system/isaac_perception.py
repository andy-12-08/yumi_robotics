"""Isaac Sim implementation of the perception boundary."""

import time
import random

from pxr import Usd, UsdGeom

from .perception import ObjectObservation, PoseSensorModel
from .calibration import RigidTransform, transform_orientation, transform_position


class UsdGroundTruthPerception:
    """Produces explicit observations from privileged USD ground truth."""

    def __init__(self, stage, frame_id="world"):
        self.stage = stage
        self.frame_id = frame_id

    def observe(self, object_id: str, prim_path: str) -> ObjectObservation:
        prim = self.stage.GetPrimAtPath(prim_path)
        if not prim:
            raise LookupError(f"Perception target does not exist: {prim_path}")
        matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        position = matrix.ExtractTranslation()
        quaternion = matrix.ExtractRotation().GetQuat()
        imaginary = quaternion.GetImaginary()
        return ObjectObservation(
            object_id=object_id,
            position_m=(float(position[0]), float(position[1]), float(position[2])),
            orientation_xyzw=(
                float(imaginary[0]),
                float(imaginary[1]),
                float(imaginary[2]),
                float(quaternion.GetReal()),
            ),
            frame_id=self.frame_id,
            timestamp_s=time.time(),
            confidence=1.0,
            source="isaac_usd_ground_truth",
        )


class SimulatedPoseSensorPerception(UsdGroundTruthPerception):
    """USD-backed pose sensor with explicit noise, latency, and confidence."""

    def __init__(self, stage, sensor_model: PoseSensorModel, frame_id="world", seed=None):
        super().__init__(stage, frame_id=frame_id)
        self.sensor_model = sensor_model
        self.random = random.Random(seed)

    def observe(self, object_id: str, prim_path: str) -> ObjectObservation:
        truth = super().observe(object_id, prim_path)
        noisy_position = tuple(
            value + self.random.gauss(0.0, self.sensor_model.position_noise_std_m)
            for value in truth.position_m
        )
        return ObjectObservation(
            object_id=truth.object_id,
            position_m=noisy_position,
            orientation_xyzw=truth.orientation_xyzw,
            frame_id=truth.frame_id,
            timestamp_s=truth.timestamp_s - self.sensor_model.latency_s,
            confidence=self.sensor_model.confidence,
            source="isaac_simulated_pose_sensor",
        )


class CalibratedPerception:
    """Transforms an underlying sensor observation into the robot base frame."""

    def __init__(self, sensor, calibration: RigidTransform):
        self.sensor = sensor
        self.calibration = calibration

    def observe(self, object_id: str, prim_path: str = None) -> ObjectObservation:
        if prim_path is None:
            observation = self.sensor.observe(object_id)
        else:
            observation = self.sensor.observe(object_id, prim_path)
        if observation.frame_id != self.calibration.source_frame:
            raise ValueError(
                f"Calibration expects {self.calibration.source_frame}, received {observation.frame_id}"
            )
        return ObjectObservation(
            object_id=observation.object_id,
            position_m=transform_position(observation.position_m, self.calibration),
            orientation_xyzw=transform_orientation(observation.orientation_xyzw, self.calibration),
            frame_id=self.calibration.target_frame,
            timestamp_s=observation.timestamp_s,
            confidence=observation.confidence,
            source=f"{observation.source}+calibrated",
        )
