"""Calibrate sensor observations into the robot base frame."""

from pick_place.core.perception import ObjectObservation
from pick_place.core.calibration import RigidTransform, transform_orientation, transform_position


class CalibratedPerception:
    """Transforms an underlying sensor observation into the robot base frame."""

    def __init__(self, sensor, calibration: RigidTransform):
        """Bind a pose sensor to a source-to-target rigid transform.

        Args:
            sensor: Object-pose provider returning ``ObjectObservation``.
            calibration: Transform from the sensor frame to the robot frame.
        """
        self.sensor = sensor
        self.calibration = calibration

    def observe(self, object_id: str, prim_path: str = None) -> ObjectObservation:
        """Observe an object and transform its pose into the target frame.

        Args:
            object_id: Logical identifier expected from the sensor.
            prim_path: Optional USD prim path for sensors that require one.

        Returns:
            Calibrated observation expressed in the target frame.

        Raises:
            ValueError: If the observation frame differs from the calibrated
                source frame.
        """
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
