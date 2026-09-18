"""Reusable Lula inverse-kinematics planning for Isaac Sim robots."""

from pathlib import Path
from typing import Any, Sequence

from isaacsim.robot_motion.motion_generation.lula.kinematics import LulaKinematicsSolver
import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from pxr import Usd, UsdGeom

from pick_place.kinematics import clamp, deg_to_rad, max_abs_joint_delta, rad_to_deg, vector_distance
from pick_place.runtime_state import RuntimeState


class IkPlannerConfig(BaseModel):
    """Immutable numerical and asset settings for a Lula IK planner."""

    model_config = ConfigDict(frozen=True, arbitrary_types_allowed=True, extra="forbid")

    descriptor_version: str = Field(min_length=1)
    descriptor_path: Path
    source_urdf_path: Path
    tcp_urdf_path: Path
    active_joint_names: tuple[str, ...]
    fixed_joint_values: tuple[tuple[str, float], ...]
    ready_pose_deg: tuple[float, ...]
    joint_limits_deg: tuple[tuple[float, float], ...]
    tcp_frame: str = Field(min_length=1)
    tcp_parent_frame: str = Field(min_length=1)
    tcp_offset_m: tuple[float, float, float]
    root_prim_path: str = Field(pattern=r"^/")
    max_iterations: int = Field(gt=0)
    step_limit_rad: float = Field(gt=0.0)
    damping: float = Field(gt=0.0)
    orientation_weight_m_per_rad: float = Field(gt=0.0)
    position_tolerance_m: float = Field(gt=0.0)
    orientation_tolerance_rad: float = Field(gt=0.0)
    pickup_fallback_tolerance_m: float = Field(gt=0.0)
    other_fallback_tolerance_m: float = Field(gt=0.0)
    maximum_stable_deviation_deg: float = Field(gt=0.0)


class LulaIkPlanner:
    """Generate Lula assets and solve deterministic multi-start 6D IK."""

    def __init__(self, config: IkPlannerConfig, runtime: RuntimeState) -> None:
        """Initialize the planner.

        Args:
            config: Validated planner configuration.
            runtime: Process-local cache shared by Isaac runs.
        """
        self.config = config
        self.runtime = runtime

    def _descriptor_text(self) -> str:
        """Render a Lula descriptor for the configured active-arm joints.

        Returns:
            YAML text defining c-space joints, limits, default pose, root link,
            and the generated physical TCP frame.
        """
        lines = ["api_version: 1.0", "cspace:"]
        lines.extend(f"  - {joint}" for joint in self.config.active_joint_names)
        lines.extend([
            "root_link: yumi_base_link",
            "default_q: [" + ", ".join(f"{value:.8f}" for value in deg_to_rad(self.config.ready_pose_deg)) + "]",
            "acceleration_limits: [10, 10, 10, 10, 10, 10, 10]",
            "jerk_limits: [1000, 1000, 1000, 1000, 1000, 1000, 1000]",
            "cspace_to_urdf_rules:",
        ])
        lines.extend(
            f"  - {{name: {name}, rule: fixed, value: {value}}}"
            for name, value in self.config.fixed_joint_values
        )
        lines.extend([
            "collision_spheres:",
            "  - yumi_body:",
            "    - {center: [0, 0, 0.2], radius: 0.05}",
        ])
        return "\n".join(lines) + "\n"

    def _tcp_urdf_text(self) -> str:
        """Attach the configured physical TCP as a fixed URDF child link.

        Returns:
            Source YuMi URDF text with a generated TCP link and fixed joint.

        Raises:
            ValueError: If the source text has no closing robot element.
        """
        text = self.config.source_urdf_path.read_text(encoding="utf-8")
        if f'name="{self.config.tcp_frame}"' in text:
            return text
        x, y, z = self.config.tcp_offset_m
        block = (
            f'  <link name="{self.config.tcp_frame}"/>\n'
            f'  <joint name="{self.config.tcp_frame}_joint" type="fixed">\n'
            f'    <parent link="{self.config.tcp_parent_frame}"/>\n'
            f'    <child link="{self.config.tcp_frame}"/>\n'
            f'    <origin rpy="0 0 0" xyz="{x:.10f} {y:.10f} {z:.10f}"/>\n'
            "  </joint>\n"
        )
        return text.replace("</robot>", block + "</robot>")

    def ensure_assets(self) -> tuple[Path, Path]:
        """Create current descriptor and TCP URDF files.

        Returns:
            Paths to the descriptor and generated URDF.
        """
        descriptor_text = self._descriptor_text()
        urdf_text = self._tcp_urdf_text()
        self.config.descriptor_path.parent.mkdir(parents=True, exist_ok=True)
        if not self.config.descriptor_path.exists() or self.config.descriptor_path.read_text(encoding="utf-8") != descriptor_text:
            self.config.descriptor_path.write_text(descriptor_text, encoding="utf-8")
        if not self.config.tcp_urdf_path.exists() or self.config.tcp_urdf_path.read_text(encoding="utf-8") != urdf_text:
            self.config.tcp_urdf_path.write_text(urdf_text, encoding="utf-8")
        return self.config.descriptor_path, self.config.tcp_urdf_path

    def solver(self) -> Any:
        """Return the versioned Lula solver, creating and caching it as needed.

        Returns:
            Lula kinematics solver for the generated descriptor and TCP URDF.

        Side Effects:
            Writes generated solver assets and updates the shared solver cache
            on the first request for this descriptor version.
        """
        cached = self.runtime.lula_ik_solvers.get(self.config.descriptor_version)
        if cached is not None:
            return cached
        descriptor, tcp_urdf = self.ensure_assets()
        solver = LulaKinematicsSolver(str(descriptor), str(tcp_urdf))
        try:
            solver.bfgs_max_iterations = 150
            solver.ccd_max_iterations = 200
            solver.bfgs_position_weight = 1.0
        except Exception:
            pass
        self.runtime.lula_ik_solvers[self.config.descriptor_version] = solver
        return solver

    def sync_base_pose(self, stage: Usd.Stage) -> Any:
        """Synchronize the Lula root pose with the loaded USD stage.

        Args:
            stage: Active USD stage.

        Returns:
            Configured Lula solver.
        """
        solver = self.solver()
        prim = stage.GetPrimAtPath(self.config.root_prim_path)
        if not prim:
            raise RuntimeError(f"Missing USD Lula root link: {self.config.root_prim_path}")
        matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        translation = matrix.ExtractTranslation()
        rotation = matrix.ExtractRotationQuat()
        imaginary = rotation.GetImaginary()
        solver.set_robot_base_pose(
            np.asarray([float(value) for value in translation], dtype=float),
            np.asarray([float(rotation.GetReal()), *(float(imaginary[i]) for i in range(3))], dtype=float),
        )
        return solver

    def _clamp_radians(self, values: np.ndarray) -> np.ndarray:
        """Clamp a joint vector to configured limits."""
        for index, (low, high) in enumerate(self.config.joint_limits_deg):
            values[index] = clamp(float(values[index]), np.radians(low), np.radians(high))
        return values

    @staticmethod
    def _rotation_vector(matrix: np.ndarray) -> np.ndarray:
        """Convert a rotation matrix to its axis-angle vector.

        Args:
            matrix: Three-by-three rotation matrix.

        Returns:
            Vector whose direction is the rotation axis and magnitude is the
            angle in radians, or zero for negligible rotation.
        """
        cosine = float(np.clip((np.trace(matrix) - 1.0) * 0.5, -1.0, 1.0))
        angle = float(np.arccos(cosine))
        skew = np.array([matrix[2, 1] - matrix[1, 2], matrix[0, 2] - matrix[2, 0], matrix[1, 0] - matrix[0, 1]])
        if angle < 1e-7:
            return 0.5 * skew
        return (angle / (2.0 * max(1e-8, np.sin(angle)))) * skew

    def solve_once(self, target_position: Sequence[float], target_rotation: Sequence[Sequence[float]], seed_pose_deg: Sequence[float], label: str) -> dict[str, Any]:
        """Solve 6D IK from one seed.

        Args:
            target_position: TCP target XYZ in metres.
            target_rotation: Target 3x3 rotation matrix.
            seed_pose_deg: Initial joint configuration in degrees.
            label: Phase label used for diagnostics.

        Returns:
            Solution pose and convergence metrics.
        """
        solver = self.solver()
        target = np.asarray(target_position, dtype=float)
        target_rot = np.asarray(target_rotation, dtype=float)
        q = self._clamp_radians(np.asarray(deg_to_rad(seed_pose_deg), dtype=float))
        best_q, best_error, best_pos, best_orientation = q.copy(), float("inf"), None, float("inf")
        increment = 1e-4
        for _ in range(self.config.max_iterations):
            position, rotation = solver.compute_forward_kinematics(self.config.tcp_frame, q)
            position, rotation = np.asarray(position), np.asarray(rotation)
            position_error = target - position
            orientation_error = self._rotation_vector(target_rot @ rotation.T)
            position_norm = float(np.linalg.norm(position_error))
            orientation_norm = float(np.linalg.norm(orientation_error))
            score = position_norm + self.config.orientation_weight_m_per_rad * orientation_norm
            if score < best_error:
                best_q, best_error, best_pos, best_orientation = q.copy(), score, position.copy(), orientation_norm
            if position_norm <= self.config.position_tolerance_m and orientation_norm <= self.config.orientation_tolerance_rad:
                break
            jacobian = np.zeros((6, len(q)))
            for index in range(len(q)):
                high, low = q.copy(), q.copy()
                high[index] += increment
                low[index] -= increment
                pos_high, rot_high = solver.compute_forward_kinematics(self.config.tcp_frame, high)
                pos_low, rot_low = solver.compute_forward_kinematics(self.config.tcp_frame, low)
                jacobian[:3, index] = (np.asarray(pos_high) - np.asarray(pos_low)) / (2.0 * increment)
                jacobian[3:, index] = self._rotation_vector(np.asarray(rot_high) @ np.asarray(rot_low).T) / (2.0 * increment)
            weighted = jacobian.copy()
            weighted[3:, :] *= self.config.orientation_weight_m_per_rad
            error = np.concatenate((position_error, self.config.orientation_weight_m_per_rad * orientation_error))
            lhs = weighted @ weighted.T + self.config.damping**2 * np.eye(6)
            try:
                delta = weighted.T @ np.linalg.solve(lhs, error)
            except Exception:
                delta = weighted.T @ np.linalg.pinv(lhs) @ error
            norm = float(np.linalg.norm(delta))
            if norm > self.config.step_limit_rad:
                delta *= self.config.step_limit_rad / norm
            q = self._clamp_radians(q + delta)
        pose = rad_to_deg(best_q)
        deviation = max_abs_joint_delta(pose, seed_pose_deg)
        position_error = vector_distance(best_pos, target) if best_pos is not None else float("inf")
        tolerance = self.config.pickup_fallback_tolerance_m if "pick_" in label or "_descent_" in label else self.config.other_fallback_tolerance_m
        if position_error > tolerance or best_orientation > self.config.orientation_tolerance_rad or deviation > self.config.maximum_stable_deviation_deg:
            raise RuntimeError(f"6D DLS TCP IK failed for {label}: position_error_m={position_error:.4f}, orientation_error_rad={best_orientation:.4f}, stable_deviation_deg={deviation:.1f}")
        return {"ok": True, "pose": pose, "position_error_m": position_error, "orientation_error_rad": best_orientation, "target": target.tolist(), "fk_position": best_pos.tolist() if best_pos is not None else None, "stable_deviation_deg": deviation, "fallback_position_tolerance_m": tolerance}

    def solve(self, target_position: Sequence[float], target_rotation: Sequence[Sequence[float]], seed_pose_deg: Sequence[float], label: str) -> dict[str, Any]:
        """Solve IK from deterministic seeds and select the nearest valid pose.

        Args:
            target_position: Desired TCP XYZ position in metres.
            target_rotation: Desired three-by-three TCP rotation matrix.
            seed_pose_deg: Preferred active-arm seed pose in degrees.
            label: Target label included in diagnostics and errors.

        Returns:
            Best valid solution record ranked by deviation from the preferred seed.

        Raises:
            RuntimeError: If no deterministic seed yields an acceptable pose.
        """
        neutral = [(low + high) * 0.5 for low, high in self.config.joint_limits_deg]
        candidates = [("preceding_configuration", list(seed_pose_deg)), ("configured_safe_home", list(self.config.ready_pose_deg)), ("joint_limit_midpoint", neutral)]
        for shoulder in (-20.0, 0.0, 20.0):
            for elbow in (-20.0, 0.0, 20.0):
                if shoulder == elbow == 0.0:
                    continue
                candidate = list(self.config.ready_pose_deg)
                candidate[0] = clamp(candidate[0] + shoulder, *self.config.joint_limits_deg[0])
                candidate[2] = clamp(candidate[2] + elbow, *self.config.joint_limits_deg[2])
                candidates.append((f"home_basin_{shoulder:+.0f}_{elbow:+.0f}", candidate))
        solutions, failures = [], []
        for source, candidate in candidates:
            try:
                solution = self.solve_once(target_position, target_rotation, candidate, label)
            except Exception as exc:
                failures.append({"seed_source": source, "error": str(exc)})
                continue
            solution["seed_source"] = source
            solution["distance_from_preceding_deg"] = max_abs_joint_delta(solution["pose"], seed_pose_deg)
            solutions.append(solution)
        if not solutions:
            raise RuntimeError(f"multi-start IK failed for {label}: {failures}")
        return min(solutions, key=lambda result: (result["distance_from_preceding_deg"], result["position_error_m"] + self.config.orientation_weight_m_per_rad * result["orientation_error_rad"]))
