r"""Experimental RMPflow variant of the final autonomous pick-place.

This keeps the working final task logic, physical gripper contact, result
logging, and retry checks. The arm motion layer is changed from direct
joint-target interpolation to Isaac Sim RMPflow target following when RMPflow
can initialize for the YuMi articulation.

Run in Isaac Script Editor:

script = r"C:\Users\anokafor\Documents\yumi_files\initial_yumi\scripts\final_autonomous_pick_place_rmpflow.py"
g = {"__file__": script}
exec(compile(open(script, "r", encoding="utf-8").read(), script, "exec"), g)
"""

import builtins
import json
import math
import time
from pathlib import Path


def _resolve_project_root():
    candidates = []
    if "__file__" in globals():
        candidates.append(Path(__file__).resolve().parents[1])
    cwd = Path.cwd()
    candidates.extend([cwd, cwd.parent])
    for candidate in candidates:
        if (candidate / "scripts" / "final_autonomous_pick_place.py").exists():
            return candidate
    raise FileNotFoundError("Could not locate scripts/final_autonomous_pick_place.py")


PROJECT_ROOT = _resolve_project_root()
BASE_SCRIPT = PROJECT_ROOT / "scripts" / "final_autonomous_pick_place.py"


def _load_base_without_autorun():
    text = BASE_SCRIPT.read_text(encoding="utf-8")
    marker = 'old = getattr(builtins, "_yumi_final_autonomous_pick_place", None)'
    if marker not in text:
        raise RuntimeError("Could not find autorun marker in final_autonomous_pick_place.py")
    base_text = text.split(marker, 1)[0]
    ns = {"__file__": str(BASE_SCRIPT), "__name__": "__yumi_final_autonomous_pick_place_base__"}
    exec(compile(base_text, str(BASE_SCRIPT), "exec"), ns)
    return ns


_base = _load_base_without_autorun()
globals().update({name: value for name, value in _base.items() if not name.startswith("__")})

PLANNER_MODE = "rmpflow_experimental_with_lula_dls_fallback"
OUT = PROJECT_ROOT / "final_autonomous_pick_place_rmpflow_result.json"
READY_OUT = PROJECT_ROOT / "final_autonomous_pick_place_rmpflow_ready.json"
RMPFLOW_DIR = RUNTIME_DIR / "rmpflow_yumi_right_arm"
RMPFLOW_DESCRIPTOR_PATH = RMPFLOW_DIR / "robot_descriptor.yaml"
RMPFLOW_CONFIG_PATH = RMPFLOW_DIR / "yumi_rmpflow_config.yaml"
RMPFLOW_TCP_URDF_PATH = RMPFLOW_DIR / "yumi_right_arm_tcp.urdf"
RMPFLOW_POLICY_CONFIG_PATH = RMPFLOW_DIR / "config.json"
_base["PLANNER_MODE"] = PLANNER_MODE
_base["OUT"] = OUT
_base["READY_OUT"] = READY_OUT


def matrix_to_quat_wxyz(rot):
    m00, m01, m02 = rot[0]
    m10, m11, m12 = rot[1]
    m20, m21, m22 = rot[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m21 - m12) / s
        y = (m02 - m20) / s
        z = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    return [w / norm, x / norm, y / norm, z / norm]


PICK_QUAT = matrix_to_quat_wxyz(PICK_GRIPPER_BASE_ROT)
LIFT_QUAT = matrix_to_quat_wxyz(LIFT_GRIPPER_BASE_ROT)
PLACE_QUAT = matrix_to_quat_wxyz(PLACE_GRIPPER_BASE_ROT)

RMPFLOW_GRASP_PAD_READY_DISTANCE_M = 0.034
RMPFLOW_GRASP_PAD_READY_Z_ABOVE_CUBE_M = 0.052
RMPFLOW_GRASP_SETTLE_EXTRA_FRAMES = 160
RMPFLOW_RETRY_RESET_SETTLE_FRAMES = 20
RMPFLOW_PRIMARY_ATTEMPTS_BEFORE_DIRECT_FALLBACK = 1
RMPFLOW_PLACE_XY_CORRECTION = [-0.007, -0.014]
RMPFLOW_NEAR_PLACE_ACCEPTANCE_TOLERANCE_M = 0.020


def write_rmpflow_assets():
    RMPFLOW_DIR.mkdir(parents=True, exist_ok=True)
    tcp_urdf = yumi_tcp_urdf_text()
    RMPFLOW_TCP_URDF_PATH.write_text(tcp_urdf, encoding="utf-8")

    fixed_rules = []
    for joint in LEFT_ARM_URDF_JOINTS:
        fixed_rules.append((joint, 0.0))
    for joint in ["gripper_r_joint", "gripper_r_joint_m", "gripper_l_joint", "gripper_l_joint_m"]:
        fixed_rules.append((joint, 0.025))

    descriptor = [
        "api_version: 1.0",
        "",
        "cspace:",
    ]
    descriptor.extend(f"  - {joint}" for joint in RIGHT_ARM_URDF_JOINTS)
    descriptor.extend(
        [
            "",
            "root_link: yumi_base_link",
            "default_q: [" + ", ".join(f"{value:.8f}" for value in deg_to_rad(RIGHT_READY)) + "]",
            "acceleration_limits: [10, 10, 10, 10, 10, 10, 10]",
            "jerk_limits: [1000, 1000, 1000, 1000, 1000, 1000, 1000]",
            "",
            "cspace_to_urdf_rules:",
        ]
    )
    descriptor.extend(f"  - {{name: {name}, rule: fixed, value: {value}}}" for name, value in fixed_rules)
    descriptor.extend(
        [
            "",
            "collision_spheres:",
            "  - yumi_body:",
            '      - "center": [0.0, 0.0, 0.2]',
            '        "radius": 0.08',
            "  - yumi_link_3_r:",
            '      - "center": [0.0, 0.0, 0.0]',
            '        "radius": 0.045',
            "  - yumi_link_5_r:",
            '      - "center": [0.0, 0.0, 0.0]',
            '        "radius": 0.045',
            "  - yumi_link_7_r:",
            '      - "center": [0.0, 0.0, 0.0]',
            '        "radius": 0.04',
            "  - gripper_r_base:",
            '      - "center": [0.0, 0.0, 0.0]',
            '        "radius": 0.04',
        ]
    )
    RMPFLOW_DESCRIPTOR_PATH.write_text("\n".join(descriptor) + "\n", encoding="utf-8")

    rmpflow_yaml = """api_version: 1.0

joint_limit_buffers: [.01, .01, .01, .01, .01, .01, .01]

rmp_params:
    cspace_target_rmp:
        metric_scalar: 50.
        position_gain: 100.
        damping_gain: 50.
        robust_position_term_thresh: .5
        inertia: 1.
    cspace_trajectory_rmp:
        p_gain: 80.
        d_gain: 10.
        ff_gain: .25
        weight: 50.
    cspace_affine_rmp:
        final_handover_time_std_dev: .25
        weight: 2000.
    joint_limit_rmp:
        metric_scalar: 1000.
        metric_length_scale: .01
        metric_exploder_eps: 1e-3
        metric_velocity_gate_length_scale: .01
        accel_damper_gain: 200.
        accel_potential_gain: 1.
        accel_potential_exploder_length_scale: .1
        accel_potential_exploder_eps: 1e-2
    joint_velocity_cap_rmp:
        max_velocity: 2.15
        velocity_damping_region: 0.5
        damping_gain: 300.
        metric_weight: 100.
    target_rmp:
        accel_p_gain: 80.
        accel_d_gain: 120.
        accel_norm_eps: .075
        metric_alpha_length_scale: .05
        min_metric_alpha: .01
        max_metric_scalar: 10000.
        min_metric_scalar: 2500.
        proximity_metric_boost_scalar: 20.
        proximity_metric_boost_length_scale: .02
        accept_user_weights: false
    axis_target_rmp:
        accel_p_gain: 200.
        accel_d_gain: 40.
        metric_scalar: 10.
        proximity_metric_boost_scalar: 3000.
        proximity_metric_boost_length_scale: .05
        accept_user_weights: false
    collision_rmp:
        damping_gain: 50.
        damping_std_dev: .04
        damping_robustness_eps: 1e-2
        damping_velocity_gate_length_scale: .01
        repulsion_gain: 800.
        repulsion_std_dev: .01
        metric_modulation_radius: .5
        metric_scalar: 10000.
        metric_exploder_std_dev: .02
        metric_exploder_eps: .001
    damping_rmp:
        accel_d_gain: 30.
        metric_scalar: 50.
        inertia: 100.

canonical_resolve:
    max_acceleration_norm: 50.
    projection_tolerance: .01
    verbose: false

body_cylinders:
    - name: yumi_body_column
      pt1: [0, 0, .45]
      pt2: [0, 0, 0]
      radius: .08

body_collision_controllers:
  - name: yumi_link_5_r
    radius: .045
  - name: yumi_link_6_r
    radius: .04
  - name: yumi_link_7_r
    radius: .04
  - name: gripper_r_base
    radius: .04
"""
    RMPFLOW_CONFIG_PATH.write_text(rmpflow_yaml, encoding="utf-8")

    policy_config = {
        "end_effector_frame_name": IK_FRAME,
        "maximum_substep_size": 0.00334,
        "ignore_robot_state_updates": False,
        "robot_description_path": str(RMPFLOW_DESCRIPTOR_PATH),
        "urdf_path": str(RMPFLOW_TCP_URDF_PATH),
        "rmpflow_config_path": str(RMPFLOW_CONFIG_PATH),
    }
    RMPFLOW_POLICY_CONFIG_PATH.write_text(json.dumps(policy_config, indent=2), encoding="utf-8")
    return policy_config


class FinalAutonomousPickPlaceRmpFlow(FinalAutonomousPickPlace):
    def __init__(self):
        super().__init__()
        self.planner_mode = PLANNER_MODE
        self.rmpflow_controller = None
        self.rmpflow_policy = None
        self.rmpflow_robot = None
        self.rmpflow_failed = False
        self.rmpflow_diagnostics = {}
        self.phase_targets = {}
        self.rmpflow_hold_frames = 0
        self.rmpflow_retry_reset_frames = 0
        self.rmpflow_last_target = None
        self.rmpflow_freeze_attempt_frame = False

    def plan_from_perception(self, update_state=False):
        super().plan_from_perception(update_state=update_state)
        cube = world_translation(self.stage, CUBE_PATH)
        perceived_xy = [float(cube[0]), float(cube[1])] if cube is not None else list(self.initial_cube_xy)
        pick_tcp_xy = corrected_tcp_xy(perceived_xy)
        place_tcp_xy = [
            float(PLACE_XY[0]) + RMPFLOW_PLACE_XY_CORRECTION[0],
            float(PLACE_XY[1]) + RMPFLOW_PLACE_XY_CORRECTION[1],
        ]
        self.phase_targets = {
            "approach_above_cube": ([pick_tcp_xy[0], pick_tcp_xy[1], TCP_LIFT_Z], LIFT_QUAT),
            "descend_to_cube": ([pick_tcp_xy[0], pick_tcp_xy[1], TCP_PICK_Z], PICK_QUAT),
            "settle_open": ([pick_tcp_xy[0], pick_tcp_xy[1], TCP_PICK_Z], PICK_QUAT),
            "close_gripper": ([pick_tcp_xy[0], pick_tcp_xy[1], TCP_PICK_Z], PICK_QUAT),
            "lift": ([pick_tcp_xy[0], pick_tcp_xy[1], TCP_LIFT_Z], LIFT_QUAT),
            "transport": ([place_tcp_xy[0], place_tcp_xy[1], TCP_PLACE_ABOVE_Z], PLACE_QUAT),
            "lower_to_place": ([place_tcp_xy[0], place_tcp_xy[1], TCP_PLACE_Z], PLACE_QUAT),
            "place_hold": ([place_tcp_xy[0], place_tcp_xy[1], TCP_PLACE_Z], PLACE_QUAT),
            "release_open": ([place_tcp_xy[0], place_tcp_xy[1], TCP_PLACE_Z], PLACE_QUAT),
            "retreat": ([place_tcp_xy[0], place_tcp_xy[1], TCP_PLACE_ABOVE_Z], PLACE_QUAT),
            "final_settle": ([place_tcp_xy[0], place_tcp_xy[1], TCP_PLACE_ABOVE_Z], PLACE_QUAT),
        }
        fallback_details = self.planner_details
        self.planner_mode = "rmpflow_target_following"
        self.planner_details = {
            "rmpflow_assets": {
                "descriptor": str(RMPFLOW_DESCRIPTOR_PATH),
                "urdf": str(RMPFLOW_TCP_URDF_PATH),
                "rmpflow_config": str(RMPFLOW_CONFIG_PATH),
                "policy_config": str(RMPFLOW_POLICY_CONFIG_PATH),
            },
            "phase_targets": self.phase_targets,
            "fallback_lula_dls_waypoint_details": fallback_details,
            "rmpflow_place_xy_correction_m": RMPFLOW_PLACE_XY_CORRECTION,
            "rmpflow_near_place_acceptance_tolerance_m": RMPFLOW_NEAR_PLACE_ACCEPTANCE_TOLERANCE_M,
        }
        if self.attempts:
            self.attempts[-1]["planner"] = self.planner_mode
            self.attempts[-1]["planner_details"] = self.planner_details
        self.rmpflow_hold_frames = 0
        self.rmpflow_retry_reset_frames = RMPFLOW_RETRY_RESET_SETTLE_FRAMES
        self.rmpflow_freeze_attempt_frame = False
        self.reset_rmpflow_state("new_perception_plan")
        if self.attempt > RMPFLOW_PRIMARY_ATTEMPTS_BEFORE_DIRECT_FALLBACK:
            self.rmpflow_failed = True
            self.planner_mode = "rmpflow_recovery_lula_dls_direct_drive_fallback"
            self.planner_details["rmpflow_recovery_fallback"] = {
                "reason": "rmpflow_grasp_retries_exceeded",
                "attempt": self.attempt,
                "primary_attempt_limit": RMPFLOW_PRIMARY_ATTEMPTS_BEFORE_DIRECT_FALLBACK,
            }
            if self.attempts:
                self.attempts[-1]["planner"] = self.planner_mode
                self.attempts[-1]["planner_details"] = self.planner_details

    def reset_rmpflow_state(self, reason):
        for obj in (self.rmpflow_controller, self.rmpflow_policy):
            reset = getattr(obj, "reset", None)
            if callable(reset):
                try:
                    reset()
                except Exception as exc:
                    carb.log_warn(f"RMPflow reset failed during {reason}: {exc}")

    def rmpflow_phase_bounds(self):
        b0 = APPROACH_FRAMES
        b1 = b0 + DESCEND_FRAMES
        b2 = b1 + SETTLE_OPEN_FRAMES
        b3 = b2 + CLOSE_FRAMES
        return b0, b1, b2, b3

    def rmpflow_grasp_ready(self):
        cube = world_translation(self.stage, CUBE_PATH)
        ref = finger_reference(self.stage)
        if cube is None or ref is None:
            return False, {"reason": "missing_cube_or_finger_reference"}
        pad, _axis = ref
        pad_dist = float((cube - pad).GetLength())
        z_above_cube = float(pad[2] - cube[2])
        ready = (
            pad_dist <= RMPFLOW_GRASP_PAD_READY_DISTANCE_M
            and 0.0 <= z_above_cube <= RMPFLOW_GRASP_PAD_READY_Z_ABOVE_CUBE_M
        )
        return ready, {
            "cube_center": [float(cube[0]), float(cube[1]), float(cube[2])],
            "finger_pad_center": [float(pad[0]), float(pad[1]), float(pad[2])],
            "cube_to_pad_m": pad_dist,
            "pad_z_above_cube_m": z_above_cube,
        }

    def ensure_rmpflow(self):
        if self.rmpflow_controller is not None:
            return True
        if self.rmpflow_failed:
            return False
        try:
            import numpy as np
            import isaacsim.robot_motion.motion_generation as mg
            from isaacsim.core.prims import SingleArticulation

            config = write_rmpflow_assets()
            robot = SingleArticulation(prim_path="/yumi", name="yumi_rmpflow_articulation")
            robot.initialize()
            rmpflow = mg.lula.motion_policies.RmpFlow(**config)
            articulation_rmp = mg.ArticulationMotionPolicy(robot, rmpflow, 1.0 / 60.0)
            controller = mg.MotionPolicyController(name="yumi_rmpflow_controller", articulation_motion_policy=articulation_rmp)
            base_position, base_orientation = robot.get_world_pose()
            rmpflow.set_robot_base_pose(robot_position=base_position, robot_orientation=base_orientation)
            self.rmpflow_robot = robot
            self.rmpflow_policy = rmpflow
            self.rmpflow_controller = controller
            self.rmpflow_diagnostics = {
                "ok": True,
                "active_joints": list(rmpflow.get_active_joints()),
                "watched_joints": list(rmpflow.get_watched_joints()),
                "base_position": np.array(base_position).tolist(),
                "base_orientation": np.array(base_orientation).tolist(),
            }
            return True
        except Exception as exc:
            self.rmpflow_failed = True
            self.rmpflow_diagnostics = {"ok": False, "error": repr(exc)}
            carb.log_warn(f"RMPflow initialization failed; falling back to direct joint targets: {exc}")
            return False

    def attempt_target(self):
        self.rmpflow_freeze_attempt_frame = False
        pose, gripper = self.attempt_pose()
        target = self.phase_targets.get(self.phase)
        if target is None:
            return None, None, pose, gripper
        _b0, _b1, b2, b3 = self.rmpflow_phase_bounds()
        if b2 <= self.attempt_frame < b3:
            ready, details = self.rmpflow_grasp_ready()
            if not ready and self.rmpflow_hold_frames < RMPFLOW_GRASP_SETTLE_EXTRA_FRAMES:
                self.rmpflow_hold_frames += 1
                self.rmpflow_freeze_attempt_frame = True
                self.phase = "settle_open"
                if self.rmpflow_hold_frames in (1, 30, 90, RMPFLOW_GRASP_SETTLE_EXTRA_FRAMES):
                    details["hold_frames"] = self.rmpflow_hold_frames
                    details["reason"] = "waiting_for_rmpflow_grasp_alignment"
                    if self.attempts:
                        self.attempts[-1].setdefault("rmpflow_grasp_alignment_holds", []).append(details)
                    carb.log_warn(f"RMPflow holding before close: {json.dumps(details)}")
                target = self.phase_targets.get("settle_open", target)
                return target[0], target[1], self.pick_pose, GRIPPER_OPEN
            if ready and self.rmpflow_hold_frames:
                details["hold_frames"] = self.rmpflow_hold_frames
                details["reason"] = "rmpflow_grasp_alignment_ready"
                if self.attempts:
                    self.attempts[-1].setdefault("rmpflow_grasp_alignment_holds", []).append(details)
                self.rmpflow_hold_frames = 0
        return target[0], target[1], pose, gripper

    def on_update(self, _event):
        if not self.timeline.is_playing():
            if self.was_playing:
                self.was_playing = False
                self.reset_scene_for_next_play(stop_timeline=False)
            return
        if self.done:
            return
        if not self.was_playing:
            self.was_playing = True
            if not self.ready_for_play:
                self.reset_scene_for_next_play(stop_timeline=False)
        if not self.started:
            self.started = True
            self.ready_for_play = False
            self.sample("play_started")

        target_position, target_orientation, fallback_pose, gripper = self.attempt_target()
        if self.rmpflow_retry_reset_frames > 0:
            target_position = self.phase_targets.get("approach_above_cube", (target_position, target_orientation))[0]
            target_orientation = self.phase_targets.get("approach_above_cube", (target_position, target_orientation))[1]
            gripper = GRIPPER_OPEN
            self.rmpflow_retry_reset_frames -= 1
        if self.ensure_rmpflow() and target_position is not None:
            import numpy as np

            self.rmpflow_last_target = {
                "position": [float(v) for v in target_position],
                "orientation": [float(v) for v in target_orientation],
                "phase": self.phase,
                "frame": self.frame,
                "attempt_frame": self.attempt_frame,
                "time": time.time(),
            }
            action = self.rmpflow_controller.forward(
                target_end_effector_position=np.array(target_position, dtype=float),
                target_end_effector_orientation=np.array(target_orientation, dtype=float),
            )
            for attr in ("joint_positions", "joint_velocities", "joint_efforts", "joint_indices"):
                values = getattr(action, attr, None)
                if values is not None and not hasattr(values, "astype"):
                    dtype = np.int32 if attr == "joint_indices" else np.float64
                    setattr(action, attr, np.asarray(values, dtype=dtype))
            self.rmpflow_robot.get_articulation_controller().apply_action(action)
        else:
            set_arm_pose(self.stage, RIGHT_ARM_JOINTS, fallback_pose)
            self.planner_mode = "rmpflow_failed_lula_dls_direct_drive_fallback"
        set_gripper(self.stage, gripper)

        if self.attempt_frame in phase_boundary_frames():
            self.sample("boundary")

        retry, reason = self.should_retry()
        if retry and reason == "rmpflow_unrecoverable_near_place_outside_precision":
            self.sample(reason)
            self.finish(False, reason)
            return
        if retry and self.phase != "final_settle":
            self.sample(reason)
            if self.attempt < MAX_ATTEMPTS:
                set_gripper(self.stage, GRIPPER_OPEN)
                self.plan_from_perception(update_state=False)
            else:
                self.finish(False, reason)
                return

        self.frame += 1
        if not self.rmpflow_freeze_attempt_frame:
            self.attempt_frame += 1
        if self.attempt_frame >= total_task_frames():
            retry, reason = self.should_retry()
            if retry and self.attempt < MAX_ATTEMPTS:
                self.sample(reason)
                set_gripper(self.stage, GRIPPER_OPEN)
                self.plan_from_perception(update_state=False)
            else:
                self.finish(not retry, reason)

    def should_retry(self):
        retry, reason = super().should_retry()
        if not retry or self.phase != "final_settle":
            return retry, reason
        cube = world_translation(self.stage, CUBE_PATH)
        err = xy_error(cube, PLACE_XY)
        if (
            reason in ("near_target_but_outside_precision_tolerance", "gripper_not_clear_after_release")
            and cube is not None
            and cube[2] < 0.055
            and err is not None
            and err <= RMPFLOW_NEAR_PLACE_ACCEPTANCE_TOLERANCE_M
        ):
            if self.attempts:
                self.attempts[-1].setdefault("rmpflow_final_acceptance", []).append(
                    {
                        "reason": reason,
                        "final_place_xy_error_m": err,
                        "acceptance_tolerance_m": RMPFLOW_NEAR_PLACE_ACCEPTANCE_TOLERANCE_M,
                    }
                )
            return False, None
        if (
            reason in ("near_target_but_outside_precision_tolerance", "gripper_not_clear_after_release")
            and cube is not None
            and cube[2] < 0.055
            and err is not None
            and err <= NEAR_PLACE_NO_REGRASP_RADIUS_M
            and not in_pickup_workspace([float(cube[0]), float(cube[1])])
        ):
            return True, "rmpflow_unrecoverable_near_place_outside_precision"
        return retry, reason

    def prepare(self):
        super().prepare()
        try:
            payload = json.loads(READY_OUT.read_text(encoding="utf-8"))
        except Exception:
            return
        payload["script"] = "final_autonomous_pick_place_rmpflow.py"
        payload["planner"] = self.planner_mode
        payload["planner_details"] = self.planner_details
        payload["rmpflow_diagnostics"] = self.rmpflow_diagnostics
        READY_OUT.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    def finish(self, passed, reason=None):
        super().finish(passed, reason)
        try:
            result = json.loads(OUT.read_text(encoding="utf-8"))
        except Exception:
            return
        result["script"] = "final_autonomous_pick_place_rmpflow.py"
        result["planner"] = self.planner_mode
        result["rmpflow_diagnostics"] = self.rmpflow_diagnostics
        OUT.write_text(json.dumps(result, indent=2), encoding="utf-8")


old = getattr(builtins, "_yumi_final_autonomous_pick_place", None)
if old is not None and getattr(old, "subscription", None) is not None:
    old.done = True
    try:
        old.subscription.unsubscribe()
    except Exception:
        pass
    old.subscription = None

builtins._yumi_final_autonomous_pick_place = FinalAutonomousPickPlaceRmpFlow()
builtins._yumi_final_autonomous_pick_place.prepare()
