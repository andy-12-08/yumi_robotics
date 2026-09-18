# YuMi single-active-arm pick and place

Perception-driven, collision-checked pick-and-place for the ABB YuMi in NVIDIA
Isaac Sim. Each cycle samples a cube position from empirically qualified pickup
regions, selects either the left or right arm, keeps the opposite arm parked and
collision-active, moves the cube to a shared placement target, verifies the
physical result, and returns the selected arm to its validated park pose.

The application uses one shared controller implementation with validated,
arm-specific calibration. It does **not** expose separate left/right operating
modes to the user.

## Current validated capability

The measured pickup campaigns use 20 mm sampling and full pick-and-place trials:

| Arm | Qualified pickup cells | Tested failed boundary cells | Frontier remaining |
|---|---:|---:|---:|
| Right | 942 | 172 | 0 |
| Left | 836 | 187 | 0 |

Production sampling uses only the eroded interior of `qualified_cells` in the
authoritative workspace datasets. Tested boundary failures are not selected.
The dispatcher also attempts to keep consecutive samples at least 150 mm apart.

These regions are **empirically qualified pickup task regions**, not the YuMi's
unrestricted geometric workspace. Qualification demonstrates the complete task
under the validated configuration: perception, approach, physical grasp,
transport, placement, verification, recovery, and return to park.

## Key behavior

- Chooses the active arm automatically from a randomly sampled qualified point.
- Uses a dynamically positioned overhead RGB-D camera to observe the cube at the
  sampled location.
- Uses fresh rendered RGB-D frames; USD pose is retained for validation and
  diagnostics rather than replacing perception.
- Solves arm-specific multi-start Lula inverse kinematics.
- Uses cuMotion for free-space trajectory generation.
- Checks joint dynamics, TCP bounds, table clearance, robot links, robot body,
  self-collision, and the parked arm before execution.
- Grasps the simulated cube physically; it does not attach the cube
  kinematically to the gripper.
- Verifies centered grasp, lift, release, final placement, and return to park.
- Retargets perception and retries eligible execution failures up to the
  configured attempt limit.
- Rejects invalid perception, unsafe motion, unreachable poses, and collision
  conditions without forcing a pickup.

The shared placement target is `(0.430, 0.030)` m in the YuMi base frame.

## Repository layout

```text
pick_place_single_arm/
|-- config/
|   `-- yumi_pick_place_config.json       # Authoritative runtime configuration
|-- docs/                                 # Current, historical, and provenance docs
|-- images/
|   `-- workspace_exploration/data/       # Authoritative qualified-region data
|-- scripts/
|   |-- run_pick_place.py                 # Only supported task entry point
|   |-- isaac_connector.py                # Isaac-resident command connector
|   |-- connector/                        # Host CLI, locking, and recovery
|   |-- pick_place/                       # Portable application orchestration
|   |   |-- core/                         # Isaac-independent models and policies
|   |   `-- isaac/                        # Isaac Sim adapters and controller
|   |-- project_paths.py                  # Portable path discovery and validation
|   `-- atomic_json.py                    # Atomic runtime-file persistence
|-- tests/                                # Host-side regression tests
|-- .runtime/                             # Generated state and diagnostics
`-- README.md
```

The Stage 4 USD, URDF, meshes, and related robot assets are deliberately retained
in the sibling `initial_yumi/yumi/` tree. The primary scene is:

```text
initial_yumi/yumi/yumi_description/urdf/yumi_pick_up_place_stage4_flattened.usd
```

Do not relocate or prune that asset tree without auditing the paths used by the
USD, Lula, cuMotion, URDF, and mesh resources.

## Requirements

- NVIDIA Isaac Sim with the Stage 4 YuMi USD open.
- Isaac extensions used by this project, including camera sensors, Lula motion
  generation, and cuMotion.
- Python dependencies available to the relevant interpreter:
  - Pydantic 2
  - NumPy
  - Pillow
- A terminal process and Isaac Sim process that can access the same project
  directory and `.runtime/connector` files.

The host-side CLI runs in a normal terminal. Isaac-dependent control code runs
inside Isaac Sim's Python interpreter through the connector.

## Quick start

### 1. Open the validated scene

Open this USD in Isaac Sim:

```text
initial_yumi/yumi/yumi_description/urdf/yumi_pick_up_place_stage4_flattened.usd
```

Wait for the stage to finish loading before starting the connector.

### 2. Start the connector in Isaac Sim

Open `scripts/isaac_connector.py` in the Isaac Sim Script Editor and run the
file. When Isaac executes the actual file, the project root is discovered from
its location and no machine-specific path is needed.

If the Script Editor executes through a temporary wrapper and cannot identify
the file location, run this bootstrap snippet in the Script Editor, replacing
the placeholder with the path to your clone:

```python
import os
from pathlib import Path

os.environ["YUMI_PICK_PLACE_ROOT"] = r"<path-to-clone>\initial_yumi\pick_place_single_arm"
root = Path(os.environ["YUMI_PICK_PLACE_ROOT"])
connector = root / "scripts" / "isaac_connector.py"
exec(
    compile(connector.read_text(encoding="utf-8"), str(connector), "exec"),
    {"__file__": str(connector), "__name__": "__main__"},
)
```

`YUMI_PICK_PLACE_ROOT` is an optional process-local override. It is not written
to configuration or source control.

Do not reload the connector while a control cycle is running. Wait for the arm
to return to park and the active run to reach a terminal state first.

### 3. Check connector health from a terminal

From `pick_place_single_arm`:

```powershell
python scripts\connector\client.py status
```

To inspect a short summary of the open USD stage:

```powershell
python scripts\connector\client.py brief
```

Use `--verbose` only when the complete connector response and stage summary are
needed:

```powershell
python scripts\connector\client.py brief --verbose
```

### 4. Submit one automatic cycle

```powershell
python scripts\connector\client.py run_file --script scripts/run_pick_place.py
```

The normal response is intentionally concise:

```json
{
  "ok": true,
  "message": "Production cycle submitted",
  "script": "<resolved-project-path>/scripts/run_pick_place.py",
  "arm": "right",
  "initial_cube_xy_m": [0.38, -0.365]
}
```

This response means that Isaac Sim accepted and scheduled the asynchronous
cycle. It does **not** mean that the physical pick-and-place has already passed.
Watch the Isaac UI and inspect the active-run/result files described below for
terminal success or failure.

There are no supported `--mode`, `--cube-x`, or `--cube-y` task arguments. The
application owns random interior sampling and arm selection so ordinary runs
cannot bypass the qualified workspace.

### Running from the repository parent

Project discovery normally works from any directory because it starts from the
client file. From the `yumi` repository root, the equivalent command is:

```powershell
python initial_yumi\pick_place_single_arm\scripts\connector\client.py run_file --script scripts/run_pick_place.py
```

`--project-root` is available for unusual layouts, but should not be necessary:

```powershell
python scripts\connector\client.py run_file --project-root . --script scripts/run_pick_place.py
```

## Connector architecture

The connector is a small file-backed request/response adapter between two Python
processes; it is neither a network API nor a publisher/subscriber transport.

1. The terminal client validates the project and submitted script.
2. It takes an exclusive command lock and atomically writes a uniquely
   identified JSON command.
3. The connector running in Isaac Sim observes the command from Kit's update
   loop.
4. Isaac validates that the requested Python file remains inside the project,
   executes it with connector arguments, and atomically writes a correlated
   response.
5. The client waits for that response while checking the Isaac heartbeat and
   main-loop freshness.

The connector prevents stale commands from being replayed after reload, rejects
scripts outside the application root, reloads project modules at the control
boundary, and refuses connector reload while an active cycle is running.

Default transport files live under `.runtime/connector/`:

```text
isaac_connector_status.json
isaac_connector_command.json
isaac_connector_response.json
.isaac_connector_command.lock
```

`ISAAC_CONNECTOR_DIR` can override this directory when both processes use the
same override. The default is recommended.

## Runtime sequence

One accepted cycle performs the following high-level sequence:

1. Validate configuration, qualified datasets, and required robot assets.
2. Sample a boundary-cleared qualified point sufficiently separated from the
   preceding accepted sample when possible.
3. Determine which arm can service the point and select between both eligible
   arms when workspaces overlap.
4. Stop stale control, restore the known arm states, and keep the inactive arm
   parked and collision-active.
5. Recreate the cube, placement marker, contact material, and overhead camera.
6. Advance rendering, acquire fresh RGB-D frames, segment the blue cube, and
   estimate its pose.
7. Validate freshness, pixel support, camera association, workspace membership,
   and observation stability.
8. Solve sequential IK for approach, contact, lift, transport, place, retreat,
   and park poses.
9. Validate TCP, dynamics, table, link, body, self-collision, and parked-arm
   clearances before movement.
10. Execute the approach, descend around the cube, close the fingers, verify
    grasp geometry, lift, transport, place, release, and verify final position.
11. On retry-eligible failures, retarget the camera to the cube's latest
    expected region, wait for fresh frames, and replan within the configured
    maximum attempt count.
12. Return the active arm to its calibrated fixed park pose and publish terminal
    status and evidence.

## Workspace sampling and arm selection

The authoritative datasets are:

```text
images/workspace_exploration/data/right_arm_pickup_zone_exploration.json
images/workspace_exploration/data/left_arm_pickup_zone_exploration.json
```

`scripts/pick_place/workspace.py` validates these datasets with Pydantic and
derives the eligible production points. A point must:

- be marked as a qualified cell for at least one arm;
- remain inside the configured 20 mm boundary clearance after erosion;
- satisfy the configured workspace tolerance;
- not be a tested failed-boundary point; and
- be separated from the preceding accepted sample by the configured distance
  when the available candidate set permits it.

The chosen point determines the eligible arm. In overlap regions, the dispatcher
uses its arm-selection policy rather than exposing a user-selected arm mode.
The most recently accepted sample is stored in
`.runtime/dispatcher_history.json`.

## Perception and recovery

For each run, the shared RGB-D camera is positioned relative to the sampled cube
region using the selected arm's validated camera profile. The current camera
offset is 80 mm above the expected cube position. Freshness tracking prevents a
previous run's rendered frame from being treated as the current observation.

The perception pipeline:

- captures RGB and depth from the active camera;
- segments the configured blue cube;
- rejects insufficient pixel support;
- estimates a robust object center from segmented geometry;
- transforms the observation into the robot/world frame;
- validates camera association and workspace membership; and
- stabilizes repeated observations before task planning.

If a retry-eligible grasp or execution failure occurs, recovery repositions the
camera above the latest known/expected cube region, waits for newly rendered
frames, observes again, and replans. Stale result and fixed-name diagnostic files
are cleared at the start of each run.

## Motion planning, grasping, and safety checks

The shared controller uses arm-specific calibrated profiles for joint names,
park pose, gripper orientation, approach timing, placement seeds, and TCP
correction. The two arms therefore share logic without incorrectly sharing
calibration values.

Before execution, the application checks:

- joint position steps and gripper limits;
- velocity, acceleration, and jerk;
- Lula IK feasibility and continuity;
- TCP workspace and minimum height;
- robot link/table clearance;
- link/obstacle and robot-body clearance;
- robot self-collision;
- active-arm/parked-arm clearance; and
- cuMotion free-space trajectory validity.

The fingers close through physics and the grasp monitor checks cube-to-pad
distance and left/right finger balance. A successful lift must also raise the
cube above the configured minimum height. Placement succeeds only when the
released cube is within the configured tolerance of the shared target.

These checks are simulation/application safeguards, not safety-rated controls.
They do not replace certified robot control, guarding, a PLC, or an emergency
stop on physical equipment.

## Configuration

`config/yumi_pick_place_config.json` is the single authoritative runtime
configuration. It is loaded into immutable Pydantic models with unknown fields
forbidden and numerical constraints validated.

The `shared` section owns:

- placement target and dispatcher behavior;
- cube and gripper physics;
- task timing and control period;
- verification and retry thresholds;
- IK, dynamics, and safety limits;
- collision sampling and clearance;
- perception stabilization;
- camera clipping and startup recovery; and
- adaptive grasp-search limits.

The `arms.right` and `arms.left` sections separately own:

- qualified workspace dataset;
- overhead-camera position and calibration;
- validated initial/anchor position;
- fixed park pose;
- approach and descent timing;
- minimum vertical clearance;
- placement TCP correction;
- validated placement seeds;
- grasp orientation; and
- upper-field perception threshold.

Repository-owned paths in configuration must be project-relative. Absolute
paths and parent traversal (`..`) are rejected. Do not change calibrated values
without rerunning appropriate arm-level validation.

## Runtime state, results, and diagnostics

`.runtime/` contains generated control state and may be recreated. Important
files include:

| Path | Purpose |
|---|---|
| `.runtime/active_production_run.json` | Authoritative submitted/completed/failed state for the current or latest run |
| `.runtime/dispatcher_history.json` | Previous accepted random sample used for separation |
| `.runtime/connector/` | Connector heartbeat, command, response, and lock files |
| `.runtime/results/final_autonomous_pick_place_<arm>_ready.json` | Controller readiness evidence |
| `.runtime/results/final_autonomous_pick_place_<arm>_result.json` | Latest detailed arm result |
| `.runtime/results/<run-id>_rgbd_diagnostics.json` | Run-specific RGB-D evidence |
| `.runtime/rgbd_estimator_diagnostics.json` | Latest fixed-name perception diagnostics |

The active-run file reaches one of these terminal states:

- `completed`: the task passed and the selected arm returned to park;
- `failed`: the task or parking operation failed, with a diagnostic reason.

The result files contain more detailed planning, perception, safety, grasp,
placement, retry, and cuMotion evidence. Runtime files are not authoritative
source data and should not be committed as configuration or qualification
results.

## Architecture

### Host and application layer: `scripts/pick_place/`

- `configuration.py` — immutable Pydantic configuration and resource validation.
- `arm_profile.py` — validated arm-specific calibration exposed to shared code.
- `workspace.py` — dataset loading, erosion, sampling, and arm eligibility.
- `dispatch.py` — separated random sampling and automatic arm dispatch.
- `launch.py` — asynchronous run lifecycle and guaranteed return-to-park path.
- `runtime_state.py` — validated singleton state for Isaac's persistent process.
- `policies.py` — construction of typed safety, dynamics, perception, collision,
  supervisor, and verification policies.
- `verification.py` — physical task acceptance and retry classification.
- `reporting.py` — structured terminal evidence.
- `controller.py` — backend loading and shared controller construction.

### Reusable policy layer: `scripts/pick_place/core/`

This package contains Isaac-independent Pydantic models and algorithms for
commands, interpolation, task sequencing, calibration transforms, observation
validation, supervision, trajectory dynamics, TCP preflight, and spherical-link
collision validation. It is the most portable part of the project.

### Isaac adapter layer: `scripts/pick_place/isaac/`

- `scene.py` and `usd.py` — USD scene and attribute operations.
- `camera.py`, `rgbd.py`, and `render_freshness.py` — camera lifecycle,
  segmentation, pose estimation, and fresh-frame tracking.
- `perception.py` and `usd_perception.py` — calibrated perception composition.
- `ik.py` — cached multi-start Lula IK.
- `cumotion.py` and `cumotion_controller.py` — cuMotion planning and execution.
- `collision.py` and `yumi_geometry.py` — live link geometry and preflight checks.
- `grasp.py` — physical finger/cube geometry measurement.
- `task_planning.py` — validated task-plan composition.
- `recovery.py` — fresh-frame perception recovery.
- `control.py`, `execution.py`, and `lifecycle.py` — drive commands, phase
  execution, callbacks, and cleanup.
- `controller_factory.py` — dependency construction from validated config.
- `controller.py` — shared Isaac controller orchestration.

Dependencies flow from the Isaac adapter layer toward reusable application and
core policies. Arm behavior differs through data profiles, not duplicated
controller source files.

## Tests

Run the host-compatible regression suite from `pick_place_single_arm`:

```powershell
python -m unittest discover -s tests
```

Compile all project Python files:

```powershell
python -m compileall -q scripts tests
```

The current suite contains 23 tests covering configuration/resources, calibrated
arm asymmetry, qualified sampling, arm selection, connector formatting, atomic
JSON, observation validation, TCP and link collision checks, render freshness,
retry classification, supervisor transitions, lifecycle cleanup, reporting, and
docstring quality.

Host tests do not replace Isaac UI regression. After changes to scene handling,
camera/perception, IK, planning, collision, control, grasping, lifecycle, or arm
configuration, run at least one successful left-arm and one successful right-arm
cycle in Isaac Sim and confirm both return to park.

## Troubleshooting

### The terminal says `ok: true`, but the arm does not move

`ok: true` confirms command handling and task submission only. Check:

1. Isaac's timeline and UI are responsive.
2. The Stage 4 USD is the open stage.
3. `.runtime/active_production_run.json` for `completed`, `failed`, and `reason`.
4. The Isaac console for a planning, perception, collision, or lifecycle error.
5. The latest `.runtime/results/` and RGB-D diagnostic files.

Do not immediately submit repeated runs while the existing control cycle is
active.

### Connector status is unavailable

Run `scripts/isaac_connector.py` in the Isaac Script Editor. Confirm the
terminal and Isaac session resolve the same application root and connector
directory.

### Isaac's main loop is reported as stalled

Bring Isaac Sim to the foreground and confirm it is not blocked by a modal
dialog, stage loading, a paused update loop, or a long Script Editor operation.
The client distinguishes a stale update callback from an ordinary response
timeout.

### `Cannot reload the connector while a control cycle is running`

The connector intentionally protects the active controller. Wait until the
cycle completes or fails and the arm returns to park before rerunning the
connector script.

### RGB-D reports zero valid pixels

Inspect the run-specific RGB-D JSON/PNG evidence and verify that the cube is
visible, blue, within the expected qualified region, and associated with the
current camera generation. The recovery path should retarget the overhead
camera and acquire fresh frames; repeated failure indicates a scene, rendering,
material, or camera-lifecycle problem rather than permission to bypass
perception.

### A qualified point is rejected by collision preflight

The datasets qualify the complete task under their validated scene and
calibration. A rejection can indicate configuration drift, a changed park pose,
scene geometry changes, stale backend state, or planning variability. Preserve
the rejection evidence and align production scene/collision assumptions with
the qualification baseline; do not simply disable the safety check.

### A grasp or placement fails

The controller retries only failures classified as recoverable. Consult the
result's grasp geometry, observed cube pose, planned TCP targets, attempt count,
and placement error. Boundary or unsafe conditions should remain terminal
failures rather than being forced through alternative extreme poses.

## Media and documentation

- `images/yumi_dual_arm_qualified_pick_place.mp4` — eight diverse qualified
  demonstrations, with four runs per arm in mixed order.
- `images/yumi_dual_arm_qualified_pick_place.gif` — presentation-friendly GIF
  of the same demonstration.
- `images/workspace_exploration/` — publication and presentation workspace
  figures plus authoritative data.
- `docs/PRODUCTION_SYSTEM.md` — concise production-system manual.
- `docs/stage_history/` — Stage 1–4 construction history; not a current runbook.
- `docs/archive/` — superseded notes and manuals that may contain obsolete
  paths, APIs, or values.
- `docs/provenance/` — retained calibration provenance; runtime values remain
  controlled by the authoritative configuration.

## Development rules

- Keep `scripts/run_pick_place.py` as the single user-facing task entry point.
- Keep arm differences in validated configuration and `ArmProfile`, not copied
  controllers.
- Keep Isaac-independent logic in `pick_place/core` and Isaac APIs in
  `pick_place/isaac`.
- Use Pydantic models for cohesive configuration, requests, state, and reports.
- Preserve project-relative paths and project-boundary validation.
- Write transient commands, status, generated planner assets, and diagnostics
  only under `.runtime/`.
- Do not treat archived documents or generated result files as runtime truth.
- Run host tests and explicit left/right Isaac UI regressions after behavioral
  changes.

## Scope and limitations

This application is calibrated for the preserved YuMi Stage 4 simulation, the
35 mm blue cube, the current table/robot geometry, the measured pickup datasets,
and the shared placement target. It is not a general-purpose motion-planning
package or a physical-robot safety system. Changing the robot asset, cube,
camera, table, collision geometry, target, park poses, gripper physics, or
planning limits can invalidate the measured task regions and requires renewed
validation.
