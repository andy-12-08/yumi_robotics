# YuMi single-active-arm pick and place

Perception-driven pick-and-place for ABB YuMi in NVIDIA Isaac Sim. Each cycle:

1. Samples an interior point from the measured pickup regions.
2. Selects the qualified left or right arm automatically.
3. Detects the cube with a repositioned overhead RGB-D camera.
4. Plans and validates a collision-free pick-and-place trajectory.
5. Verifies the grasp and placement.
6. Returns the active arm to park while the opposite arm remains parked.

The application uses one shared controller with separate validated arm profiles.
The pickup datasets contain 942 qualified right-arm cells and 836 qualified
left-arm cells at 20 mm spacing. Boundary failures are never sampled.

## Architecture

```text
Terminal client
      |
      v
Isaac file connector
      |
      v
Pick-place application
      |
      +-- manipulation/       Reusable robot-independent contracts
      +-- pick_place/core/    Simulator-independent policies and validation
      +-- pick_place/isaac/   Isaac, USD, RGB-D, IK and cuMotion adapters
      +-- arm profiles        YuMi calibration, geometry and park poses
```

Important paths:

```text
config/yumi_pick_place_config.json        Validated application configuration
scripts/run_pick_place.py                 Task entry point
scripts/isaac_connector.py                Isaac-resident connector
scripts/connector/client.py               Terminal client
images/workspace_exploration/data/        Qualified pickup datasets
.runtime/                                 Generated status and diagnostics
```

Robot-independent interfaces live in `scripts/manipulation`. Reusable policies
live in `scripts/pick_place/core`. YuMi and Isaac-specific behavior remains in
the application and adapter layers.

## Requirements

- NVIDIA Isaac Sim with camera, Lula and cuMotion support.
- Pydantic 2, NumPy and Pillow.
- The preserved Stage 4 YuMi assets under `initial_yumi/yumi/`.

Open this scene in Isaac Sim:

```text
initial_yumi/yumi/yumi_description/urdf/yumi_pick_up_place_stage4_flattened.usd
```

## Run

### 1. Start the connector in Isaac Sim

Run `scripts/isaac_connector.py` from the Isaac Sim Script Editor.

If the Script Editor cannot resolve the file location, run:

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

Do not reload the connector while a control cycle is active.

### 2. Check the connector from a terminal

From `pick_place_single_arm`:

```powershell
python scripts\connector\client.py status
```

### 3. Run one automatic cycle

```powershell
python scripts\connector\client.py run_file --script scripts/run_pick_place.py
```

The application chooses the object position and arm. Manual arm selection and
manual cube coordinates are intentionally unsupported because they could bypass
the qualified workspace.

A successful submission resembles:

```json
{
  "ok": true,
  "message": "Control cycle submitted",
  "arm": "right",
  "initial_cube_xy_m": [0.38, -0.365]
}
```

Submission only confirms that Isaac accepted the request. Terminal outcome is
written to:

```text
.runtime/active_control_run.json
```

Success requires both `task_passed: true` and `returned_to_park: true`.

## Configuration and safety

`config/yumi_pick_place_config.json` is the authoritative configuration. It
contains arm calibration, park poses, camera settings, grasp parameters, task
timing, dynamics limits and collision clearances.

Before motion, the controller validates perception, IK, joint dynamics, TCP
bounds, table clearance, robot-body clearance, self-collision and collision with
the parked arm. Recoverable perception or execution failures may be retried;
unsafe or unreachable plans fail closed.

The application is validated for the Stage 4 scene, 35 mm blue cube, measured
pickup datasets and shared placement target at `(0.430, 0.030)` m. Changing the
robot, object, scene, camera, target or collision geometry requires renewed
qualification.

## Tests

Run host-side tests:

```powershell
python -m unittest discover -s tests
```

Compile the source tree:

```powershell
python -m compileall -q scripts tests
```

Changes affecting Isaac, motion, perception or configuration must also be
validated with one successful left-arm and one successful right-arm UI cycle.

## Troubleshooting

- **Submission succeeds but nothing moves:** inspect
  `.runtime/active_control_run.json` and the Isaac console.
- **Connector is unavailable:** rerun `scripts/isaac_connector.py` in Isaac.
- **RGB-D finds zero pixels:** verify the cube is visible and inspect the latest
  RGB-D diagnostics under `.runtime/`.
- **A qualified point fails preflight:** check for scene, calibration, park-pose
  or collision-model drift; do not disable the safety check.
- **A cycle is already running:** wait for its terminal state and return to park
  before submitting another request.
