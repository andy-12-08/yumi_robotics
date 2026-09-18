# Pick-place single-arm dispatcher

This application selects and operates one YuMi arm at a time for autonomous pick-and-place.

## Entry points

- Automatic launcher: `scripts/run_pick_place.py`. It samples the qualified
  workspace and selects the appropriate arm; no mode argument is exposed.

The launcher uses the shared lifecycle in `scripts/pick_place/` and selects an
arm-specific controller backend internally. Runtime configuration is stored in
`config/yumi_pick_place_config.json`.

## Architecture

The production implementation separates host-compatible policy from Isaac-only
adapters:

- `production/configuration.py` validates the portable JSON configuration.
- `production/arm_profile.py` contains immutable arm-specific calibration.
- `production/workspace.py` loads and samples measured pickup regions.
- `production/verification.py` classifies physical task success and recovery.
- `production/reporting.py` builds and persists structured run evidence.
- `production/isaac/scene.py` owns USD scene construction and frame transforms.
- `production/isaac/camera.py` owns RGB-D camera lifecycle and caching.
- `production/isaac/perception.py` constructs and retargets perception pipelines.
- `production/isaac/ik.py` owns Lula assets, caching, and multi-start 6D IK.
- `production/isaac/cumotion.py` owns cuMotion assets and free-space planning.
- `production/isaac/cumotion_controller.py` adapts shared orchestration to cuMotion paths.
- `production/isaac/collision.py` performs TCP, dynamics, link, body, and parked-arm checks.
- `production/isaac/grasp.py` measures physical finger/cube geometry.
- `production/isaac/recovery.py` coordinates fresh-frame recovery perception.
- `production/isaac/task_planning.py` composes validated pick/place task plans.
- `production/isaac/controller.py` sequences the application using those services.

Dependencies point inward from the Isaac adapter layer to reusable configuration,
policy, verification, and reporting modules. Arm-specific values remain in the
validated `ArmProfile`; the controller implementation is shared.

## Start the connector

Open `scripts/isaac_connector.py` as a file in the Isaac Sim Script Editor
and run it after opening the Stage 4 USD. Because the file is executed directly,
the connector discovers the application from its own location; no machine-specific
path is required.

If the Script Editor executes code through a temporary wrapper, set the one
explicit root override for that Isaac session and then load the connector:

```python
import os
from pathlib import Path

os.environ["YUMI_PICK_PLACE_ROOT"] = r"<path-to-clone>/initial_yumi/pick_place_single_arm"
root = Path(os.environ["YUMI_PICK_PLACE_ROOT"])
connector = root / "scripts" / "isaac_connector.py"
exec(compile(connector.read_text(encoding="utf-8"), str(connector), "exec"), {
    "__file__": str(connector),
    "__name__": "__main__",
})
```

The override is only needed to tell an embedded Isaac session where the clone
is located; it is never stored in source control.

Then launch automatic arm selection from a terminal at the repository root.
`--project-root` remains available as an override but is normally unnecessary:

```powershell
python initial_yumi\pick_place_single_arm\scripts\connector\client.py run_file --script scripts/run_pick_place.py
```

All configuration paths are relative to the application root. Absolute paths
and `..` traversal are rejected during validation.

Each production run chooses a random 20 mm sampled point from the selected arm's completed `qualified_cells` dataset under `images/workspace_exploration/data/`. Tested red boundary cells are never selected.

The demonstration media are `images/yumi_dual_arm_qualified_pick_place.mp4`
and `.gif`. They show eight diverse qualified cube positions (four per arm),
not boundary trials.

## Generated files

Transient connector messages, controller results, diagnostics, and generated motion descriptions belong under `.runtime/`. This directory is ignored by Git and can be recreated.

## Assets and documentation

- `../yumi/` is the preserved YuMi source and asset tree. Do not prune it without a separate dependency audit.
- `docs/README.md` indexes current, historical, archived, and provenance documentation.
- `docs/PRODUCTION_SYSTEM.md` is the authoritative production-system manual.
