# Ideal robotic system: incremental implementation

This package is the simulator-independent core being extracted from the
working YuMi autonomous pick-and-place experiment.

All structured data models use Pydantic `BaseModel`; dataclasses are not used.

## Current increment

- `task_sequence.py`: deterministic pick/place task state and set-points.
  Motions use a sampled 60 Hz quintic minimum-jerk timing law.
- `safety.py`: application-level command validation and fault containment.
- `perception.py`: timestamped Pydantic observations and validation policy.
- `isaac_perception.py`: replaceable USD ground-truth perception adapter.
  It also provides an explicitly noisy/latent simulated pose-sensor adapter.
- `control.py`: Pydantic robot-command models.
- `isaac_control.py`: replaceable Isaac/PhysX joint-drive adapter.
- `planning.py`: sampled TCP workspace and table-clearance preflight.
- `dynamics.py`: joint velocity, acceleration, and jerk preflight.
- `calibration.py`: validated rigid transforms and coordinate-frame conversion.
- `supervisor.py`: explicit task lifecycle, execution bounds, and fault records.
- `camera_perception.py`: RGB-D frame and replaceable pose-estimator boundary;
  it has no privileged USD dependency.
- `isaac_rgbd.py`: rendered RGB plus image-plane-depth source and calibrated
  blue-cube pose detector. `validate_isaac_rgbd.py` scores it against USD only
  after estimation; three randomized validations measured 3.28--4.79 mm error.
- `link_collision.py`: sampled per-link sphere geometry, table/obstacle checks,
  and nonadjacent self-collision validation. The Isaac adapter enforces it on
  every planned trajectory.
- `verification.py`: simulator-independent lift/grip outcome verification.
- `workspace_qualification.py`: cell-based qualification from experiment data.
- `baseline.py`: validated source hashes and acceptance-report manifest.
- `abb_control.py`: non-transmitting ABB YuMi dry-run command translator.
- `run_isaac_experiment.py`: Isaac Sim experiment entry point.
- `bridge_client.py`: host-side client for the existing Isaac file bridge.
- `tests/`: host tests that do not require Isaac Sim.

The known-good `../final_autonomous_pick_place.py` remains the Isaac adapter.
It now delegates task sequencing to `task_sequence.py`. This lets each later
increment replace one simulator-specific responsibility without rewriting the
whole experiment at once.

The command guard is intentionally described as application-level safety. It
does not replace a safety-rated robot controller, PLC, guarding, or E-stop.

## Host tests

Run from the `scripts` directory:

```powershell
python -m unittest discover -s ideal_robotic_system\tests -v
```

Create a reproducible manifest only after a passing acceptance report:

```powershell
python -m ideal_robotic_system.baseline --project-root ..
```

Build a 1 mm cell-based workspace qualification report:

```powershell
python -m ideal_robotic_system.workspace_qualification `
  --report ..\ideal_robotic_system_validation.json `
  --output ..\ideal_robotic_system_workspace_qualification.json
```

## Isaac bridge experiment

Load `../isaac_yumi_bridge.py` once in Isaac Sim. Then, from the `scripts`
directory, send the experiment through the bridge:

```powershell
python -m ideal_robotic_system.bridge_client run_file `
  --project-root .. `
  --script ideal_robotic_system\run_isaac_experiment.py
```

After the bridge reports success, press Play in Isaac Sim. The controller
writes `final_autonomous_pick_place_result.json` in the project root.

The timeline can also be started and stopped without UI clicks by sending
`start_timeline.py` or `stop_timeline.py` through the same `run_file` action.

## Validation status and boundaries

The production pickup strip has passed a fresh camera-provenance acceptance
gate: 50 consecutive rendered RGB-D physical-contact pick/place experiments,
with all 50 succeeding on their first attempt. Final XY placement error was
5.71--8.89 mm. Every accepted experiment records an
`rgbd_pose_estimator+calibrated` source; the validator rejects missing camera
provenance and camera startup errors. One bridge/render timeout was treated as
an infrastructure restart and did not count as a physical experiment. The
validator checkpoints every accepted result and can resume a campaign.

The contact model uses a 40 g cube with box inertia, 0.5 mm contact offset,
bounded 1.2/1.0 static/dynamic friction, symmetric fully closed fingers, and a
40 N per-drive force cap. These replace the earlier 0.5 g, extreme-friction,
4 mm-offset model that amplified lateral impulses and made grasp outcomes
stochastic. Wider-grid stress results (30/33) remain characterization data and
are not part of the qualified production pickup strip.

Rendered RGB-D detection and enforced link-sphere collision checks are now
implemented. The final controller warms the camera after Play, plans from a
rendered RGB plus image-plane-depth observation, and captures another RGB-D
observation for recovery attempts. The chromatic detector is configurable and
live trials passed blue, red, and green objects. The robustness matrix also
passed a 70 g payload, reduced friction, and a qualified-strip edge; a deliberate
low-contrast target failed closed before motion. USD cube transforms are
retained only for simulation outcome scoring, frame derivation, and physical
grip/place verification.

World-to-base calibration is derived from the live `/yumi` transform instead
of assuming an identity transform. This is valid simulation frame calibration,
not a substitute for physical camera/robot hand-eye calibration and metrology.

The application includes simulated emergency-stop, guard, protective-stop,
motor-state, and operating-mode gates plus a fail-closed ABB RWS/EGM
commissioning contract. These are testable software boundaries only. They are
not safety-rated functions and do not certify an ABB cell. A physical rollout
still requires the exact RobotWare generation and options, RWS authentication,
EGM/RAPID configuration, controller and mechanism mapping, measured tool/work
objects, safety PLC/robot safety configuration, guarding and E-stop validation,
a documented risk assessment, and supervised low-speed commissioning.

Expanded-workspace characterization obtained 10/10 passes across five cells
before an infrastructure timeout. Those cells have only two trials each and do
not meet the minimum per-cell qualification threshold, so the production pickup
strip remains intentionally narrow.
`AbbDryRunController` cannot connect by design. Physical commissioning requires ABB RobotWare/EGM details,
safety-rated guarding, an E-stop, validated frames/tool data, and supervised
low-speed trials.
