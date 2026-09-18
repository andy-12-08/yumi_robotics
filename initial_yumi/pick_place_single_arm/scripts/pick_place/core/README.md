# Pick-and-place core

This package contains simulator-independent models and algorithms used by the
pick-and-place application. It has no Isaac Sim, USD, PhysX, or YuMi imports.

Core modules:

- `task_sequence.py`: deterministic pick/place state and minimum-jerk timing.
- `safety.py`: command validation and fail-closed cell interlocks.
- `perception.py`, `camera_perception.py`: observation models and RGB-D boundary.
- `control.py`: technology-neutral robot command models.
- `planning.py`, `dynamics.py`, `link_collision.py`: trajectory preflight checks.
- `calibration.py`: coordinate-frame transformations.
- `supervisor.py`: bounded task lifecycle and fault records.

Isaac-specific implementations live in `../isaac/`. Connector tooling lives in
`../../connector/`.

Application entry points are:

```text
../../run_pick_place.py
```

The software safety checks are application-level safeguards. They do not
replace a safety-rated robot controller, PLC, guarding, E-stop validation, or
a documented cell risk assessment.
