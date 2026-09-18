# Workspace exploration figure sets

These figures summarize the completed 20 mm, one-trial-per-point YuMi pickup-and-place exploration.

## PPMD presentation

- `01_dual_arm_capability_map.png`: primary slide figure. Filled regions separate right-only, left-only, and dual-arm capability; the compact legend lists only those three capability regions.
- `02_separate_arm_validation_maps.png`: supporting slide with the measured points shown separately for each arm.

## Research paper publication

- `fig_01_task_qualified_workspace`: main capability figure. PNG is provided for review and PDF for vector-quality typesetting.
- `fig_02_boundary_failure_mechanisms`: arm-separated failure classification figure.
- `fig_s1_pointwise_validation`: exact 20 mm samples and outcomes, intended as validation or supplementary material.

The two arms were sampled on 20 mm grids with a 10 mm relative y offset. Therefore, the shared region in the capability maps is computed from the tested 20 mm cell footprints, rather than requiring the two arms to have identical sample coordinates. Boundaries remain cell-derived and have not been smoothed into unmeasured contours.

Source datasets:

- `images/workspace_exploration/data/right_arm_pickup_zone_exploration.json`
- `images/workspace_exploration/data/left_arm_pickup_zone_exploration.json`

In both datasets, `grid_step_m = 0.005` is the coordinate-index encoding
resolution used by the integer `qualified_cells` and `failed_cells` values.
The experimental sample spacing is `uniform_sampling_step_m = 0.02` (20 mm).
The stored outcome coordinates, counts, and classifications are the
authoritative experimental record and have not been smoothed or altered.

The original exploration generator was retired after these results were
promoted to production. The authoritative pointwise datasets are retained in
the adjacent `data` directory for publication provenance.
