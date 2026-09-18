# Calibration provenance

`shared_camera_residual_calibration.json` records the evidence and fitted residual knots from the fixed-camera calibration campaign.

Its `source_report` and `source_files` fields identify the original campaign artifacts. Those raw artifacts are not retained in this application directory, so the JSON must be treated as historical provenance rather than a reproducible calibration bundle. Runtime camera behavior is defined by the current configuration and `scripts/pick_place/isaac/camera_defaults.py`.
