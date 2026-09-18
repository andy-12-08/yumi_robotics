# Documentation index

This directory separates current production documentation from historical material.

## Current source of truth

- [Production system manual](PRODUCTION_SYSTEM.md) describes the supported entry points, architecture, configuration, perception, planning, collision validation, recovery, and operational workflow.
- The application [README](../README.md) provides the shortest setup and launch instructions.
- [`config/yumi_pick_place_config.json`](../config/yumi_pick_place_config.json) is authoritative for runtime configuration.
- Workspace qualification data under [`images/workspace_exploration/data`](../images/workspace_exploration/data/) is authoritative for random pickup sampling.

## Historical development manuals

[`stage_history/`](stage_history/) contains the Stage 1–4 construction and tuning manuals. They document how the preserved Stage 4 asset was developed, but they are not current production runbooks.

## Archived documents

[`archive/`](archive/) contains superseded manuals, notes, and planning explanations. They retain project history and may contain obsolete scripts, paths, numerical values, or incomplete-exploration statements. Do not use them as production instructions.

## Provenance

[`provenance/`](provenance/) retains calibration evidence. The JSON records are historical evidence; current runtime values remain controlled by the production configuration and camera modules.
