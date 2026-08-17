"""Create a reproducible manifest for a validated controller baseline."""

import argparse
import hashlib
import json
import platform
from datetime import datetime, timezone
from pathlib import Path

from pydantic import BaseModel


class SourceArtifact(BaseModel):
    path: str
    sha256: str


class BaselineManifest(BaseModel):
    created_utc: str
    python_version: str
    validation_passed: bool
    required_consecutive_passes: int
    achieved_consecutive_passes: int
    sources: list[SourceArtifact]
    validation_report: dict


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def create_manifest(project_root: Path) -> BaselineManifest:
    root = project_root.resolve()
    validation_path = root / "ideal_robotic_system_validation.json"
    validation = json.loads(validation_path.read_text(encoding="utf-8"))
    if not validation.get("passed"):
        raise ValueError("Cannot preserve a baseline whose validation gate did not pass")

    scripts = root / "scripts"
    source_paths = [scripts / "final_autonomous_pick_place.py"]
    source_paths.extend(sorted((scripts / "ideal_robotic_system").glob("*.py")))
    sources = [
        SourceArtifact(path=path.relative_to(root).as_posix(), sha256=sha256_file(path))
        for path in source_paths
    ]
    return BaselineManifest(
        created_utc=datetime.now(timezone.utc).isoformat(),
        python_version=platform.python_version(),
        validation_passed=True,
        required_consecutive_passes=int(validation["required_consecutive_passes"]),
        achieved_consecutive_passes=int(validation["achieved_consecutive_passes"]),
        sources=sources,
        validation_report=validation,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--project-root", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    manifest = create_manifest(args.project_root)
    output = args.output or args.project_root / "ideal_robotic_system_baseline.json"
    output.write_text(manifest.model_dump_json(indent=2), encoding="utf-8")
    print(output.resolve())


if __name__ == "__main__":
    main()
