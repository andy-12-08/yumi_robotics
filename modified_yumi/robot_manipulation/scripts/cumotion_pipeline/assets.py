"""Create empty and payload-aware cuMotion robot descriptions."""

from pathlib import Path
import re
import shutil


class RobotAssetFactory:
    def __init__(self, repository: Path, runtime: Path, settings: dict):
        self.repository = repository
        self.runtime = runtime
        self.settings = settings

    def build(self, mode: str) -> Path:
        source = self.repository / self.settings["asset_source"]
        destination = self.runtime / "cumotion_assets" / mode
        destination.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / "robot.urdf", destination / "robot.urdf")
        xrdf = (source / "robot.xrdf").read_text(encoding="utf-8")
        if mode == "loaded":
            spheres = "\n".join(
                "        - center: [{:.6f}, {:.6f}, {:.6f}]\n          radius: {:.6f}".format(
                    *item["center"], item["radius"]
                )
                for item in self.settings["loaded_chip_spheres"]
            )
            suffix = self.settings.get("arm_suffix", "l")
            marker = re.compile(rf"(      gripper_{suffix}_base:\n(?:        -.*\n(?:          .+\n)*)+)")
            match = marker.search(xrdf)
            if not match:
                # The generated XRDF always ends its gripper sphere list at EOF.
                xrdf = xrdf.rstrip() + "\n" + spheres + "\n"
            else:
                xrdf = xrdf[: match.end()] + spheres + "\n" + xrdf[match.end() :]
        (destination / "robot.xrdf").write_text(xrdf, encoding="utf-8")
        return destination
