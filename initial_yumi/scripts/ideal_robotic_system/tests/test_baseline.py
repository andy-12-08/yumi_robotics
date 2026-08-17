import json
import tempfile
import unittest
from pathlib import Path

from ideal_robotic_system.baseline import create_manifest, sha256_file


class BaselineTests(unittest.TestCase):
    def make_project(self, passed=True):
        temporary = tempfile.TemporaryDirectory()
        root = Path(temporary.name)
        package = root / "scripts" / "ideal_robotic_system"
        package.mkdir(parents=True)
        (root / "scripts" / "final_autonomous_pick_place.py").write_text("controller", encoding="utf-8")
        (package / "module.py").write_text("module", encoding="utf-8")
        report = {
            "passed": passed,
            "required_consecutive_passes": 5,
            "achieved_consecutive_passes": 5 if passed else 0,
        }
        (root / "ideal_robotic_system_validation.json").write_text(json.dumps(report), encoding="utf-8")
        return temporary, root

    def test_manifest_hashes_validated_sources(self):
        temporary, root = self.make_project()
        self.addCleanup(temporary.cleanup)
        manifest = create_manifest(root)
        hashes = {item.path: item.sha256 for item in manifest.sources}
        controller = root / "scripts" / "final_autonomous_pick_place.py"
        self.assertEqual(hashes["scripts/final_autonomous_pick_place.py"], sha256_file(controller))
        self.assertTrue(manifest.validation_passed)

    def test_rejects_failed_validation(self):
        temporary, root = self.make_project(passed=False)
        self.addCleanup(temporary.cleanup)
        with self.assertRaisesRegex(ValueError, "did not pass"):
            create_manifest(root)


if __name__ == "__main__":
    unittest.main()
