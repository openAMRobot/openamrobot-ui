"""Pure filesystem tests; no ROS or installed robot model required."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
spec = importlib.util.spec_from_file_location("description_resources", Path(__file__).parents[1] / "openamr_ui_package" / "description_resources.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

class DescriptionResourcesTest(unittest.TestCase):
    def test_all_packages_and_legacy_platform_path(self):
        with tempfile.TemporaryDirectory() as d:
            roots = {}
            for package in module.DESCRIPTION_PACKAGES:
                root = Path(d) / package
                (root / "meshes").mkdir(parents=True)
                ((root / "meshes" / "part.stl").resolve()).write_bytes(b"fixture")
                roots[package] = root
                path = "packages/" + package + "/meshes/part.stl"
                self.assertEqual(module.asset_path(roots, path), (root / "meshes" / "part.stl").resolve())
            self.assertIsNotNone(module.asset_path(roots, "meshes/part.stl"))
    def test_missing_unknown_and_escape_paths_fail(self):
        with tempfile.TemporaryDirectory() as d:
            roots = {"openamrobot_description": d}
            for path in ("../secret", "/secret", "meshes/../../secret", "packages/unknown/file", "packages/openarm_description/meshes/missing", "C:\\secret", "missing.stl"):
                self.assertIsNone(module.asset_path(roots, path), path)
