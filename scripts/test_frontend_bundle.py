"""Regression controls for issue #59; standard library, no ROS or Node."""
import contextlib
import io
import json
from pathlib import Path
import shutil
import tempfile
import unittest
from types import SimpleNamespace

from check_served_frontend import verify_served
from probe_frontend_bundle import probe

import check_frontend_bundle as guard


def bundle(root):
    (root / "static/js").mkdir(parents=True)
    (root / "static/css").mkdir()
    (root / "ros").mkdir()
    for name, data in {"index.html": b"<script src='/static/js/main.js'></script>", "static/js/main.js": b"fresh ui", "static/css/main.css": b"body{}", "ros/roslib.js": b"ros library"}.items():
        (root / name).write_bytes(data)
    (root / "asset-manifest.json").write_text(json.dumps({"files": {"main.js": "/static/js/main.js", "main.css": "/static/css/main.css"}, "entrypoints": ["static/js/main.js"]}), encoding="utf-8")


class FrontendBundleTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.expected, self.actual = self.root / "build", self.root / "app"
        bundle(self.expected)
        shutil.copytree(self.expected, self.actual)

    def test_matching_complete_payload_and_readme_scaffold(self):
        (self.actual / "README.md").write_text("package scaffold")
        self.assertEqual(guard.compare(self.expected, self.actual)["files_verified"], 5)

    def test_runtime_receipt_matches_ci_comparison(self):
        commit = "a" * 40
        guard.write_build_info(self.expected, commit)
        shutil.copyfile(self.expected / "build-info.json", self.actual / "build-info.json")
        receipt = guard.verify_build_info(self.actual)
        self.assertEqual(receipt["commit"], commit)
        self.assertEqual(receipt["payload_sha256"], guard.compare(self.expected, self.actual)["payload_sha256"])
        (self.actual / "static/css/main.css").write_bytes(b"stale non-JavaScript asset")
        with self.assertRaisesRegex(guard.BundleError, "differs from its build info"):
            guard.verify_build_info(self.actual)

    def test_runtime_rejects_missing_build_info(self):
        with self.assertRaisesRegex(guard.BundleError, "No readable"):
            guard.verify_build_info(self.actual)

    def test_changed_index_fails(self):
        (self.actual / "index.html").write_bytes(b"old index")
        with self.assertRaisesRegex(guard.BundleError, "changed"):
            guard.compare(self.expected, self.actual)

    def test_same_size_changed_javascript_fails(self):
        (self.actual / "static/js/main.js").write_bytes(b"stale ui")
        with self.assertRaisesRegex(guard.BundleError, "changed"):
            guard.compare(self.expected, self.actual)

    def test_missing_manifest_asset_fails(self):
        (self.actual / "static/css/main.css").unlink()
        with self.assertRaises(guard.BundleError):
            guard.compare(self.expected, self.actual)

    def test_extra_obsolete_javascript_fails(self):
        (self.actual / "static/js/main.old.js").write_bytes(b"old ui")
        with self.assertRaisesRegex(guard.BundleError, "extra"):
            guard.compare(self.expected, self.actual)

    def test_nonmanifest_public_assets_are_compared(self):
        (self.actual / "ros/roslib.js").write_bytes(b"old library")
        with self.assertRaisesRegex(guard.BundleError, "changed"):
            guard.compare(self.expected, self.actual)

    def test_absent_and_empty_directories_fail(self):
        empty = self.root / "empty"
        empty.mkdir()
        for folder in (self.root / "absent", empty):
            with self.assertRaises(guard.BundleError):
                guard.compare(folder, self.actual)
            with self.assertRaises(guard.BundleError):
                guard.compare(self.expected, folder)

    def test_malformed_manifest_fails(self):
        (self.actual / "asset-manifest.json").write_text("not json")
        with self.assertRaises(guard.BundleError):
            guard.compare(self.expected, self.actual)

    def test_unsafe_manifest_paths_fail(self):
        for path in ("../outside.js", "https://example.invalid/main.js", "//host/main.js", "static\\main.js"):
            (self.actual / "asset-manifest.json").write_text(json.dumps({"files": {"main.js": path}}))
            with self.assertRaises(guard.BundleError):
                guard.compare(self.expected, self.actual)

    def test_cli_failure_and_success_receipt(self):
        receipt = self.root / "receipt.json"
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(guard.main(["--expected", str(self.expected), "--actual", str(self.actual), "--json", str(receipt)]), 0)
            self.assertEqual(json.loads(receipt.read_text())["files_verified"], 5)
            (self.actual / "static/js/obsolete.js").write_text("stale")
            self.assertEqual(guard.main(["--expected", str(self.expected), "--actual", str(self.actual)]), 1)

    def test_invalid_utf8_manifest_fails(self):
        (self.actual / "asset-manifest.json").write_bytes(b"\xff")
        with self.assertRaises(guard.BundleError):
            guard.compare(self.expected, self.actual)

    def test_symlink_installed_files_and_directories(self):
        source = self.root / "source.js"
        source.write_bytes((self.actual / "static/js/main.js").read_bytes())
        (self.actual / "static/js/main.js").unlink()
        (self.actual / "static/js/main.js").symlink_to(source)
        directory = self.root / "source_ros"
        (self.actual / "ros").rename(directory)
        (self.actual / "ros").symlink_to(directory, target_is_directory=True)
        self.assertEqual(guard.compare(self.expected, self.actual)["files_verified"], 5)
        source.write_bytes(b"old code")
        with self.assertRaises(guard.BundleError):
            guard.compare(self.expected, self.actual)

    def test_symlink_directory_cycle_fails(self):
        (self.actual / "cycle").symlink_to(self.actual, target_is_directory=True)
        with self.assertRaisesRegex(guard.BundleError, "cycle"):
            guard.compare(self.expected, self.actual)

    def fake_app(self, status=200, override=None):
        root = self.expected
        class Client:
            def get(self, path):
                name = "index.html" if path == "/" else path.lstrip("/")
                return SimpleNamespace(status_code=status, data=override if override is not None else (root / name).read_bytes())
        return SimpleNamespace(test_client=lambda: Client())

    def test_exact_served_payload(self):
        self.assertEqual(verify_served(self.expected, self.fake_app()), {"files_served_verified": 5})

    def test_served_wrong_body_with_200_fails(self):
        with self.assertRaisesRegex(guard.BundleError, "Served frontend differs"):
            verify_served(self.expected, self.fake_app(override=b"old bundle"))

    def test_served_failure_status_fails(self):
        with self.assertRaisesRegex(guard.BundleError, "HTTP 404"):
            verify_served(self.expected, self.fake_app(status=404))

    def test_installed_fault_probe_restores_original_payload(self):
        self.assertEqual(probe(self.expected, self.actual), {"changed": "rejected", "missing": "rejected", "extra": "rejected"})
        self.assertEqual(guard.compare(self.expected, self.actual)["files_verified"], 5)


if __name__ == "__main__":
    unittest.main()
