"""An unstaged frontend must fail before ROS or the HTTP server starts."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock


class FrontendStartupTest(unittest.TestCase):
    def setUp(self):
        from openamr_ui_package import flask_app

        self.module = flask_app
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def test_missing_index_reports_build_and_sync_before_startup(self):
        with mock.patch.object(self.module, "REACT_BUILD_DIR", str(self.root)), \
                mock.patch.object(self.module.rclpy, "init") as initialize, \
                mock.patch.object(self.module, "ParamFlask") as node, \
                mock.patch.object(self.module.app, "run") as serve:
            with self.assertRaises(RuntimeError) as caught:
                self.module.main()
            message = str(caught.exception)
            self.assertIn("index.html", message)
            self.assertIn(str(self.root), message)
            self.assertIn("bash scripts/build_frontend.sh", message)
            self.assertIn("bash scripts/sync_frontend_to_ros.sh", message)
            self.assertIn("rebuild", message)
            initialize.assert_not_called()
            node.assert_not_called()
            serve.assert_not_called()

    def test_index_directory_is_not_a_frontend(self):
        (self.root / "index.html").mkdir()
        with mock.patch.object(self.module, "REACT_BUILD_DIR", str(self.root)), \
                mock.patch.object(self.module.rclpy, "init") as initialize, \
                mock.patch.object(self.module, "ParamFlask") as node, \
                mock.patch.object(self.module.app, "run") as serve:
            with self.assertRaisesRegex(RuntimeError, "index.html"):
                self.module.main()
            initialize.assert_not_called()
            node.assert_not_called()
            serve.assert_not_called()

    def test_present_index_allows_normal_startup(self):
        (self.root / "index.html").write_text("<html>frontend</html>", encoding="utf-8")
        with mock.patch.object(self.module, "REACT_BUILD_DIR", str(self.root)), \
                mock.patch.object(self.module.rclpy, "init") as initialize, \
                mock.patch.object(self.module, "ParamFlask") as node, \
                mock.patch.object(self.module.app, "run") as serve:
            self.module.main()
            initialize.assert_called_once_with()
            node.assert_called_once_with()
            serve.assert_called_once()

    def test_build_info_and_spa_agree_on_payload_drift(self):
        from openamr_ui_package.frontend_bundle import write_build_info

        (self.root / "index.html").write_text("<html>frontend</html>", encoding="utf-8")
        (self.root / "main.js").write_text("fresh", encoding="utf-8")
        (self.root / "asset-manifest.json").write_text(
            json.dumps({"files": {"main.js": "/main.js"}}), encoding="utf-8"
        )
        commit = "a" * 40
        write_build_info(self.root, commit)
        with mock.patch.object(self.module, "REACT_BUILD_DIR", str(self.root)):
            client = self.module.app.test_client()
            info = client.get("/api/build-info")
            self.assertEqual(info.status_code, 200)
            self.assertEqual(info.get_json()["commit"], commit)
            self.assertEqual(client.get("/").status_code, 200)

            (self.root / "main.js").write_text("stale", encoding="utf-8")
            for path in ("/api/build-info", "/", "/index.html", "/map"):
                with self.subTest(path=path):
                    response = client.get(path)
                    self.assertEqual(response.status_code, 503)
                    self.assertFalse(response.get_json()["ok"])
