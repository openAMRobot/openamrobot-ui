"""Exercise the actual guard CLI against disposable Git repositories."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

GUARD = Path(__file__).with_name("check_conflict_markers.py")


class ConflictMarkerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.repo = Path(self.temp.name)
        subprocess.run(["git", "init", "-q", str(self.repo)], check=True)

    def track(self, name, content):
        (self.repo / name).write_bytes(content)
        subprocess.run(["git", "-C", str(self.repo), "add", "--", name], check=True,
                       capture_output=True)

    def scan(self):
        return subprocess.run([sys.executable, str(GUARD), "--repo", str(self.repo)],
                              capture_output=True, text=True)

    def test_clean_text_passes(self):
        self.track("clean.txt", b"ordinary text\n")
        self.assertEqual(self.scan().returncode, 0)

    def test_both_line_start_markers_fail_with_path_and_line(self):
        for marker in (b"<" * 7, b">" * 7):
            with self.subTest(marker=marker):
                self.track("with spaces.txt", b"normal\r\n" + marker + b" branch\r\n")
                result = self.scan()
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertIn("with spaces.txt:2:", result.stderr)

    def test_unstaged_marker_in_tracked_file_fails(self):
        self.track("tracked.txt", b"clean\n")
        (self.repo / "tracked.txt").write_bytes(b">" * 7 + b" branch\n")
        self.assertEqual(self.scan().returncode, 1)

    def test_indented_or_inline_examples_pass(self):
        self.track("examples.md", b"Example: " + b"<" * 7 + b"\n  " + b">" * 7 + b"\n")
        self.assertEqual(self.scan().returncode, 0)

    def test_binary_and_untracked_files_are_not_text_targets(self):
        self.track("clean.txt", b"clean\n")
        self.track("binary.dat", b"\x00\n" + b"<" * 7 + b"\n")
        (self.repo / "untracked.txt").write_bytes(b">" * 7 + b"\n")
        self.assertEqual(self.scan().returncode, 0)

    def test_git_error_fails_instead_of_reporting_clean(self):
        with tempfile.TemporaryDirectory() as outside:
            result = subprocess.run([sys.executable, str(GUARD), "--repo", outside],
                                    capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn("scan failed", result.stderr)


if __name__ == "__main__":
    unittest.main()
