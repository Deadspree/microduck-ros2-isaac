"""Offline checks for immutable XGO inputs and task success metrics."""
import hashlib
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'robots/xgoduck/scripts'))
from fetch_xgoduck import blob_hash, checked_path, fetch_one
from xgoduck_metrics import assess


class SourceTests(unittest.TestCase):
    def test_blob_hash_matches_git_object_format(self):
        payload = b"XGO fixture\n"
        self.assertEqual(blob_hash(payload), hashlib.sha1(b"blob 12\0"+payload).hexdigest())

    def test_rejects_path_escape_and_symlinks(self):
        for path in ("../robot.xml", "/etc/passwd", "a/../b", "a\\b", "", ".", "a//b"):
            with self.assertRaises(ValueError):
                checked_path(path)
        with tempfile.TemporaryDirectory() as folder:
            target = Path(folder) / "model.xml"
            target.symlink_to(Path(folder) / "missing")
            with self.assertRaises(ValueError):
                fetch_one("unused", target, "a"*40)

    def test_download_is_checked_idempotent_and_preserves_modified_files(self):
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / "source"
            source.write_bytes(b"pinned model")
            target = Path(folder) / "robot/model.xml"
            expected = blob_hash(source.read_bytes())
            self.assertTrue(fetch_one(source.as_uri(), target, expected))
            self.assertFalse(fetch_one("unused", target, expected, offline=True))
            target.write_bytes(b"my edits")
            with self.assertRaises(ValueError):
                fetch_one(source.as_uri(), target, expected)
            self.assertEqual(target.read_bytes(), b"my edits")
            self.assertFalse(list(target.parent.glob(".download-*")))

    def test_bad_download_or_missing_offline_file_is_not_installed(self):
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / "source"
            source.write_bytes(b"wrong content")
            target = Path(folder) / "model.xml"
            with self.assertRaises(ValueError):
                fetch_one(source.as_uri(), target, "0"*40)
            self.assertFalse(target.exists())
            with self.assertRaises(FileNotFoundError):
                fetch_one("unused", target, "0"*40, offline=True)


class MetricTests(unittest.TestCase):
    def samples(self, scenario):
        moving = scenario != "stand"
        yaw_command = .3 if scenario in ("turn", "arc") else 0.
        return [{"time_s": i*.02, "xyz_m": [i*.001 if moving else 0., 0., .14],
                 "command": [.1 if scenario == "walk" else 0., 0., yaw_command],
                 "yaw_rad": 0., "planar_speed_m_s": .001, "fallen": False}
                for i in range(400)]

    def test_staying_upright_does_not_count_as_turning(self):
        result = assess("turn", self.samples("turn"))
        self.assertTrue(result["checks"]["stayed_upright"])
        self.assertFalse(result["checks"]["yaw_error_under_50pct"])
        self.assertFalse(result["passed"])

    def test_forward_progress_and_falls_are_distinct_checks(self):
        trace = self.samples("walk")
        self.assertTrue(assess("walk", trace)["passed"])
        trace[100]["fallen"] = True
        self.assertFalse(assess("walk", trace)["passed"])

    def test_stopping_requires_settling_and_limited_post_stop_motion(self):
        trace = self.samples("walk")
        for sample in trace[250:]:
            sample["command"] = [0., 0., 0.]
        result = assess("stop", trace)
        self.assertFalse(result["checks"]["drift_after_stop_under_5cm"])
        for sample in trace[250:]:
            sample["xyz_m"][0] = .25
        self.assertTrue(assess("stop", trace)["passed"])


if __name__ == "__main__":
    unittest.main()
