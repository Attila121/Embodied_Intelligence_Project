"""Rig asset/serial checker: validates the exact paths it is given."""

import argparse
import contextlib
import io
from pathlib import Path
import sys
import tempfile
import unittest
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import check_rig_assets as check

try:
    import numpy as np
except ImportError:
    np = None


def make_pt(path, member="archive/data.pkl"):
    path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(path, "w") as archive:
        archive.writestr(member, b"x")
    return path


def make_calibration(directory, matrix=None, distortion=None):
    directory.mkdir(parents=True, exist_ok=True)
    matrix = np.array([[900, 0, 640], [0, 900, 480], [0, 0, 1]], float) if matrix is None else matrix
    distortion = np.zeros(5) if distortion is None else distortion
    np.save(directory / "camera_matrix.npy", matrix)
    np.save(directory / "distortion_coefficients.npy", distortion)
    return directory


class ModelFileTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def test_valid_checkpoint(self):
        self.assertTrue(check.check_model_file("m", make_pt(self.root / "a.pt")).ok)

    def test_missing_required_fails_missing_optional_is_skipped(self):
        self.assertFalse(check.check_model_file("m", self.root / "nope.pt").ok)
        optional = check.check_model_file("m", self.root / "nope.pt", required=False)
        self.assertTrue(optional.ok and optional.skipped)

    def test_incomplete_or_wrong_files_fail(self):
        bad = self.root / "bad.pt"
        bad.write_bytes(b"PK\x03\x04 truncated, no central directory")
        self.assertFalse(check.check_model_file("m", bad).ok)
        text = self.root / "text.pt"
        text.write_text("not a model")
        self.assertFalse(check.check_model_file("m", text).ok)
        self.assertFalse(check.check_model_file("m", make_pt(self.root / "x.pt", "archive/other")).ok)

    def test_present_but_invalid_optional_still_fails(self):
        bad = self.root / "toy.pt"
        bad.write_text("junk")
        result = check.check_model_file("toy", bad, required=False)
        self.assertFalse(result.ok)
        self.assertFalse(check.passed([result]))  # the publisher would crash loading it


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def test_missing_files_reported_without_numpy(self):
        result = check.check_calibration("cal", self.root)
        self.assertFalse(result.ok)
        self.assertIn("missing", result.detail)

    @unittest.skipIf(np is None, "numpy required")
    def test_valid_and_invalid_arrays(self):
        self.assertTrue(check.check_calibration("cal", make_calibration(self.root / "ok")).ok)
        bad_shape = make_calibration(self.root / "shape", matrix=np.eye(2))
        nan = make_calibration(self.root / "nan", matrix=np.full((3, 3), np.nan))
        few = make_calibration(self.root / "few", distortion=np.zeros(2))
        zero_focal = make_calibration(self.root / "zero", matrix=np.eye(3) * 0)
        for directory in (bad_shape, nan, few, zero_focal):
            self.assertFalse(check.check_calibration("cal", directory).ok, directory.name)

    @unittest.skipIf(np is None, "numpy required")
    def test_nan_distortion_rejected(self):
        directory = make_calibration(self.root / "d", distortion=np.array([0, 0, np.nan, 0, 0.0]))
        self.assertFalse(check.check_calibration("cal", directory).ok)


class SerialTests(unittest.TestCase):
    def details(self, human, robot, attached):
        return check.check_serials(human, robot, attached)

    def test_unset_serials_fail(self):
        for human, robot in (("", "B"), ("A", ""), (None, None)):
            self.assertFalse(all(r.ok for r in self.details(human, robot, ["A", "B"])))

    def test_identical_serials_fail(self):
        results = self.details("A", "A", ["A", "B"])
        self.assertFalse(all(r.ok for r in results))
        self.assertIn("distinct", results[0].detail)

    def test_unattached_serial_fails(self):
        results = self.details("A", "Z", ["A", "B"])
        self.assertEqual([r.ok for r in results], [True, False])

    def test_two_distinct_attached_serials_pass(self):
        self.assertTrue(all(r.ok for r in self.details("A", "B", ["A", "B", "C"])))


class RunChecksTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def args(self, **overrides):
        values = dict(
            human_pose=str(self.root / "o/pose.pt"), human_cap=str(self.root / "o/cap.pt"),
            human_calib=str(self.root / "o/hcal"), robot_model=str(self.root / "o/robot.pt"),
            robot_toy="", robot_calib=str(self.root / "o/rcal"),
            human_serial="A", robot_serial="B", skip_hardware=True)
        values.update(overrides)
        return argparse.Namespace(**values)

    def test_empty_assets_fail_and_list_every_missing_required_item(self):
        results = check.run_checks(self.args())
        self.assertFalse(check.passed(results))
        failed = {r.label for r in results if not r.ok}
        self.assertEqual(failed, {"human pose model", "human cap model", "human calibration",
                                  "robot model", "robot calibration"})

    @unittest.skipIf(np is None, "numpy required")
    def test_override_paths_are_the_ones_checked(self):
        # Valid files live in a custom location; default rig/assets/ is irrelevant.
        for name in ("pose.pt", "cap.pt", "robot.pt"):
            make_pt(self.root / "o" / name)
        make_calibration(self.root / "o/hcal")
        make_calibration(self.root / "o/rcal")
        results = check.run_checks(self.args())
        self.assertTrue(check.passed(results), [r for r in results if not r.ok])
        self.assertTrue(next(r for r in results if r.label.startswith("toy")).skipped)

    @unittest.skipIf(np is None, "numpy required")
    def test_hardware_checks_use_serial_rules(self):
        for name in ("pose.pt", "cap.pt", "robot.pt"):
            make_pt(self.root / "o" / name)
        make_calibration(self.root / "o/hcal")
        make_calibration(self.root / "o/rcal")
        ok = lambda module: check.Result(f"python module {module}", True, True, "importable")
        good = check.run_checks(self.args(skip_hardware=False), lambda: ["A", "B"], ok)
        self.assertTrue(check.passed(good))
        same = check.run_checks(self.args(skip_hardware=False, robot_serial="A"), lambda: ["A", "B"], ok)
        self.assertFalse(check.passed(same))
        gone = check.run_checks(self.args(skip_hardware=False), lambda: ["A"], ok)
        self.assertFalse(check.passed(gone))

    def test_missing_pypylon_blocks_serial_check(self):
        def importer(module):
            return check.Result(f"python module {module}", module != "pypylon", True, "x")

        results = check.run_checks(self.args(skip_hardware=False), lambda: ["A", "B"], importer)
        self.assertFalse(check.passed(results))
        self.assertTrue(any(r.label == "camera serials" and not r.ok for r in results))

    def test_main_exit_codes(self):
        argv = ["--human-pose", str(self.root / "p.pt"), "--human-cap", str(self.root / "c.pt"),
                "--human-calib", str(self.root / "h"), "--robot-model", str(self.root / "r.pt"),
                "--robot-calib", str(self.root / "rc"), "--skip-hardware"]
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(check.main(argv), 1)


class ManifestTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def write(self, files):
        import json
        (self.root / "manifest.json").write_text(json.dumps({"files": files}))
        return self.root / "manifest.json"

    def test_matching_hash_passes_changed_file_fails(self):
        (self.root / "a.pt").write_bytes(b"model")
        good = check.sha256_file(self.root / "a.pt")
        self.assertTrue(check.passed(check.check_manifest(self.write({"a.pt": {"sha256": good}}))))
        (self.root / "a.pt").write_bytes(b"other")
        results = check.check_manifest(self.write({"a.pt": {"sha256": good}}))
        self.assertFalse(check.passed(results))
        self.assertIn("differs", results[0].detail)

    def test_missing_required_fails_missing_optional_is_skipped(self):
        results = check.check_manifest(self.write({"x.pt": {"sha256": "0"},
                                                   "t.pt": {"sha256": "0", "optional": True}}))
        by = {r.label: r for r in results}
        self.assertFalse(by["manifest x.pt"].ok)
        self.assertTrue(by["manifest t.pt"].ok and by["manifest t.pt"].skipped)

    def test_unreadable_manifest_fails(self):
        self.assertFalse(check.passed(check.check_manifest(self.root / "nope.json")))

    def test_repository_manifest_matches_tracked_assets(self):
        """The committed rig/assets must match rig/assets/manifest.json exactly."""
        manifest = Path(__file__).resolve().parents[1] / "rig" / "assets" / "manifest.json"
        results = check.check_manifest(manifest)
        self.assertTrue(check.passed(results), [r for r in results if not r.ok])
        self.assertEqual(sum(1 for r in results if not r.skipped), 8)


@unittest.skipIf(np is None, "numpy required")
class IntrinsicsTests(unittest.TestCase):
    K = [[1000.0, 0, 950], [0, 1000.0, 600], [0, 0, 1]]
    INFO = {"width": 1900, "height": 1200, "roi_offset_x": 0, "roi_offset_y": 0,
            "sensor_width": 1920, "sensor_height": 1200}

    def test_same_size_unchanged(self):
        out = check.resolve_intrinsics(self.K, self.INFO, 1900, 1200)
        self.assertEqual(out.tolist(), np.array(self.K).tolist())

    def test_unknown_offset_size_mismatch_refused_in_strict_mode(self):
        with self.assertRaisesRegex(ValueError, "CALIB_MODE"):
            check.resolve_intrinsics(self.K, self.INFO, 1920, 1200)

    def test_full_sensor_frame_at_known_offset_reuses_intrinsics(self):
        """Basler Width/Height crop the sensor: 1920x1200 at offset 0 = same pixel grid."""
        out = check.resolve_intrinsics(self.K, self.INFO, 1920, 1200, frame_offset=(0, 0))
        self.assertEqual(out.tolist(), np.array(self.K).tolist())
        self.assertEqual(check.resolve_intrinsics(self.K, self.INFO, 1920, 1200, "crop").tolist(),
                         np.array(self.K).tolist())

    def test_crop_at_an_offset_shifts_the_principal_point(self):
        out = check.resolve_intrinsics(self.K, self.INFO, 1280, 720, frame_offset=(100, 40))
        self.assertEqual(out[0].tolist(), [1000.0, 0.0, 850.0])
        self.assertEqual(out[1].tolist(), [0.0, 1000.0, 560.0])

    def test_crop_outside_the_sensor_is_refused(self):
        with self.assertRaisesRegex(ValueError, "sensor"):
            check.resolve_intrinsics(self.K, self.INFO, 1920, 1200, frame_offset=(8, 0))

    def test_scale_mode_rescales_resized_frames(self):
        out = check.resolve_intrinsics(self.K, self.INFO, 950, 600, "scale")
        self.assertEqual(out[0].tolist(), [500.0, 0.0, 475.0])
        self.assertEqual(out[1].tolist(), [0.0, 500.0, 300.0])
        with self.assertRaisesRegex(ValueError, "ROI"):
            check.resolve_intrinsics(self.K, dict(self.INFO, roi_offset_x=8), 950, 600, "scale")
        with self.assertRaisesRegex(ValueError, "CALIB_MODE"):
            check.resolve_intrinsics(self.K, self.INFO, 950, 600, "bogus")

    def test_clip_roi_offset_from_recorder_meta(self):
        import json
        with tempfile.TemporaryDirectory() as d:
            clip = Path(d) / "a.mp4"
            self.assertIsNone(check.clip_roi_offset(clip))
            clip.with_suffix(".meta.json").write_text(json.dumps({"roi_offset_x": 8, "roi_offset_y": 4}))
            self.assertEqual(check.clip_roi_offset(clip), (8, 4))

    def test_without_info_unchanged(self):
        self.assertEqual(check.resolve_intrinsics(self.K, None, 10, 10).tolist(), np.array(self.K).tolist())

    def test_calibration_info_is_reported_and_validated(self):
        import json
        with tempfile.TemporaryDirectory() as d:
            directory = make_calibration(Path(d) / "c")
            (directory / "calibration.json").write_text(json.dumps(
                {"camera_serial": "1", "width": 1900, "height": 1200, "provisional": True}))
            result = check.check_calibration("cal", directory)
            self.assertTrue(result.ok)
            self.assertIn("PROVISIONAL", result.detail)
            (directory / "calibration.json").write_text(json.dumps({"width": "x"}))
            self.assertFalse(check.check_calibration("cal", directory).ok)


class SourceModeTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.ok = lambda module: check.Result(f"python module {module}", True, True, "importable")

    def args(self, **overrides):
        values = dict(
            human_pose=str(self.root / "o/pose.pt"), human_cap=str(self.root / "o/cap.pt"),
            human_calib=str(self.root / "o/hcal"), robot_model=str(self.root / "o/robot.pt"),
            robot_toy="", robot_calib=str(self.root / "o/rcal"),
            human_serial="", robot_serial="", skip_hardware=False,
            human_source="camera", robot_source="camera", human_video="", robot_video="", manifest="")
        values.update(overrides)
        return argparse.Namespace(**values)

    def test_disabled_human_checks_nothing_for_it(self):
        imported = []
        importer = lambda m: (imported.append(m), self.ok(m))[1]
        results = check.run_checks(self.args(human_source="disabled", robot_source="video",
                                             robot_video=str(self.root / "missing.mp4")),
                                   lambda: [], importer)
        labels = {r.label for r in results}
        self.assertNotIn("human pose model", labels)
        self.assertIn("robot video", labels)
        self.assertNotIn("pypylon", imported)  # no camera source: no pypylon needed
        self.assertFalse(check.passed(results))  # the robot clip is missing

    def test_single_camera_needs_only_its_serial(self):
        results = check.run_checks(self.args(human_source="disabled", robot_serial="B"),
                                   lambda: ["B"], self.ok)
        self.assertTrue(next(r for r in results if r.label == "robot camera").ok)
        results = check.run_checks(self.args(human_source="disabled"), lambda: ["B"], self.ok)
        self.assertFalse(next(r for r in results if r.label == "robot camera").ok)

    def test_both_disabled_needs_no_ultralytics(self):
        imported = []
        importer = lambda m: (imported.append(m), self.ok(m))[1]
        results = check.run_checks(self.args(human_source="disabled", robot_source="disabled"),
                                   lambda: [], importer)
        self.assertEqual(imported, [])
        self.assertTrue(check.passed(results))

    def test_unknown_source_rejected(self):
        self.assertFalse(check.passed(check.run_checks(self.args(human_source="webcam"))))

    @unittest.skipIf(np is None, "numpy required")
    def test_video_size_must_match_calibration(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("OpenCV required")
        import json
        calib = make_calibration(self.root / "rcal")
        (calib / "calibration.json").write_text(json.dumps({"width": 1900, "height": 1200}))
        clip = str(self.root / "clip.avi")
        writer = cv2.VideoWriter(clip, cv2.VideoWriter_fourcc(*"MJPG"), 10.0, (64, 48))
        writer.write(np.zeros((48, 64, 3), np.uint8))
        writer.release()
        result = check.check_video("robot video", clip, str(calib))
        self.assertFalse(result.ok)
        self.assertIn("64x48", result.detail)
        (calib / "calibration.json").write_text(json.dumps({"width": 64, "height": 48}))
        self.assertTrue(check.check_video("robot video", clip, str(calib)).ok)


if __name__ == "__main__":
    unittest.main()
