"""Paired recorder: timestamps, sidecars, skew statistics (fake cameras, no pypylon)."""

import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import rig_record as rec
import rig_capture as rc
from test_rig_capture import FakeCamera, FakeGrab


class Frame:
    shape = (1200, 1920, 3)


class StampedGrab(FakeGrab):
    def __init__(self, stamp, **kw):
        super().__init__(**kw)
        self.TimeStamp = stamp


class FrameConverter:
    def Convert(self, grab):
        return type("A", (), {"GetArray": lambda self: Frame()})()


class FakeWriter:
    def __init__(self, size):
        self.size, self.frames, self.released = size, 0, False

    def write(self, frame):
        self.frames += 1

    def release(self):
        self.released = True


class GrabTests(unittest.TestCase):
    def test_returns_frame_and_camera_timestamp_and_releases(self):
        camera = FakeCamera([StampedGrab(123456), FakeGrab(succeeded=False), TimeoutError("t")])
        frame, stamp = rec.grab_with_timestamp(camera, FrameConverter(), "return")
        self.assertEqual(stamp, 123456)
        self.assertIsInstance(frame, Frame)
        self.assertEqual(rec.grab_with_timestamp(camera, FrameConverter(), "return"), (None, None))
        self.assertEqual(rec.grab_with_timestamp(camera, FrameConverter(), "return"), (None, None))
        self.assertTrue(all(g.released == 1 for g in camera.grabs))


class RecorderTests(unittest.TestCase):
    def test_each_new_frame_is_written_and_timestamped_once(self):
        wall = iter([100.0, 100.1, 100.2])
        mono = iter([5.0, 5.1, 5.2])
        grabs = [(Frame(), 1), (None, None), (Frame(), 2), (Frame(), None)]
        writers = []
        recorder = rec.CameraRecorder("robot", lambda: grabs.pop(0),
                                      lambda w, h: writers.append(FakeWriter((w, h))) or writers[-1],
                                      wall=lambda: next(wall), mono=lambda: next(mono))
        results = [recorder.step() for _ in range(4)]
        self.assertEqual(results, [True, False, True, True])
        self.assertEqual(len(writers), 1)
        self.assertEqual(writers[0].size, (1920, 1200))
        self.assertEqual(writers[0].frames, 3)
        self.assertEqual(recorder.host_times(), [100.0, 100.1, 100.2])
        self.assertEqual([r[3] for r in recorder.rows], [1, 2, ""])
        recorder.close()
        self.assertTrue(writers[0].released)

    def test_sidecar_round_trip_feeds_replay(self):
        recorder = rec.CameraRecorder("human", lambda: (Frame(), 7), lambda w, h: FakeWriter((w, h)),
                                      wall=iter([10.0, 10.1]).__next__, mono=iter([1.0, 1.1]).__next__)
        recorder.step()
        recorder.step()
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "human.frames.csv"
            rc.write_frame_times(path, recorder.rows)
            self.assertEqual(rc.load_frame_times(path), [10.0, 10.1])
            self.assertEqual(rc.sidecar_path(Path(d) / "human.mp4"), path)

    def test_run_stops_on_error_and_reports_it(self):
        def boom():
            raise RuntimeError("camera unplugged")

        recorder = rec.CameraRecorder("robot", boom, lambda w, h: FakeWriter((w, h)))
        stop = threading.Event()
        recorder.run(stop)
        self.assertTrue(stop.is_set())
        self.assertIn("unplugged", str(recorder.error))


class SkewTests(unittest.TestCase):
    def test_aligned_clips(self):
        a = [100 + 0.1 * i for i in range(50)]
        b = [100.01 + 0.1 * i for i in range(50)]
        p50, p95, worst, n = rec.pair_skew(a, b)
        self.assertAlmostEqual(p50, 10.0, places=3)
        self.assertAlmostEqual(worst, 10.0, places=3)
        self.assertTrue(rec.skew_verdict((p50, p95, worst, n))[0])

    def test_half_frame_offset_fails_tolerance(self):
        a = [100 + 0.1 * i for i in range(50)]
        b = [100.06 + 0.1 * i for i in range(50)]  # 60 ms / 40 ms nearest
        p50, p95, _, _ = rec.pair_skew(a, b)
        self.assertAlmostEqual(p95, 40.0, places=3)
        self.assertTrue(rec.skew_verdict(rec.pair_skew(a, b), 50)[0])
        self.assertFalse(rec.skew_verdict(rec.pair_skew(a, b), 30)[0])

    def test_dropped_frames_raise_the_tail(self):
        a = [100 + 0.1 * i for i in range(100)]
        b = [t for i, t in enumerate(a) if not 40 <= i < 50]  # B lost 1 s
        p50, p95, worst, n = rec.pair_skew(a, b)
        self.assertEqual(p50, 0.0)
        self.assertGreater(worst, 400.0)
        self.assertFalse(rec.skew_verdict((p50, p95, worst, n))[0])

    def test_no_overlap(self):
        self.assertIsNone(rec.pair_skew([1, 2], [10, 11]))
        self.assertFalse(rec.skew_verdict(None)[0])

    def test_measured_rate(self):
        self.assertAlmostEqual(rec.measured_rate([0.0, 0.1, 0.2, 0.3]), 10.0)
        self.assertEqual(rec.measured_rate([1.0]), 0.0)


class ArgTests(unittest.TestCase):
    def test_serial_rules(self):
        for argv in ([], ["--human", "A", "--robot", "A"], ["--human", "A", "--fps", "0"]):
            with self.subTest(argv=argv):
                with self.assertRaises(SystemExit):
                    import contextlib, io
                    with contextlib.redirect_stderr(io.StringIO()):
                        rec.parse(argv + ([] if "--human" in argv else ["--human", ""]))
        args = rec.parse(["--human", "A", "--robot", "B", "--seconds", "5"])
        self.assertEqual((args.human, args.robot, args.seconds, args.fps), ("A", "B", 5.0, 10.0))

    def test_meta_is_json(self):
        with tempfile.TemporaryDirectory() as d:
            rec.write_meta(Path(d) / "m.meta.json", serial="1", size=(1, 2), roi_offset_x=0, roi_offset_y=0)
            data = json.loads((Path(d) / "m.meta.json").read_text())
            self.assertEqual(data["size"], [1, 2])
            from check_rig_assets import clip_roi_offset
            self.assertEqual(clip_roi_offset(Path(d) / "m.mp4"), (0, 0))


if __name__ == "__main__":
    unittest.main()
