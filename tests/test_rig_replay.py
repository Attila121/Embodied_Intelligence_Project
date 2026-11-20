"""Video replay source, frame-time sidecars and corners files (fake clock + one real clip)."""

import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import rig_capture as rc

try:
    import cv2
    import numpy as np
except ImportError:  # pragma: no cover
    cv2 = np = None


class FakeCapture:
    """cv2.VideoCapture stand-in: frames are their own index."""

    def __init__(self, count, fps=10.0):
        self.count, self.fps, self.pos = count, fps, 0
        self.reads = self.grabs = 0
        self.released = False

    def isOpened(self):
        return True

    def get(self, prop):
        return {rc.CAP_PROP_FPS: self.fps, rc.CAP_PROP_FRAME_COUNT: float(self.count)}.get(prop, 0.0)

    def set(self, prop, value):
        if prop == rc.CAP_PROP_POS_FRAMES:
            self.pos = int(value)
        return True

    def grab(self):
        if self.pos >= self.count:
            return False
        self.pos += 1
        self.grabs += 1
        return True

    def read(self):
        if self.pos >= self.count:
            return False, None
        frame = self.pos
        self.pos += 1
        self.reads += 1
        return True, frame

    def release(self):
        self.released = True


class Clock:
    def __init__(self, now=1000.0):
        self.now = now
        self.slept = []

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.slept.append(seconds)
        self.now += seconds


def source(count=10, fps=10.0, clock=None, **kw):
    clock = clock or Clock()
    return rc.VideoSource(FakeCapture(count, fps), clock=clock, sleep=clock.sleep, **kw), clock


class RealtimePacingTests(unittest.TestCase):
    def test_frames_come_at_clip_rate(self):
        src, clock = source()
        src.start()
        frames, times = [], []
        while len(frames) < 4:
            frame = src.read()
            if frame is not None:
                frames.append(frame)
                times.append(round(clock.now - 1000.0, 6))
        self.assertEqual(frames, [0, 1, 2, 3])
        self.assertEqual(times, [0.0, 0.1, 0.2, 0.3])

    def test_read_never_blocks_longer_than_max_wait(self):
        src, clock = source(fps=1.0, max_wait_s=0.1)
        src.start()
        self.assertEqual(src.read(), 0)
        self.assertIsNone(src.read())  # next frame is due in 1 s
        self.assertLessEqual(max(clock.slept), 0.1 + 1e-9)

    def test_slow_consumer_skips_to_the_frame_due_now(self):
        src, clock = source(count=20)
        src.start()
        self.assertEqual(src.read(), 0)
        clock.now += 0.55  # inference took 0.55 s
        self.assertEqual(src.read(), 5)  # like LatestImageOnly: frames 1-4 dropped
        self.assertEqual(src.skipped, 4)

    def test_eof_returns_none_forever_and_stays_alive(self):
        src, clock = source(count=3)
        src.start()
        got = [f for f in (src.read() for _ in range(40)) if f is not None]
        self.assertEqual(got, [0, 1, 2])
        self.assertTrue(src.ended)
        clock.now += 100
        self.assertIsNone(src.read())
        self.assertTrue(src.ended)

    def test_loop_rewinds_and_counts_loops(self):
        src, clock = source(count=3, loop=True)
        src.start()
        got = [f for f in (src.read() for _ in range(80)) if f is not None][:6]
        self.assertEqual(got, [0, 1, 2, 0, 1, 2])
        self.assertFalse(src.ended)
        self.assertGreaterEqual(src.loops, 1)

    def test_every_mode_processes_all_frames_without_waiting(self):
        src, clock = source(count=5, pacing="every")
        src.start()
        clock.now += 10  # a very slow consumer still gets every frame
        self.assertEqual([src.read() for _ in range(5)], [0, 1, 2, 3, 4])
        self.assertEqual(clock.slept, [])
        self.assertIsNone(src.read())
        self.assertTrue(src.ended)

    def test_rewind_after_reading_the_first_frame(self):
        src, clock = source(count=3)
        self.assertEqual(src.read(), 0)  # used for corner clicks
        src.rewind()
        clock.now += 30  # clicking took a while
        src.start()
        self.assertEqual(src.read(), 0)  # replay starts from the beginning, on time
        self.assertEqual(src.skipped, 0)

    def test_read_before_start_starts_implicitly(self):
        src, _ = source()
        self.assertEqual(src.read(), 0)


class PairedReplayTests(unittest.TestCase):
    def test_recorded_times_and_common_origin(self):
        """Clip B started recording 0.25 s after clip A; with a shared T0 it waits."""
        clock = Clock(now=50.0)
        a_times = [100.0 + 0.1 * i for i in range(10)]
        b_times = [100.25 + 0.1 * i for i in range(10)]
        a, _ = source(clock=clock, frame_times=a_times, origin=100.0)
        b, _ = source(clock=clock, frame_times=b_times, origin=100.0)
        a.start(t0=60.0)
        b.start(t0=60.0)
        self.assertIsNone(a.read())  # before T0
        clock.now = 60.0
        self.assertEqual(a.read(), 0)
        self.assertIsNone(b.read())  # b's first frame is 0.25 s later
        clock.now = 60.26
        self.assertEqual(b.read(), 0)
        self.assertEqual(a.read(), 2)  # a skipped to its frame due at 0.26 s

    def test_irregular_recorded_times_are_respected(self):
        times = [0.0, 0.1, 0.5, 0.6]
        src, clock = source(count=4, frame_times=times)
        src.start()
        self.assertEqual(src.read(), 0)
        self.assertEqual(src.read(), 1)
        clock.now += 0.2  # t = 0.3: frame 2 is not due until 0.5
        self.assertIsNone(src.read())

    def test_loop_is_refused_with_a_shared_origin(self):
        with self.assertRaisesRegex(ValueError, "loop"):
            source(frame_times=[0.0, 0.1], origin=0.0, loop=True)

    def test_frame_times_length_must_match_when_known(self):
        with self.assertRaisesRegex(ValueError, "frame times"):
            source(count=10, frame_times=[0.0, 0.1])


class SidecarTests(unittest.TestCase):
    def test_round_trip_and_pair_start(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = Path(d) / "a.frames.csv", Path(d) / "b.frames.csv"
            rc.write_frame_times(a, [(0, 10.5, 1.0, 111), (1, 10.6, 1.1, 222)])
            rc.write_frame_times(b, [(0, 10.4, 2.0, 333)])
            self.assertEqual(rc.load_frame_times(a), [10.5, 10.6])
            self.assertAlmostEqual(rc.pair_start([a, b]), 10.4)

    def test_sidecar_path_default(self):
        self.assertEqual(rc.sidecar_path("x/clip.mp4"), Path("x/clip.frames.csv"))

    def test_bad_sidecar_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            bad = Path(d) / "bad.frames.csv"
            bad.write_text("index,host_time\n0,1.0\n1,0.5\n")
            with self.assertRaisesRegex(ValueError, "increasing"):
                rc.load_frame_times(bad)


class CornersTests(unittest.TestCase):
    META = dict(camera="human", serial="40399455", frame_width=1900, frame_height=1200,
                click_width=950, click_height=600, plane_width_m=3.6, plane_height_m=2.25,
                order="TL,TR,BL,BR")

    def test_round_trip(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "sub" / "human.json"
            pts = [(1, 2), (3, 4), (5, 6), (7, 8)]
            rc.save_corners(path, pts, self.META)
            self.assertEqual(rc.load_corners(path, self.META), [[1.0, 2.0], [3.0, 4.0], [5.0, 6.0], [7.0, 8.0]])
            data = json.loads(path.read_text())
            self.assertIn("saved", data)

    def test_mismatch_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "c.json"
            rc.save_corners(path, [(0, 0)] * 4, self.META)
            for key, value in (("serial", "999"), ("frame_width", 1920), ("plane_height_m", 2.1),
                               ("order", "BL,BR,TR,TL")):
                with self.subTest(key=key):
                    with self.assertRaisesRegex(ValueError, key):
                        rc.load_corners(path, dict(self.META, **{key: value}))

    def test_empty_serial_in_video_mode_matches_anything(self):
        """A replay has no camera; the saved serial is kept but not compared."""
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "c.json"
            rc.save_corners(path, [(0, 0)] * 4, self.META)
            rc.load_corners(path, dict(self.META, serial=""))

    def test_need_exactly_four_points(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                rc.save_corners(Path(d) / "c.json", [(0, 0)] * 3, self.META)


class SourceConfigTests(unittest.TestCase):
    def test_parse_source_settings(self):
        cfg = rc.source_settings({"SOURCE": "video", "VIDEO_FILE": "/x/a.mp4", "VIDEO_LOOP": "1",
                                  "VIDEO_PACING": "every"})
        self.assertEqual((cfg.kind, cfg.video_file, cfg.loop, cfg.pacing), ("video", "/x/a.mp4", True, "every"))
        self.assertEqual(rc.source_settings({}).kind, "camera")
        for bad in ({"SOURCE": "disabled"}, {"SOURCE": "webcam"}, {"SOURCE": "video"},
                    {"SOURCE": "video", "VIDEO_FILE": "a", "VIDEO_PACING": "fast"},
                    {"SOURCE": "video", "VIDEO_FILE": "a", "REPLAY_T0": "abc"}):
            with self.subTest(env=bad):
                with self.assertRaises(RuntimeError):
                    rc.source_settings(bad)

    def test_paired_settings(self):
        cfg = rc.source_settings({"SOURCE": "video", "VIDEO_FILE": "a", "REPLAY_T0": "12.5",
                                  "REPLAY_PAIR_START": "3.0", "FRAME_TIMES": "a.csv"})
        self.assertEqual((cfg.t0, cfg.origin, cfg.frame_times), (12.5, 3.0, "a.csv"))


@unittest.skipIf(cv2 is None, "OpenCV required for the real-clip test")
class RealClipTests(unittest.TestCase):
    def test_generated_clip_replays_all_frames_in_order(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "clip.avi")
            writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 20.0, (64, 48))
            self.assertTrue(writer.isOpened())
            for i in range(6):
                writer.write(np.full((48, 64, 3), i * 40, np.uint8))
            writer.release()
            src = rc.open_video(path, pacing="every")
            self.assertEqual((src.width, src.height), (64, 48))
            self.assertAlmostEqual(src.fps, 20.0)
            levels = []
            while True:
                frame = src.read()
                if frame is None:
                    break
                levels.append(int(round(frame.mean() / 40)))
            src.close()
            self.assertEqual(levels, [0, 1, 2, 3, 4, 5])
            self.assertTrue(src.ended)

    def test_missing_file_is_an_error(self):
        with self.assertRaisesRegex(RuntimeError, "cannot open"):
            rc.open_video("/nonexistent/clip.mp4")


if __name__ == "__main__":
    unittest.main()
