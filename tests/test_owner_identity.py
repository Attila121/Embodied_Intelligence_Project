"""Owner identity: tracking, cap evidence, hysteresis and the current-observation rule.

Synthetic people are 1900x1200 image boxes about 160x360 px. With the floor
rectangle 3.60 m wide, 1 m is about 500 px, so walking at 1 m/s moves a person
about 500 px/s.
"""

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

try:
    import numpy as np
except ImportError:  # pragma: no cover - Windows without numpy
    np = None

if np is not None:
    import owner_identity as oi


W, H = 160.0, 360.0


def person(cx, top=300.0, ankles=True):
    """Box xyxy and 17 keypoints (nose at the head, ankles at the bottom)."""
    box = np.array([cx - W / 2, top, cx + W / 2, top + H], dtype=np.float32)
    kps = np.full((17, 2), np.nan, dtype=np.float32)
    kps[oi.NOSE] = (cx, top + 30)
    if ankles:
        kps[oi.LEFT_ANKLE] = (cx - 20, top + H - 5)
        kps[oi.RIGHT_ANKLE] = (cx + 20, top + H - 5)
    return box, kps


def cap_on(cx, top=300.0):
    return np.array([cx - 30, top - 10, cx + 30, top + 40], dtype=np.float32)


def frame(people, caps=()):
    boxes = np.array([p[0] for p in people], dtype=np.float32).reshape(-1, 4)
    kps = np.array([p[1] for p in people], dtype=np.float32).reshape(-1, 17, 2)
    conf = np.full((len(people),), 0.9, dtype=np.float32)
    cap_boxes = np.array(list(caps), dtype=np.float32).reshape(-1, 4)
    cap_conf = np.full((len(cap_boxes),), 0.8, dtype=np.float32)
    return boxes, kps, conf, cap_boxes, cap_conf


class Runner:
    """Feeds frames at a fixed rate into one pipeline."""

    def __init__(self, hz, config=None):
        self.pipeline = oi.IdentityPipeline(config or oi.IdentityConfig())
        self.dt, self.t = 1.0 / hz, 0.0

    def step(self, people, caps=()):
        self.t += self.dt
        return self.pipeline.update(self.t, *frame(people, caps))

    def owner_x(self, result, people):
        """x centre of the detection currently published as owner, or None."""
        if result.owner_detection is None:
            return None
        box = people[result.owner_detection][0]
        return round(float((box[0] + box[2]) / 2), 1)


@unittest.skipIf(np is None, "numpy not installed")
class KeypointTests(unittest.TestCase):
    def test_zero_and_low_confidence_keypoints_become_nan(self):
        kxy = np.array([[[0.0, 0.0], [10.0, 20.0], [30.0, 40.0]]], dtype=np.float32)
        kconf = np.array([[0.9, 0.9, 0.1]], dtype=np.float32)
        out = oi.sanitize_keypoints(kxy, kconf, kpt_conf_thres=0.2)
        self.assertTrue(np.isnan(out[0, 0]).all())
        self.assertEqual(out[0, 1].tolist(), [10.0, 20.0])
        self.assertTrue(np.isnan(out[0, 2]).all())

    def test_keep_top_two_by_confidence(self):
        boxes = np.arange(12, dtype=np.float32).reshape(3, 4)
        kps = np.zeros((3, 17, 2), dtype=np.float32)
        conf = np.array([0.3, 0.9, 0.6], dtype=np.float32)
        b, _, c = oi.keep_top_two_people(boxes, kps, conf)
        self.assertEqual(c.tolist(), [np.float32(0.9), np.float32(0.6)])
        self.assertEqual(b[0].tolist(), boxes[1].tolist())


@unittest.skipIf(np is None, "numpy not installed")
class GroundPoseTests(unittest.TestCase):
    def test_identity_homography_midpoint_and_heading(self):
        kps = np.full((17, 2), np.nan, dtype=np.float32)
        kps[oi.LEFT_ANKLE] = (1.0, 2.0)
        kps[oi.RIGHT_ANKLE] = (2.0, 2.0)
        x, y, theta = oi.ground_pose_from_ankles(kps, np.eye(3))
        self.assertAlmostEqual(x, 1.5)
        self.assertAlmostEqual(y, 2.0)
        # side vector +x in the left-handed human plane: forward = (0, -1) -> -90 degrees
        self.assertAlmostEqual(theta, -math.pi / 2)

    def test_missing_ankle_gives_none(self):
        kps = np.full((17, 2), np.nan, dtype=np.float32)
        kps[oi.LEFT_ANKLE] = (1.0, 2.0)
        self.assertIsNone(oi.ground_pose_from_ankles(kps, np.eye(3)))

    def test_no_offset_and_no_bounds_rejection(self):
        """Contract D1: the publisher reports what it sees, even outside the rectangle."""
        kps = np.full((17, 2), np.nan, dtype=np.float32)
        kps[oi.LEFT_ANKLE] = (-0.3, 0.05)
        kps[oi.RIGHT_ANKLE] = (-0.1, 0.05)
        x, y, _ = oi.ground_pose_from_ankles(kps, np.eye(3))
        self.assertAlmostEqual(x, -0.2, places=5)
        self.assertAlmostEqual(y, 0.05, places=5)


@unittest.skipIf(np is None, "numpy not installed")
class IdentityTests(unittest.TestCase):
    def acquire(self, runner, cx=500.0, other=1400.0):
        people = [person(cx), person(other)]
        result = None
        for _ in range(20):
            result = runner.step(people, [cap_on(cx)])
            if result.owner_track is not None:
                break
        return result, people

    def test_acquire_needs_minimum_frames_and_time(self):
        cfg = oi.IdentityConfig()
        runner = Runner(15, cfg)
        people = [person(500), person(1400)]
        owners = [runner.step(people, [cap_on(500)]).owner_track for _ in range(6)]
        first = next(i for i, o in enumerate(owners) if o is not None)
        # 3 frames minimum and at least owner_acquire_s between first and confirming frame
        self.assertGreaterEqual(first + 1, cfg.owner_acquire_min_frames)
        self.assertGreaterEqual(first * runner.dt + 1e-9, cfg.owner_acquire_s)
        self.assertIsNotNone(owners[-1])

    def test_no_owner_without_cap(self):
        runner = Runner(10)
        people = [person(500), person(1400)]
        for _ in range(30):
            result = runner.step(people)
        self.assertIsNone(result.owner_track)
        self.assertIsNone(result.owner_detection)

    def test_cap_far_from_head_is_not_evidence(self):
        runner = Runner(10)
        people = [person(500)]
        for _ in range(30):
            result = runner.step(people, [cap_on(500, top=900)])  # cap at the feet
        self.assertIsNone(result.owner_track)

    def test_short_wrong_evidence_does_not_switch(self):
        runner = Runner(10)
        result, people = self.acquire(runner)
        owner = result.owner_track
        # cap appears on the stranger for less than the switch time
        frames = int(oi.IdentityConfig().owner_switch_s / runner.dt) - 1
        for _ in range(frames):
            result = runner.step(people, [cap_on(1400)])
            self.assertEqual(result.owner_track, owner)
        result = runner.step(people, [cap_on(500)])
        self.assertEqual(result.owner_track, owner)

    def test_sustained_evidence_switches(self):
        runner = Runner(10)
        result, people = self.acquire(runner)
        owner = result.owner_track
        for _ in range(30):
            result = runner.step(people, [cap_on(1400)])
        self.assertNotEqual(result.owner_track, owner)
        self.assertEqual(runner.owner_x(result, people), 1400.0)

    def test_switch_time_holds_at_low_rate(self):
        """Time-based thresholds: at 4 Hz the switch takes about owner_switch_s, not 3 s."""
        cfg = oi.IdentityConfig()
        runner = Runner(4, cfg)
        result, people = self.acquire(runner)
        owner = result.owner_track
        start = runner.t
        while result.owner_track == owner:
            result = runner.step(people, [cap_on(1400)])
            self.assertLess(runner.t - start, 2.0)
        self.assertLessEqual(runner.t - start, cfg.owner_switch_s + 2 * runner.dt + 1e-9)

    def test_alternating_evidence_does_not_flap(self):
        runner = Runner(10)
        result, people = self.acquire(runner)
        owner = result.owner_track
        for i in range(60):
            cap = cap_on(1400) if i % 2 else cap_on(500)
            result = runner.step(people, [cap])
            self.assertEqual(result.owner_track, owner)

    def test_cap_removed_keeps_following_tracked_owner(self):
        """R2: no cap any more, but the same tracked person stays the owner."""
        runner = Runner(10)
        result, _ = self.acquire(runner)
        owner = result.owner_track
        cx = 500.0
        for _ in range(50):  # walks right at 0.5 m/s, no cap
            cx += 25.0
            people = [person(cx), person(1600)]
            result = runner.step(people)
            self.assertEqual(result.owner_track, owner)
            self.assertEqual(runner.owner_x(result, people), cx)

    def test_owner_missed_frame_publishes_nothing_then_resumes(self):
        runner = Runner(10)
        result, people = self.acquire(runner)
        owner = result.owner_track
        result = runner.step([people[1]])  # owner not detected in this frame
        self.assertEqual(result.owner_track, owner)  # identity kept
        self.assertIsNone(result.owner_detection)     # but no valid position
        result = runner.step(people)
        self.assertEqual(result.owner_track, owner)
        self.assertEqual(runner.owner_x(result, people), 500.0)

    def test_owner_without_ankles_has_no_position(self):
        runner = Runner(10)
        result, _ = self.acquire(runner)
        people = [person(500, ankles=False), person(1400)]
        result = runner.step(people)
        self.assertIsNotNone(result.owner_detection)
        kps = people[result.owner_detection][1]
        self.assertIsNone(oi.ground_pose_from_ankles(kps, np.eye(3)))

    def test_disappearance_beyond_expiry_needs_cap_again(self):
        cfg = oi.IdentityConfig()
        runner = Runner(10, cfg)
        result, people = self.acquire(runner)
        old = result.owner_track
        for _ in range(int(cfg.track_max_missed_s / runner.dt) + 3):
            result = runner.step([people[1]])
        self.assertIsNone(result.owner_track)
        # the same person re-enters without a cap: new track, not the owner
        for _ in range(10):
            result = runner.step(people)
        self.assertIsNone(result.owner_track)
        self.assertNotIn(old, result.detection_to_track.values())
        for _ in range(10):
            result = runner.step(people, [cap_on(500)])
        self.assertIsNotNone(result.owner_track)

    def test_short_disappearance_keeps_identity(self):
        runner = Runner(10)
        result, people = self.acquire(runner)
        owner = result.owner_track
        for _ in range(8):  # 0.8 s occluded
            result = runner.step([people[1]])
        result = runner.step(people)  # back, no cap
        self.assertEqual(result.owner_track, owner)
        self.assertEqual(runner.owner_x(result, people), 500.0)

    def test_tracking_loss_ends_owner(self):
        runner = Runner(10)
        self.acquire(runner)
        for _ in range(40):
            result = runner.step([])
        self.assertIsNone(result.owner_track)
        self.assertIsNone(result.owner_detection)

    def crossing(self, hz, speed_px_s=500.0, occluded_frames=0, start=(200.0, 1700.0)):
        """Owner (cap) walks right, stranger walks left; they cross mid-image.

        Starting at 200/1700 px gives about 1.5 m of walking before they meet, so the
        velocity estimate has converged at every rate.
        """
        runner = Runner(hz)
        a, b = start
        result, _ = self.acquire(runner, a, b)
        owner = result.owner_track
        step = speed_px_s * runner.dt
        swapped_frames = 0
        hidden = 0
        while a < start[1] - 300.0:
            a, b = a + step, b - step
            overlap = abs(a - b) < W
            if overlap and hidden < occluded_frames:
                hidden += 1
                people = [person(b)]  # owner hidden behind the stranger
                result = runner.step(people)
                continue
            people = [person(a), person(b)]
            result = runner.step(people)  # no cap seen while crossing
            if result.owner_detection is not None and abs(runner.owner_x(result, people) - a) > 1.0:
                swapped_frames += 1
        return result, owner, swapped_frames, runner, (a, b)

    def test_crossing_keeps_ids_at_camera_rates(self):
        for hz in (4, 10, 15):
            with self.subTest(hz=hz):
                result, owner, swapped, _, _ = self.crossing(hz)
                self.assertEqual(swapped, 0)
                self.assertEqual(result.owner_track, owner)

    def test_crossing_straight_after_standing_still_at_4hz(self):
        """Known limit (same as Haichen's original): velocity starts at zero, so at 4 Hz
        a crossing that begins right after standing still mislabels at most one frame and
        then recovers. Higher rates do not."""
        _, owner, swapped, _, _ = self.crossing(4, start=(500.0, 1400.0))
        self.assertLessEqual(swapped, 1)
        for hz in (10, 15):
            _, _, swapped, _, _ = self.crossing(hz, start=(500.0, 1400.0))
            self.assertEqual(swapped, 0)

    def test_crossing_with_brief_occlusion_keeps_ids(self):
        result, owner, swapped, _, _ = self.crossing(10, occluded_frames=2)
        self.assertEqual(swapped, 0)
        self.assertEqual(result.owner_track, owner)

    def test_cap_evidence_corrects_a_track_swap(self):
        """Hysteresis does not prevent swaps; sustained cap evidence repairs one."""
        cfg = oi.IdentityConfig()
        runner = Runner(10, cfg)
        result, _ = self.acquire(runner, 900.0, 1100.0)
        # The two people trade places within one frame (a swap the tracker cannot see).
        people = [person(1100.0), person(900.0)]  # owner now at 1100 with the cap
        result = runner.step(people, [cap_on(1100.0)])
        self.assertEqual(runner.owner_x(result, people), 900.0)  # wrong person, by design
        start = runner.t
        while runner.owner_x(result, people) != 1100.0:
            result = runner.step(people, [cap_on(1100.0)])
            self.assertLess(runner.t - start, cfg.owner_switch_s + 0.5)

    def test_swap_without_cap_is_not_corrected(self):
        """Accepted R2 risk: after the cap is removed a swap persists (documented)."""
        runner = Runner(10)
        self.acquire(runner, 900.0, 1100.0)
        people = [person(1100.0), person(900.0)]
        for _ in range(30):
            result = runner.step(people)
        self.assertEqual(runner.owner_x(result, people), 900.0)

    def test_reset_clears_tracks_and_owner(self):
        runner = Runner(10)
        self.acquire(runner)
        runner.pipeline.reset()
        result = runner.step([person(500), person(1400)])
        self.assertIsNone(result.owner_track)
        self.assertEqual(sorted(result.detection_to_track.values()), [1, 2])

    def test_stranger_excludes_owner_and_pending(self):
        runner = Runner(10)
        people = [person(500), person(1400)]
        result = runner.step(people, [cap_on(500)])  # pending, not yet owner
        self.assertIsNone(result.owner_track)
        self.assertEqual(runner.owner_x(result, people), None)
        sx = (people[result.stranger_detection][0][0] + people[result.stranger_detection][0][2]) / 2
        self.assertEqual(float(sx), 1400.0)

    def test_frames_without_cap_inference_neither_confirm_nor_reset_pending(self):
        """CAP_EVERY_N: the cap model runs every 3rd frame; the others carry no evidence."""
        runner = Runner(10)
        people = [person(500), person(1400)]
        owners = []
        for i in range(15):
            runner.t += runner.dt
            boxes, kps, conf, caps, cap_conf = frame(people, [cap_on(500)])
            evaluated = i % 3 == 0
            result = runner.pipeline.update(runner.t, boxes, kps, conf,
                                            caps if evaluated else None,
                                            cap_conf if evaluated else None)
            owners.append(result.owner_track)
        # 3 evaluated frames (i = 0, 3, 6) are needed: acquired at i = 6, not before.
        self.assertTrue(all(o is None for o in owners[:6]))
        self.assertIsNotNone(owners[6])
        self.assertIsNotNone(owners[-1])

    def test_skipped_cap_frames_keep_the_owner_and_still_publish_positions(self):
        runner = Runner(10)
        result, people = self.acquire(runner)
        owner = result.owner_track
        boxes, kps, conf, _, _ = frame(people)
        result = runner.pipeline.update(runner.t + 0.1, boxes, kps, conf, None, None)
        self.assertEqual(result.owner_track, owner)
        self.assertEqual(runner.owner_x(result, people), 500.0)
        self.assertIsNone(result.owner_cap_index)

    def test_skipped_frames_do_not_count_towards_a_switch(self):
        cfg = oi.IdentityConfig()
        runner = Runner(10, cfg)
        result, people = self.acquire(runner)
        owner = result.owner_track
        boxes, kps, conf, caps, cap_conf = frame(people, [cap_on(1400)])
        t = runner.t
        # Plenty of time passes, but only 3 evaluated frames (< owner_switch_min_frames = 4).
        for i in range(30):
            t += 0.1
            evaluated = i % 10 == 0
            result = runner.pipeline.update(t, boxes, kps, conf, caps if evaluated else None,
                                            cap_conf if evaluated else None)
        self.assertEqual(result.owner_track, owner)

    def test_config_from_env(self):
        cfg = oi.IdentityConfig.from_env({"OWNER_SWITCH_S": "1.5", "TRACK_MAX_MISSED_S": "3"})
        self.assertEqual(cfg.owner_switch_s, 1.5)
        self.assertEqual(cfg.track_max_missed_s, 3.0)
        with self.assertRaises(ValueError):
            oi.IdentityConfig.from_env({"OWNER_SWITCH_S": "-1"})


if __name__ == "__main__":
    unittest.main()
