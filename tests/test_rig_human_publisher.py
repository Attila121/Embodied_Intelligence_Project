"""Human publisher processing with fake YOLO models (no camera, no ROS, no ultralytics)."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import rig_human_publisher as human

np = human.np


class Tensor:
    def __init__(self, value):
        self.value = np.asarray(value, dtype=np.float32)

    def cpu(self):
        return self

    def numpy(self):
        return self.value


class Boxes:
    def __init__(self, xyxy, conf):
        self.xyxy, self.conf = Tensor(np.reshape(xyxy, (-1, 4))), Tensor(conf)

    def __len__(self):
        return len(self.conf.value)


class Keypoints:
    def __init__(self, xy, conf):
        self.xy, self.conf = Tensor(np.reshape(xy, (-1, 17, 2))), Tensor(np.reshape(conf, (-1, 17)))


class Result:
    def __init__(self, boxes=None, keypoints=None):
        self.boxes, self.keypoints = boxes, keypoints


class ScriptedModel:
    """Returns one scripted Result per call."""

    def __init__(self, results):
        self.results, self.calls = list(results), []

    def __call__(self, frame, conf, verbose, imgsz=None):
        self.calls.append(conf)
        self.sizes = getattr(self, "sizes", []) + [imgsz]
        return [self.results.pop(0)]


def person(cx, top=300.0, ankles=True, conf=0.9):
    box = [cx - 80, top, cx + 80, top + 360]
    xy = np.zeros((17, 2), np.float32)  # Ultralytics' (0, 0) = invisible
    kc = np.zeros(17, np.float32)
    xy[0], kc[0] = (cx, top + 30), 0.9
    if ankles:
        xy[15], kc[15] = (cx - 20, top + 355), 0.9
        xy[16], kc[16] = (cx + 20, top + 355), 0.9
    return box, xy, kc, conf


def pose_frame(*people):
    if not people:
        return Result(Boxes(np.empty((0, 4)), []), Keypoints(np.empty((0, 17, 2)), np.empty((0, 17))))
    return Result(Boxes([p[0] for p in people], [p[3] for p in people]),
                  Keypoints([p[1] for p in people], [p[2] for p in people]))


def cap_frame(*centres):
    boxes = [[cx - 30, 290, cx + 30, 340] for cx in centres]
    return Result(Boxes(boxes if boxes else np.empty((0, 4)), [0.8] * len(boxes)))


@unittest.skipIf(np is None, "numpy/OpenCV required")
class HumanProcessorTests(unittest.TestCase):
    def run_frames(self, frames, hz=10.0):
        """frames: list of (people tuple, caps tuple); identity homography (pixels = metres)."""
        pose = ScriptedModel([pose_frame(*p) for p, _ in frames])
        cap = ScriptedModel([cap_frame(*c) for _, c in frames])
        processor = human.HumanProcessor(pose, cap, np.eye(3), cap_conf=0.3)
        results = [processor.process(None, i / hz) for i in range(len(frames))]
        return processor, results, pose, cap

    def test_owner_position_is_the_ankle_midpoint_after_acquisition(self):
        frames = [((person(500), person(1400)), (500,))] * 6
        _, results, pose, cap = self.run_frames(frames)
        self.assertIsNone(results[0].owner_pose)  # still pending
        x, y, _ = results[-1].owner_pose
        self.assertAlmostEqual(x, 500.0)
        self.assertAlmostEqual(y, 655.0)
        self.assertAlmostEqual(results[-1].stranger_pose[0], 1400.0)
        self.assertEqual(cap.calls[0], 0.3)
        self.assertEqual(pose.calls[0], human.POSE_CONF_THRES)

    def test_missing_owner_publishes_the_sentinel(self):
        frames = [((person(500), person(1400)), (500,))] * 5 + [((person(1400),), ())]
        _, results, _, _ = self.run_frames(frames)
        self.assertIsNotNone(results[-2].owner_pose)
        self.assertIsNone(results[-1].owner_pose)
        self.assertEqual(human.message_values(results[-1].owner_pose), human.INVALID_POSE)

    def test_cap_removed_keeps_publishing_the_tracked_owner(self):
        frames = [((person(500), person(1400)), (500,))] * 5
        frames += [((person(500 + 20 * i), person(1400)), ()) for i in range(1, 20)]
        _, results, _, _ = self.run_frames(frames)
        self.assertAlmostEqual(results[-1].owner_pose[0], 500 + 20 * 19)

    def test_owner_without_ankles_is_not_a_position(self):
        frames = [((person(500), person(1400)), (500,))] * 5 + [((person(500, ankles=False), person(1400)), (500,))]
        _, results, _, _ = self.run_frames(frames)
        self.assertIsNotNone(results[-1].identity.owner_detection)
        self.assertIsNone(results[-1].owner_pose)

    def test_low_confidence_people_are_dropped_and_at_most_two_kept(self):
        frames = [((person(300), person(900, conf=0.1), person(1300), person(1700, conf=0.5)), ())]
        _, results, _, _ = self.run_frames(frames)
        centres = sorted(float((b[0] + b[2]) / 2) for b in results[0].boxes)
        self.assertEqual(centres, [300.0, 1300.0])

    def test_empty_frame(self):
        _, results, _, _ = self.run_frames([((), ())])
        self.assertIsNone(results[0].owner_pose)
        self.assertIsNone(results[0].stranger_pose)

    def test_reset_forgets_the_owner(self):
        frames = [((person(500), person(1400)), (500,))] * 6 + [((person(500), person(1400)), ())]
        pose = ScriptedModel([pose_frame(*p) for p, _ in frames])
        cap = ScriptedModel([cap_frame(*c) for _, c in frames])
        processor = human.HumanProcessor(pose, cap, np.eye(3))
        for i in range(6):
            last = processor.process(None, i / 10)
        self.assertIsNotNone(last.owner_pose)
        processor.reset()
        self.assertIsNone(processor.process(None, 0.7).owner_pose)

    def test_cap_model_runs_every_nth_frame_and_owner_is_still_acquired(self):
        n = 9
        frames = [((person(500), person(1400)), (500,))] * n
        pose = ScriptedModel([pose_frame(*p) for p, _ in frames])
        cap = ScriptedModel([cap_frame(*c) for _, c in frames[::3]])  # only frames 0, 3, 6
        processor = human.HumanProcessor(pose, cap, np.eye(3), cap_every=3, pose_imgsz=480, cap_imgsz=640)
        results = [processor.process(None, i / 10) for i in range(n)]
        self.assertEqual(len(cap.calls), 3)
        self.assertEqual(pose.sizes, [480] * n)
        self.assertEqual(cap.sizes, [640] * 3)
        self.assertIsNotNone(results[6].owner_pose)
        self.assertAlmostEqual(results[-1].owner_pose[0], 500.0)
        self.assertEqual(len(results[1].cap_boxes), 0)  # not evaluated, nothing drawn

    def test_reset_restarts_the_cap_cadence(self):
        frames = [((person(500),), (500,))] * 4
        pose = ScriptedModel([pose_frame(*p) for p, _ in frames])
        cap = ScriptedModel([cap_frame(*c) for _, c in frames])
        processor = human.HumanProcessor(pose, cap, np.eye(3), cap_every=3)
        processor.process(None, 0.0)
        processor.process(None, 0.1)
        processor.reset()
        processor.process(None, 0.2)  # first frame after a reset evaluates the cap again
        self.assertEqual(len(cap.calls), 2)

    def test_speed_settings_from_env(self):
        self.assertEqual(human.speed_settings({}), (3, 480, 640))
        self.assertEqual(human.speed_settings({"CAP_EVERY_N": "1", "POSE_IMGSZ": "640", "CAP_IMGSZ": "480"}),
                         (1, 640, 480))
        for bad in ({"CAP_EVERY_N": "0"}, {"POSE_IMGSZ": "500"}, {"CAP_IMGSZ": "x"}):
            with self.assertRaises(RuntimeError):
                human.speed_settings(bad)

    def test_message_values(self):
        self.assertEqual(human.message_values((1, 2, 0.5)), (1.0, 2.0, 0.5))
        self.assertEqual(human.message_values(None), (9999.0, 9999.0, 0.0))


@unittest.skipIf(np is None, "numpy required")
class CornersMetaTests(unittest.TestCase):
    def test_meta_records_click_order_and_plane(self):
        meta = human.corners_meta("40399455", 1900, 1200, (3.6, 2.25))
        self.assertEqual(meta["order"], "TL,TR,BL,BR")
        self.assertEqual((meta["plane_width_m"], meta["plane_height_m"]), (3.6, 2.25))
        self.assertEqual(meta["camera"], "human")


if __name__ == "__main__":
    unittest.main()
