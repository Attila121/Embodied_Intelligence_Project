"""Real-model smoke test: the tracked checkpoints load and run (skipped without ultralytics).

The robot test uses one real overhead frame (tests/fixtures/robot_overhead_640x480.jpg:
undistorted and resized like the robot publisher does, from Haichen's
output_robot_not_moving.avi; a bystander is masked out). The detector must find the
robot and both stickers. No real frame with the red cap exists yet; record one with
scripts/rig_record.py and add a cap/owner test here.
"""

import os
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
os.environ.setdefault("YOLO_OFFLINE", "true")
os.environ.setdefault("YOLO_AUTOINSTALL", "false")

try:
    import cv2
    import numpy as np
    from ultralytics import YOLO
except ImportError:  # pragma: no cover
    YOLO = None

ASSETS = ROOT / "rig" / "assets"
FIXTURE = ROOT / "tests" / "fixtures" / "robot_overhead_640x480.jpg"
EXPECTED = {"human/pose.pt": ("pose", {0: "person"}), "human/cap.pt": ("detect", {0: "Cap"}),
            "robot/robot.pt": ("obb", {0: "robot"}), "robot/toy.pt": ("obb", {0: "toy"})}


@unittest.skipIf(YOLO is None, "ultralytics/OpenCV not installed (see rig/requirements-rig.txt)")
class ModelSmokeTests(unittest.TestCase):
    def test_each_model_loads_with_its_task_and_classes_and_runs(self):
        blank = np.zeros((480, 640, 3), np.uint8)
        for relative, (task, names) in EXPECTED.items():
            with self.subTest(model=relative):
                model = YOLO(str(ASSETS / relative))
                self.assertEqual(model.task, task)
                self.assertEqual(dict(model.names), names)
                model(blank, verbose=False)

    def test_robot_detector_finds_robot_and_stickers_on_a_real_frame(self):
        import rig_plane
        import rig_robot_publisher as robot

        frame = cv2.imread(str(FIXTURE))
        self.assertEqual(frame.shape, (480, 640, 3))
        H = rig_plane.plane_homography("robot", [[0, 480], [640, 480], [640, 0], [0, 0]], 3.60, 2.25)
        detector = robot.RobotDetector(YOLO(str(ASSETS / "robot" / "robot.pt")), H)
        pose, _ = detector.process(frame.copy())
        self.assertIsNotNone(pose, "robot or a sticker not found")
        x, y, theta = pose
        # The robot is in the top-middle of the image; with these image-corner clicks the
        # plane is the whole image, origin bottom-left, y up.
        self.assertTrue(1.0 < x < 2.0 and 1.7 < y < 2.25, pose)

    def test_pose_and_cap_models_report_nothing_on_an_empty_floor(self):
        empty = cv2.imread(str(FIXTURE))
        empty[:120, 280:400] = 0  # hide the robot too
        pose = YOLO(str(ASSETS / "human" / "pose.pt"))(empty, conf=0.25, verbose=False)[0]
        cap = YOLO(str(ASSETS / "human" / "cap.pt"))(empty, conf=0.30, verbose=False)[0]
        self.assertEqual(len(pose.boxes), 0)
        self.assertEqual(len(cap.boxes), 0)


if __name__ == "__main__":
    unittest.main()
