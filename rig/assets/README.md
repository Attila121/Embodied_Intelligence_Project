# Rig assets (tracked)

These models and calibration files are committed so that a fresh clone runs the rig
with no files from outside the repository. The machine-readable record, with SHA-256
hashes, is [manifest.json](manifest.json). Check it with
`python3 scripts/check_rig_assets.py --manifest rig/assets/manifest.json`, which
`run_rig.sh --check` does too.

| File | What it is | Original in Haichen's `cap_detection` | Saved with Ultralytics |
| --- | --- | --- | --- |
| `human/pose.pt` | YOLO11s pose (COCO, 17 keypoints) | `cap_detection/yolo11s-pose.pt` | 8.2.100 |
| `human/cap.pt` | YOLO11s detector, one class `Cap` | `cap_detection/best.pt` | 8.3.40 |
| `human/camera_matrix.npy`, `human/distortion_coefficients.npy` | Human-camera intrinsics | `cap_Detection/src/basler_yolo_node/` | – |
| `robot/robot.pt` | YOLO11n-OBB, one class `robot` | `my_robot_pkg_/models/robot_test.pt` | 8.3.204 |
| `robot/toy.pt` (optional) | YOLO11n-OBB, one class `toy` | `my_robot_pkg_/models/best (4).pt` | 8.3.203 |
| `robot/camera_matrix.npy`, `robot/distortion_coefficients.npy` | **Provisional** robot-camera intrinsics | `my_robot_pkg_/media/` | – |

Notes:

- The pose copy in `cap_Detection/src/basler_yolo_node/yolo11s-pose.pt` is truncated
  (18 MiB, not a valid archive). Do not use it.
- The models were saved by Ultralytics 8.2.100-8.3.204 but all load and run with the
  pinned 8.3.0 (verified by `tests/test_rig_models_smoke.py`; see
  [../requirements-rig.txt](../requirements-rig.txt)).
- **The two calibration pairs are byte-identical.** Both come from camera 40399455 (the
  human camera). `robot/calibration.json` marks the robot pair as provisional. Recalibrate
  the robot camera, then replace the two `.npy` files and update `calibration.json` and
  the hashes in `manifest.json`.
- Each `calibration.json` records the camera serial, the image size and sensor ROI offset
  the intrinsics belong to, and the sensor size (1920x1200). On these cameras
  Width/Height **crop** the sensor, so a 1920x1200 frame at offset 0 uses the same
  intrinsics as the calibrated 1900x1200 one. A different size is accepted only when its
  offset is known (live camera, or a clip recorded by `rig_record.py`), or with
  `HUMAN_CALIB_MODE`/`ROBOT_CALIB_MODE` set to `crop` or `scale` (see
  [../README.md](../README.md)).

You can still point the launcher at other files with the `HUMAN_*`/`ROBOT_*` overrides in
`rig/rig.env`. The manifest check then applies only to the files it lists.
