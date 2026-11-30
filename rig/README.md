# Real-camera rig (local dry run)

> **New here?** [docs/GUIDE.md](../docs/GUIDE.md) walks through everything in order: the
> detectors on clips and following in simulation at home, the class session, and the full
> run on the robot.

The rig runs Haichen's human/cap detector and robot detector on two overhead Basler
cameras, or on recorded clips. Their `Pose2D` streams go through the
[rig bridge](../docs/RIG_BRIDGE.md) into the same follower and guard as the simulation.

**This is a local dry run, not a hardware driving procedure.** `drive` stays false, so
guarded commands go only to `/following/safe_cmd_vel` and nothing commands a physical
robot. Driving a real robot also needs [docs/ROBOT.md](../docs/ROBOT.md) and the
"before driving" items in [docs/CLASS_TEST.md](../docs/CLASS_TEST.md).

```text
human camera/clip -> rig_human_publisher -> /owner_position ---\
                                                                 rig_bridge -> /owner/relative_position
robot camera/clip -> rig_robot_publisher -> /robot_position ---/             -> follower -> guard
```

## 1. Python environment

The models and calibration are **committed** under [assets/](assets/README.md), so a fresh
clone is complete. Install the Python packages listed in
[requirements-rig.txt](requirements-rig.txt) into a venv created with
`--system-site-packages` (rclpy comes from ROS Humble), then set `RIG_PYTHON` in `rig.env`.
Check the clone with:

```bash
bash scripts/check_fresh_checkout.sh            # or --worktree before committing
```

## 2. Configure

```bash
cp rig/rig.env.example rig/rig.env     # ignored by Git
```

Fill in the following:

- `RIG_ROS_DOMAIN_ID`: anything but 30, which is the simulation's.
- `RIG_PLANE_WIDTH_M` / `RIG_PLANE_HEIGHT_M`: the measured floor rectangle.
- One source per publisher, `HUMAN_SOURCE` and `ROBOT_SOURCE`:

| Source | Needs | Notes |
| --- | --- | --- |
| `camera` | `*_CAMERA_SERIAL` (two different cameras when both are cameras) | `pypylon` |
| `video` | `*_VIDEO_FILE` | Replayed in real time. No camera or pypylon needed. |
| `disabled` | – | That publisher is not started. A disabled human source keeps `/owner/visible` false. |

## 3. Check, then run

```bash
bash scripts/run_rig.sh --check   # validates everything, starts nothing
bash scripts/run_rig.sh           # enabled publishers + bridge/follower/guard
```

`--check` verifies:

- the tracked assets against `assets/manifest.json` (SHA-256)
- that model files are complete PyTorch archives
- that each calibration is usable and fits the frame size (see *Calibration* below)
- that each clip opens
- that `ultralytics` (and `pypylon` for camera sources) imports
- that the needed serials are set, distinct and attached

It checks the exact paths the publishers will receive. The launcher exports your
`rig.env` after sourcing ROS, so the rig never inherits the simulation's domain 30.

Each publisher asks for four floor corners the first time and saves them to
`rig/corners/<camera>.json` (Git-ignored). Later runs reuse them if the camera serial, frame
size, plane size and click order match. Delete the file to click again. Corner order is in
[RIG_BRIDGE.md](../docs/RIG_BRIDGE.md#calibrate-one-physical-rectangle):

- human: TL, TR, BL, BR = D, C, A, B
- robot: BL, BR, TR, TL = A, B, C, D

Ctrl+C stops everything (SIGINT, then SIGTERM, then SIGKILL, per process group). If any
process dies, the launcher reports which one and stops the rest.

## 4. Offline replay (no cameras)

To test the robot detector on a clip, put this in `rig/rig.env`:

```bash
HUMAN_SOURCE=disabled
ROBOT_SOURCE=video
ROBOT_VIDEO_FILE=/path/to/robot.mp4
ROBOT_CALIB_MODE=crop     # Haichen's older clips: 1920x1200 frames without a .meta.json
```

Replay behaviour:

- **Timing.** Frames are due at the clip's own times. When inference is slower, older
  frames are skipped, like the camera's `LatestImageOnly`. `RIG_VIDEO_PACING=every`
  processes every frame instead, for accuracy runs.
- **End of clip.** The publisher keeps running and publishes nothing. The bridge's 0.5 s
  timeout then turns `/owner/visible` false and the guarded command zero, so you can watch
  the chain stop. Ctrl+C ends the run.
- **Looping.** `*_VIDEO_LOOP=1` rewinds at the end and resets the tracker and owner
  identity. It is allowed only for single-clip replay.
- **Paired replay.** Set both sources to `video` with two clips from one `rig_record.py`
  session. Both corners files must already exist; replay each clip alone once to click
  them. Each clip's `.frames.csv` sidecar must also be present. Both publishers start
  together `RIG_REPLAY_DELAY_S` (default 20 s) after launch, and frames follow the
  recorded host times on one shared timeline.

## 5. Recording paired clips

```bash
python3 scripts/rig_record.py --human 40399455 --robot <robot serial> --seconds 90
```

This writes `recordings/<session>/{human,robot}.mp4`, plus a `.frames.csv` (per-frame host
and camera timestamps) and a `.meta.json` (serial, size, sensor offset, frame rate,
calibration hashes) for each. Both cameras run at the same frame rate (`--fps`, default 10).
At the end it reports the skew between the two clips. **Tolerance: ±50 ms on the 95th
percentile** (half a frame at 10 fps); the run exits 1 if that is exceeded.
`recordings/` is Git-ignored.

## 6. Acceptance checks on the real rig

```bash
ros2 topic hz /owner_position ; ros2 topic hz /robot_position   # aim for >= 4 Hz each while visible
ros2 topic echo /owner/relative_position ; ros2 topic echo /owner/visible
ros2 topic echo /following/cmd_vel     # what the follower wants (the guard output stays zero without a scan)
```

`/owner_position` is published on every processed frame: the owner's pose, or x = y = 9999
when there is no current observation. Rate checks therefore measure processing.

The bridge treats input older than 0.5 s as lost. A rate under about 4 Hz makes following
flicker. Both publishers log their measured rates every 5 s.

If the human rate is too low:

1. Raise `CAP_EVERY_N` (default 3).
2. Lower `POSE_IMGSZ` (default 480).
3. Use a machine with an NVIDIA GPU; Ultralytics uses CUDA automatically.

WSL runs at roughly half the native speed.

Cover the robot's stickers: `/robot_position` must stop and `/owner/visible` must go false
within about a second.

## Calibration and frame size

Each `assets/<camera>/calibration.json` records the image size, sensor ROI offset and
sensor size of its intrinsics. On these cameras Width/Height **crop** the sensor, so a
frame of another size taken at a known offset uses the same intrinsics with the principal
point shifted. This is exact, and it is applied automatically when the offset is known: a
live camera, or a clip with the recorder's `.meta.json`.

When the offset is unknown, `*_CALIB_MODE` decides:

- `strict` (default) refuses the frames.
- `crop` assumes offset 0.
- `scale` assumes the frames were resized.

The robot pair is **provisional**: a copy of the human camera's calibration. Recalibrate
it.

## Five-person camera preview

`scripts/camera_detection_preview.py` tests person poses and visible-cap association
without publishing ROS messages or recording video. It retains up to 30 detections;
the original human publisher above still trims its results to two people.

With the camera attached to WSL, the inference environment active, and the real
models in `rig/assets/human/`:

```bash
python scripts/camera_detection_preview.py --expected-people 5
```

Use `--pose-only` for an explicit people-only check. The combined preview requires
`pose.pt` and `cap.pt`; it never substitutes a different detector for missing cap
weights. Green labels show a current-frame owner candidate when a cap matches one
person's head region unambiguously. Missing caps, overlapping ambiguous matches,
or caps on multiple people leave the owner unknown. It does not maintain identity
through cap removal. Press Q or Esc to close the preview before opening the camera
in another application.

## What differs from Haichen's originals

Detection models, thresholds, sticker logic, cap-to-head association and owner hysteresis
are Haichen's. The originals stay untouched in the course folder. The human publisher is
based on `cap_pose_publisher_stable_identity.py`, its identity logic now lives in
[owner_identity.py](../scripts/owner_identity.py), and the robot publisher is based on
`send_pos_2.py`.

| Area | Original | Rig copy |
| --- | --- | --- |
| Paths | hardcoded `/home/haichen/...` | tracked `rig/assets/`, overridable in `rig.env` |
| Input | first or hardcoded camera | camera by serial (never guessed), a clip, or disabled |
| Plane | 3.60 x 2.255 (human) / 3.60 x 2.25 (robot), cm in robot | one measured W x H in metres for both, from `rig.env` |
| Human offset | subtract 0.20 m, drop anything outside the plane (loses a 20 cm band on two edges) | none in the publisher; one measured `human_offset_*_m` in the bridge; the field check happens once, in the bridge |
| Human heading | right-handed formula in a left-handed plane: reported backwards | corrected (found by `tests/test_rig_contract.py`; following does not use it) |
| Identity thresholds | frame counts (4 to acquire, 12 to switch, 30 to expire) | seconds with minimum frame counts (0.2 s / 0.7 s / 2.0 s), so 4 Hz and 15 Hz behave alike |
| Human speed | pose + cap model on every frame at 640 px (3.1 Hz on a laptop CPU) | cap model every `CAP_EVERY_N`=3rd frame, pose at `POSE_IMGSZ`=480, cap at `CAP_IMGSZ`=640 (5.7 Hz on the same CPU). Frames without cap inference carry no cap evidence, and minimum frame counts count only evaluated frames. |
| Corner clicks | any order accepted; a wrong order silently produced nonsense positions | refused if the shape is crossed or mirrored (an overhead camera never mirrors the floor); the window shows the expected order |
| Owner position | ankle midpoint of the owner track in the frame | same, but only from a detection in this frame (coasting tracks give 9999) |
| Robot tracking loss | republishes the last pose forever | publishes nothing |
| Failed grab | reuses the previous frame; result not released | skipped; every grab result released |
| Robot cadence | processes every 4th frame | every frame (`PROCESS_EVERY_N`), toy every 4th (`TOY_EVERY_N`) |
| Calibration | silently skipped if missing; size never checked | required; frame size checked against `calibration.json` |
| Corners | clicked every run | saved and reused per camera/size/plane |

## Verified so far, and not yet

Verified on Windows with the pinned packages:

- All four tracked models load and run.
- On a real overhead frame from Haichen's clip, the robot detector finds the robot and
  both stickers.
- The pipeline logic, replay timing, corners, calibration rules, recorder and launcher
  contract are covered by tests (cameras and the live YOLO calls are faked).

Not verified yet:

- any Basler camera
- the ROS/WSL run
- the cap model on a real frame with the cap; no such clip exists yet, so record one
- real publish rates
- the corner calibration
- the 0.20 m offset question
