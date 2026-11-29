# Real robot and camera test, 2026-11-26

> **Note (2026-11-29):** this describes the code as it ran on 2026-11-26. Since then
> the follower's constraints have been loosened; see
> [progress/2026-11-29-relaxed-follower.md](../progress/2026-11-29-relaxed-follower.md).

What we changed for the in-person test with the TurtleBot3 Waffle Pi and the Basler
camera, and what happened. The sources are the code in this folder, compared against
the Git repository, and the session log in [PROGRESS.md](../PROGRESS.md).

## Summary

- **Worked:** laptop–robot ROS communication, manual teleop, a saved Cartographer
  map, live Basler capture, detection of all five people, correct identification of
  the cap wearer (including losing and reacquiring them when the cap was removed),
  robot and sticker tracking, and a camera-based steering signal.
- **Partly worked:** the robot turned toward the cap wearer by itself. Odometry
  recorded +21.5° net rotation (23.2° total).
- **Not achieved:** forward following. The robot recorded 0.000 m of translation and
  the follower sent no forward commands.
- **Blocking problem:** during the last run the robot's base controller lost
  communication with the wheel motors and crashed. This has to be fixed before the
  next floor test.

## Which code version was tested

This folder was **not** made from the latest branch. It is commit `d64fcb8`
(2026-11-12, "Add obstacle-aware following demo, real-camera rig and class test plan")
plus the changes below. The newer `cap-model-integration` branch
(`Embodied_Intelligence_Project_following`, commits `b5ea0a9` and `17e89ef`) was
**not** used. That means `owner_identity.py`, `rig_plane.py`, `rig_record.py`,
`rig/assets/manifest.json` and that branch's calibration and fps fixes were absent
during the test. The test code went its own way: a single-camera pipeline instead
of the two-camera rig.

## Changes

### New scripts

| File | Purpose |
| --- | --- |
| [scripts/camera_detection_preview.py](../scripts/camera_detection_preview.py) | Live Basler preview using YOLO11s pose and the cap detector. Keeps up to 30 people (the old human publisher kept only 2). A person is the owner candidate only if a cap matches their head region and no one else's; otherwise the owner stays unknown. With `--floor-calibration … --publish-steering` it also runs the robot detector and publishes `/owner/visible` (Bool) and `/owner/steering_error` (Float64). It never publishes velocities. It draws the sticker heading line (cyan) to help with positioning. |
| [scripts/calibrate_floor.py](../scripts/calibrate_floor.py) | Click four floor corners A, B, C, D on the undistorted image and save them to `rig/assets/human/floor.json`. Checks that the corner order forms a convex polygon. Never publishes commands. |
| [scripts/single_camera_geometry.py](../scripts/single_camera_geometry.py) | Projects the owner's ankles and the robot's green and red stickers onto the floor plane with a homography. Returns the angle between the robot's heading (green → red, red = front) and the direction to the owner. The coordinates are normalized, not metres, so this is a steering signal, not a calibrated bearing. Returns nothing if the ankles or stickers are missing or outside the floor area. |
| [scripts/camera_lidar_follower.py](../scripts/camera_lidar_follower.py) | ROS node combining the camera steering error with LiDAR. If the robot is misaligned by more than 0.06 rad it turns in place (only with `allow_automatic_turns:=true`); otherwise it drives forward until the nearest front LiDAR return (±20°) is at 1.3 m. Limits: 0.03 m/s forward, 0.20 rad/s turning. Stops if vision data is older than 0.4 s or the scan is older than 0.6 s. Every command goes through `CommandGate` from `following_guard.py`. Default output is `/following/safe_cmd_vel`; on the robot it was remapped to `/cmd_vel`. Also has a `steering_bias` parameter (left at 0, never validated). |

LiDAR handling in the follower (`guarded_scan`): the LDS-02 reports empty angles
as NaN. Gaps of at most 2 bins / 3° are filled with the **smaller** neighbouring
range, so a gap is never treated as free space. While the robot moves, missing rays
in the rear sector 150–230°, where the arm/base blocks the LiDAR, are ignored. Real
obstacles measured there are still checked. Larger unknown gaps anywhere else still
stop the robot.

### Modified files

- [scripts/following_guard.py](../scripts/following_guard.py): new keyword option
  `pivot_body_clearance_only` (default `False`, so the old behaviour is unchanged).
  When it is on, a pure turn in place (linear = 0) only needs the 0.30 m body
  clearance instead of the 0.55 m stop distance. The follower turns it on.
- [tests/test_following_guard.py](../tests/test_following_guard.py): new test
  `test_pivot_can_use_footprint_clearance_only`. A turn in place is allowed with an
  obstacle at 0.40 m and blocked at 0.25 m. A curved forward move is still blocked.
- [rig/README.md](../rig/README.md): new section "Five-person camera preview".

### New data and models (not code)

- `rig/assets/human/pose.pt`: official YOLO11s pose weights. They replaced an
  incomplete pose checkpoint.
- `rig/assets/human/cap.pt`: copy of the team's `cap_detection/cap_detection/best.pt`
  (class 0 = `Cap`). SHA-256 `d8589ec881706917c605bf3db71b87829bdef5b840b420580d4a76802fdf1a95`.
- `rig/assets/robot/robot.pt`: robot OBB detector, copied from
  `cap_detection/.../my_robot_pkg_/models/robot_test.pt`.
- `rig/assets/human/camera_matrix.npy`, `distortion_coefficients.npy`: camera intrinsics.
- `rig/assets/human/floor.json`: saved floor corners. Camera 40399455, 1920 × 1200,
  ROI offset (8, 8), undistorted. Width and height in metres are **not measured**
  (`null`).
- `maps/robot_20261126_124234/`: Cartographer map, 117 × 126 cells at 0.05 m/cell.
- `cap_detection/`: the team's cap detection ROS package, copied in as supplied.
- `rig/rig.env`: one camera live (human camera 40399455), robot camera disabled.

### Setup changes (on the laptop, not in the repository)

- WSL **mirrored networking** plus a Hyper-V firewall rule
  `EI-ROS2-Domain30-Robot-WSL`: inbound UDP 14900–15149, only from the robot
  (192.168.0.101). This laptop runs Windows 11; the earlier Windows 10 laptop could
  not do ROS discovery with the robot at all.
- Basler camera shared into WSL with usbipd-win 5.3.0 (bus 1-18, 5 Gb/s link). A
  udev rule for this camera's serial number: `/etc/udev/rules.d/69-ei-basler-camera.rules`.
- Python environment `.venv-rig`: pypylon 26.10, PyTorch 2.7.1 (CPU), torchvision
  0.22.1, Ultralytics 8.4.219, NumPy 1.26.4, OpenCV 4.11.0.
- Robot: base-only bringup (`turtlebot3_bringup robot.launch.py`,
  `TURTLEBOT3_MODEL=waffle_pi`, `LDS_MODEL=LDS-02`), ROS domain 30,
  `ROS_LOCALHOST_ONLY=0`. Nothing was installed on the robot. The follower files were
  only copied to a temporary folder (`/tmp/ei-cap-follow.RaPW8K`).

## Results, in order

### 1. Network, teleop, mapping

- The laptop received real `/scan`, `/odom` and TF from the robot. `/scan` ran at
  about 7 Hz.
- Supervised keyboard teleop over SSH moved the robot.
- `slam_toolbox` with its default settings produced an **empty map**: LDS-02 scans
  contain 320–324 readings, which triggered a count-mismatch warning. We switched to
  TurtleBot3 Cartographer on the laptop (`use_sim_time:=false`). The map grew while
  we drove manually, and the result was saved (see above). Scan-timing warnings
  remained, and we did not measure the map's accuracy.

### 2. Camera and detection

- Capture: 20 of 20 frames at a 10 fps setting, 1920 × 1200.
- Pose model alone: all five people detected. The count sometimes reached six, so
  false positives are possible.
- Pose and cap together: about 6–7 fps after warmup, settling around 7.6 fps. The
  correct cap wearer got the green owner label. Removing the cap below waist height
  cleared the label; putting it back on reacquired the same person.
- With floor calibration and the robot detector on, the preview ran at about 5 fps.
  It tracked the robot and both stickers, and the steering error was valid when the
  owner's ankles were visible.
- Not tested: people crossing or blocking each other.

### 3. Following attempts

1. **Laptop dry run, turning disabled:** only zero commands. The robot was
   misaligned (camera error about +0.27) and the front clearance was about 1.98 m.
   Calibrating a steering bias failed because there were too few valid samples; no
   bias was applied.
2. **Retry with the saved calibration:** 306 zero commands. Brief forward commands
   appeared only when the wearer crossed the projected heading line. On the robot,
   two time-limited hardware trials sent no motor commands. When the preview was
   closed, the follower correctly stopped because tracking was lost.
3. **Why turning was blocked:** the original guard rejected every live scan in the
   turning check (45 of 45, later 30 of 30). The robot's own arm/base hides a rear
   sector of 35.6–36.4° from the LiDAR. This led to the rear-sector exception and
   the body-clearance-only pivot described above.
4. **Dry run of the updated follower (motors not connected to its output):** 268
   turn commands and 202 stop commands on live camera and LiDAR data. 22 of 22 guard
   tests passed.
5. **Final hardware run (follower on the robot, `allow_automatic_turns:=true`,
   output remapped to `/cmd_vel`, 45 s):**
   - 310 turn commands, 552 stop commands, **0 forward commands**.
   - Odometry: **+21.5° net rotation** (23.2° total), **0.000 m translation**.
   - Front range after the run: 1.13–1.15 m, which is below the 1.3 m following
     distance. That explains why it never drove forward.

### 4. Base controller failure (needs fixing before the next test)

During the final run the robot's `ros2_control_node` logged Dynamixel
`There is no status packet!` and `Can't control wheels`. It then exited with code
`-11` after `stack smashing detected`. LiDAR and camera data kept arriving, but
`/odom` had no publisher. The retry stopped before any motion. The follower, the
camera process and the SSH session were closed. The last check showed no publishers
on the motor topics.

Robot log: `~/.ros/log/2026-11-26-13-10-57-533941-ubuntu-1112/launch.log`.

## Not verified

- Forward following, and stopping on tracking loss **while the robot is moving**.
- A metric floor plane: the rectangle was never measured, so steering is only a
  direction signal.
- The steering bias: the parameter exists but is 0 and was never validated.
- Map accuracy.
- Crowds: people crossing or occluding each other.
- The front LiDAR distance is "nearest object in front", not necessarily the owner.
  Another person in front also stops the approach.
- Re-checked on 2026-11-29: `python3 -m unittest tests.test_following_guard`
  (WSL Ubuntu-22.04, ROS Humble) ran 22 tests, all passing. These are guard logic
  tests only; they do not test the follower node, the camera scripts or the hardware.

## Next steps

1. Fix the base: check the Dynamixel/OpenCR connection and cabling, restart bringup,
   and confirm fresh `/odom`, live `/scan`, and that the base subscribes to `/cmd_vel`.
2. Repeat the following test with **more than 1.3 m of clear space** in front of the
   robot. Check odometry for forward travel and confirm the robot stops when tracking
   is lost.
3. Measure the taped floor rectangle and fill in `plane_width_m` / `plane_height_m`.
4. Merge this test code with the `cap-model-integration` branch. The two have
   diverged, and this copy has no Git metadata. Remove the Windows
   `*:Zone.Identifier` files before committing.
