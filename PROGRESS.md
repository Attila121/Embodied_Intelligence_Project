# Progress

Updated: 2026-11-29. Branch `cap-model-integration`, pushed up to c625941; 2305c15 (the
2026-11-23 camera fixes) and the merge are local only. The
real-robot work (tested from a copy of `d64fcb8` in `../Embodied_Intelligence_Project_tested/EI`)
was merged in from branch `real-robot-test`. The two-camera rig (owner_identity, rig_plane,
rig_record) and the single-camera follower now live side by side; they share the models.

Details:

- [progress/2026-11-29-relaxed-follower.md](progress/2026-11-29-relaxed-follower.md): constraints removed today.
- [progress/2026-11-26-real-robot.md](progress/2026-11-26-real-robot.md): full log of the floor tests.
- [progress/2026-11-23-before-robot.md](progress/2026-11-23-before-robot.md): earlier state and older open items.
- Test-day summary: [docs/REAL_ROBOT_TEST_2026-11-26.md](docs/REAL_ROBOT_TEST_2026-11-26.md).

## Done

- **2026-11-26, on the robot:** laptop–robot ROS link (WSL mirrored networking),
  teleop, Cartographer map, Basler camera, five-person detection, cap-wearer selection,
  robot/sticker tracking, camera steering signal. The robot turned toward the wearer
  (+21.5°) but never drove forward (front range 1.13 m < 1.3 m following distance).
  The base controller then crashed (Dynamixel "no status packet", exit -11).
- **2026-11-29, code only:** follower made standalone and much less strict. It reads
  LiDAR only in front (so the arm's rear blind spot no longer matters), turns and
  drives together, and defaults to 0.8 m following distance at 0.10 m/s and 0.6 rad/s.
  One ankle or the box bottom is enough, and positions outside the taped rectangle are
  allowed. Kept: stop on stale tracking/LiDAR, and a 0.35 m front stop (0 disables it).
  Simulation guard restored to `d64fcb8`. 205 tests pass; ROS smoke test OK.

## Next

1. Fix the robot base: check the Dynamixel/OpenCR connection, restart bringup, confirm
   fresh `/odom`, live `/scan` and a `/cmd_vel` subscriber. One step at a time.
2. Copy only `scripts/camera_lidar_follower.py` to the robot (it no longer needs
   `following_guard.py`). Dry run first (default output `/following/safe_cmd_vel`),
   then remap to `/cmd_vel`. Tune live with `ros2 param set`.
3. Run the camera preview on the laptop with
   `--floor-calibration rig/assets/human/floor.json --publish-steering` (`.venv-rig`).
4. Check forward following and the stop when the wearer leaves the view.
5. Push `cap-model-integration` and open the PR into `real-world-test` after team review.
   From now on work in this repository, not in the `_tested` copy.

## Open issues

- The front LiDAR distance is "nearest object ahead", not the owner. Another person
  or object ahead also stops the approach.
- With nothing ahead on the LiDAR, the robot follows the camera at full speed.
- Steering is a direction signal only: the floor rectangle is not measured
  (`plane_width_m`/`plane_height_m` are null), and `steering_bias` is not validated.
- Use the WSL distro `Ubuntu-22.04` for ROS; the default `Ubuntu` has no ROS Humble.
- Domain 30 is shared with every default TurtleBot3; set `ROS_DOMAIN_ID=30` and
  `ROS_LOCALHOST_ONLY=0` explicitly on both machines for the robot.
- Older open items (calibration offsets, Python pins, ArUco test): see the 2026-11-23 file.
