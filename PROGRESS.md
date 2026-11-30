# Progress

Updated: 2026-11-30. Branch `cap-model-integration`, pushed to GitHub (merge c8b7819). The
real-robot work (tested from a copy of `d64fcb8` in `../Embodied_Intelligence_Project_tested/EI`)
was merged in from branch `real-robot-test`. The two-camera rig (owner_identity, rig_plane,
rig_record) and the single-camera follower now live side by side; they share the models.

Details:

- [progress/2026-11-30-owner-distance-and-ramp.md](progress/2026-11-30-owner-distance-and-ramp.md): camera owner distance, acceleration ramp.
- [progress/2026-11-30-coverage-and-turn-checks.md](progress/2026-11-30-coverage-and-turn-checks.md): review fixes.
- [progress/2026-11-29-relaxed-follower.md](progress/2026-11-29-relaxed-follower.md): constraints removed.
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
- **2026-11-30, code only:** review fixes as tunable parameters. Forward
  driving stops when the front LiDAR has too few usable bins (`min_front_coverage` 0.5,
  `max_front_gap_deg` 15°; NaN = unknown, `+inf` = clear). Turning needs a clear 0.30 m
  swept circle around the axle (`turn_clearance`; rear 150–230° arm sector ignored).
  Metric floor plane once `plane_width_m`/`plane_height_m` are set; the preview warns
  otherwise (`--require-metric` refuses). 336 tests OK, verify script and ROS smoke test OK.
- **2026-11-30, part 2:** owner distance from the camera
  (`/owner/distance`, metric plane only) sets the approach; the LiDAR keeps only the
  collision stops and is the fallback distance (`lidar_distance_fallback`). Speed-ups are
  ramped (`max_linear_accel` 0.25 m/s², `max_angular_accel` 1.5 rad/s²); stops are
  immediate. Persistent identity skipped (cap worn throughout). 351 tests OK, verify
  script and ROS smoke test OK.

## Next

1. Fix the robot base: check the Dynamixel/OpenCR connection, restart bringup, confirm
   fresh `/odom`, live `/scan` and a `/cmd_vel` subscriber. One step at a time.
2. Copy only `scripts/camera_lidar_follower.py` to the robot (it no longer needs
   `following_guard.py`). Dry run first (default output `/following/safe_cmd_vel`),
   then remap to `/cmd_vel`. Tune live with `ros2 param set`. Watch whether the NaN-heavy
   LDS-02 trips the coverage check, and whether the arm's returns block turns.
3. Measure the taped rectangle (A→B, A→D) and rerun `calibrate_floor.py --width W --height H`.
4. Run the camera preview on the laptop with
   `--floor-calibration rig/assets/human/floor.json --publish-steering` (`.venv-rig`).
5. Check forward following and the stop when the wearer leaves the view. Retune
   `following_distance` for the camera distance (sticker midpoint → feet).
6. Team review of the 2026-11-30 changes, then open the PR from `cap-model-integration` into `real-world-test`.
   From now on work in this repository, not in the `_tested` copy.

## Open issues

- Until the floor is calibrated there is no camera distance, so the follower falls back
  to "nearest LiDAR object ahead" and another person or object ahead stops the approach.
- The rotation check does not see the arm's rear blind sector (150–230°); obstacles
  hidden there are not checked.
- The floor rectangle is still not measured (`plane_width_m`/`plane_height_m` null), so
  steering is a direction signal until recalibrated; `steering_bias` is not validated.
- Use the WSL distro `Ubuntu-22.04` for ROS; the default `Ubuntu` has no ROS Humble.
- Domain 30 is shared with every default TurtleBot3; set `ROS_DOMAIN_ID=30` and
  `ROS_LOCALHOST_ONLY=0` explicitly on both machines for the robot.
- Older open items (calibration offsets, Python pins, ArUco test): see the 2026-11-23 file.
