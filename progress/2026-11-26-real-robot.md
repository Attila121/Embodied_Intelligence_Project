# 2026-11-26: real robot and camera session

Moved here verbatim from PROGRESS.md on 2026-11-29. Newest part first. Summary of
changes and results: [docs/REAL_ROBOT_TEST_2026-11-26.md](../docs/REAL_ROBOT_TEST_2026-11-26.md).

## 2026-11-26 — Live cap-wearer following

**Latest result:** The robot turned toward the cap wearer on the floor. Odometry
recorded +21.5° net rotation (23.2° total) and 0.000 m translation. Forward
following remains unverified. The base controller lost motor communication
during the run and needs attention before the next floor test.

- Reused the single Basler camera and [saved floor calibration](../rig/assets/human/floor.json).
  The camera preview ran at about 5 fps and published `/owner/visible` and
  `/owner/steering_error`. A valid target requires a unique cap wearer, visible
  ankles, and both robot stickers. The red sticker marks the robot's front.
- The original turning check rejected 30 of 30 live scans. The largest rear
  gap measured 35.6°. The [updated follower](../scripts/camera_lidar_follower.py)
  tolerates missing rays in the known rear sector (150–230°) during motion and
  checks measured obstacles within 0.30 m when pivoting in place. Forward
  approach still uses the nearest front LiDAR return with a 1.3 m following
  distance. Speed caps were 0.03 m/s forward and 0.20 rad/s turning.
- With motors disconnected from its output, the updated follower produced 268
  turn commands and 202 stop commands on live camera and LiDAR data. All 22
  [guard tests](../tests/test_following_guard.py) passed, including the new pivot
  regression test.
- Ran the updated follower onboard with `allow_automatic_turns:=true` and its
  guarded output remapped to `/cmd_vel`. The 45-second run recorded 310 turn
  commands, 552 stop commands, and zero forward commands. The front range
  measured 1.13–1.15 m after the run.
- The robot's `ros2_control_node` logged Dynamixel `There is no status packet!`
  and `Can't control wheels` errors, then exited with code `-11` after
  `stack smashing detected`. Its launch log on the robot is
  `~/.ros/log/2026-11-26-13-10-57-533941-ubuntu-1112/launch.log`. LiDAR and camera
  messages were still arriving, but `/odom` had no publisher. The retry stopped
  before motion. The follower, camera, and temporary SSH session were closed,
  and the last motor-topic check showed zero publishers.

**Resume here.** Check the robot's motor communication and restore the base
controller. Verify fresh `/odom`, live `/scan`, and the base subscription to
`/cmd_vel` before enabling motion. Use ROS domain 30 and `ROS_LOCALHOST_ONLY=0`
on both machines. Run `scripts/camera_detection_preview.py` with
`--floor-calibration rig/assets/human/floor.json --publish-steering` from this
project using the workspace `.venv-rig`. Reuse the saved calibration if the
camera mount and capture settings still match. Use the current local copies of
`scripts/camera_lidar_follower.py` and `scripts/following_guard.py` together
onboard. The last trial staged them in `/tmp/ei-cap-follow.RaPW8K`. Once the
base is healthy, repeat with the wearer in view and more than 1.3 m of front
clearance, then check odometry for forward travel and verify stopping on
tracking loss.

## 2026-11-26: physical robot and camera session

- This computer is Windows 11 with WSL Ubuntu 22.04. `src/EI` is an extracted
  project copy without Git metadata; some newer rig files mentioned in the older
  notes below are absent. Do not assume its source matches that branch.
- Base-only bringup and supervised SSH keyboard teleop worked on the real Waffle
  Pi. The robot moved manually. `/scan` remained approximately 7 Hz.
- Laptop ROS delivery works after enabling WSL mirrored networking and adding the
  `EI-ROS2-Domain30-Robot-WSL` Hyper-V firewall rule: inbound UDP 14900-15149,
  limited to robot address 192.168.0.101. Real `/scan`, `/odom` and TF were received.
- `slam_toolbox` with its installed defaults returned an empty map; raw LDS-02
  scans varied between 320 and 324 readings and produced a count-mismatch warning.
  Switched to laptop TurtleBot3 Cartographer with `use_sim_time:=false`. A nonempty
  occupancy grid was verified at 0.05 m/cell; the user confirmed map growth during
  manual driving. Scan-timing warnings remain; mapping accuracy is not quantified.
- Saved map: `maps/robot_20261126_124234/map.yaml` and `map.pgm` (117 x 126 cells).
- Basler 40399455 (`a2A1920-160ucBAS`) is attached via usbipd-win 5.3.0 on USB bus
  1-18, with a 5 Gb/s USB link. A serial-specific access rule is installed at
  `/etc/udev/rules.d/69-ei-basler-camera.rules`. Camera acquisition passed 20/20
  frames at a 10 fps setting, 1920 x 1200, ROI offset (8,8). Raw preview worked.
- Created workspace `.venv-rig` with pypylon 26.10, CPU PyTorch 2.7.1,
  torchvision 0.22.1, Ultralytics 8.4.219, NumPy 1.26.4 and OpenCV 4.11.0.
  Replaced the incomplete desktop pose checkpoint with official YOLO11s pose
  weights at `rig/assets/human/pose.pt`.
- Added `scripts/camera_detection_preview.py`: no ROS output or recording; keeps
  up to 30 person detections. Live smoke test detected all five people; the live
  count also reached six, so false positives/other people need visual checking.
  Cap association requires a unique head-region match and clears when ambiguous
  or absent. Synthetic checks cover the fifth person, missing caps, multiple cap
  wearers, a cap below head height and overlapping ambiguous heads.
- User supplied `cap_detection/`; validated its `cap_detection/best.pt` (class 0:
  `Cap`) and copied it to `rig/assets/human/cap.pt`. SHA-256:
  `d8589ec881706917c605bf3db71b87829bdef5b840b420580d4a76802fdf1a95`.
  The combined live preview reported five people, one cap and an owner candidate,
  at approximately 6-7 fps after warmup. Other frames reported unknown when no cap
  or no unique match was available. User confirmed the correct cap wearer receives
  the green owner-candidate label, removing the cap below waist level clears the
  label, and wearing it again reacquires the correct person. Combined inference
  settled around 7.6 fps. Crowd crossing/occlusion tests remain open. No ROS output
  or driving.
- The original human publisher still limits results to two people. The rig
  environment still references the previous laptop; the full two-camera rig,
  measured floor calibration and physical following remain open.

### Following attempt and stop / handoff

- User confirmed one camera sees the owner's feet and robot red/green stickers.
  Red sticker is physical front. Only one camera is attached.
- Added `scripts/calibrate_floor.py`. User saved four image corners in
  `rig/assets/human/floor.json`: 1920 x 1200, offset (8,8), undistorted image.
  Metric width/height are null/unknown. Do not interpret normalized coordinates
  or the camera's steering-error magnitude as metric position or physical bearing.
- Added `scripts/single_camera_geometry.py`; extended the detection preview with
  `--floor-calibration ... --publish-steering`. Uses a robot OBB model plus both
  stickers and the owner's visible ankles; publishes `/owner/steering_error`
  and `/owner/visible`. It does not publish velocity. Robot weights copied from
  supplied `cap_detection/.../my_robot_pkg_/models/robot_test.pt` to
  `rig/assets/robot/robot.pt`. Live robot tracking and valid steering were observed.
- Added `scripts/camera_lidar_follower.py`, importing `CommandGate` from
  `following_guard.py`. Default output `/following/safe_cmd_vel`; actual robot
  output was explicitly enabled by remapping it to `/cmd_vel` at user request.
  Maximum forward speed 0.03 m/s, default front clearance 1.3 m, vision timeout
  0.4 s, scan timeout 0.6 s. LiDAR range is the nearest front object, not a verified
  owner-specific distance. This is a straight-line prototype, not full navigation.
- LDS-02 raw scans have isolated NaN bins AND large rear unknown sectors (~19 and
  ~37 degrees). User confirmed the arm/base blocks that area. The new controller
  fills only <=2-bin / <=3-degree gaps with the smaller finite adjacent range.
  For straight forward motion only, it excludes NaN rays at 150..230 degrees;
  finite rear obstacles remain checked. Large unknown front sectors still stop.
  Automatic turning is disabled; do not enable blind turning to bypass the guard.
- 21 existing guard tests passed. Synthetic camera geometry tests covered steering
  sign/alignment, missing ankles and missing robot. Additional checks covered gap
  filling, unchanged raw data, preservation of obstacles, rear-mask isolation and
  rejection of wider front gaps. These are not a physical following validation.
- Hardware-output monitor saw exactly one `/cmd_vel` publisher, but only zero
  velocities: visible target, camera error ~+0.266, front clearance ~1.98 m.
  A `steering_bias` ROS parameter was added to the controller after the user said
  the robot faced the owner. Attempt to capture a stable alignment reference
  failed for insufficient valid samples. No bias was applied or validated, and
  the last hardware process predated that source edit. Do not blindly zero an
  arbitrary steering value or relax alignment limits. Check marker geometry,
  feet visibility, ROI, image distortion/parallax and actual forward alignment.
- Unattended SSH authentication fails (password needed in the user's own terminal).
  The follower ran on the LAPTOP, not on the robot. No follower files were deployed
  onboard. A laptop/network failure cannot rely on this laptop node to deliver
  a stop; onboard guarding or verified base command-loss stopping remains needed.
- User requested STOP and continuation in another chat. Sent SIGINT to both
  follower instances and the camera tracking process, then explicitly published
  a zero Twist on `/cmd_vel`. No nonzero hardware motion was observed by our
  monitor; user has not confirmed physical following. Bringup and older laptop
  Cartographer/RViz processes may still run. Resume with read-only state checks.

### Supervised retry with saved calibration

- The camera detected the cap wearer and both stickers. The first laptop dry
  run observed 306 zero commands with a front LiDAR return at 1.74–1.91 m
  and camera steering outside the alignment limit. Later, as the wearer
  crossed the projected heading line, the dry run briefly produced forward
  commands. The preview now extends the cyan sticker heading line to guide
  positioning.
- The user authenticated locally over SSH. The existing follower ran on the
  robot with live camera and LiDAR inputs and reverted to a tracking-loss
  stop when the preview ended. Two bounded onboard hardware trials waited for
  steady alignment and sent no motor commands. Physical following and
  command-loss stopping from motion remain unverified.
- All 45 live scans in the turning check failed the existing guard. The
  largest continuous unobserved rear sector was 36.4 degrees. Automatic
  turning stayed disabled. The saved calibration, steering bias, and existing
  guard limits were used as-is. All 21 guard tests passed.

