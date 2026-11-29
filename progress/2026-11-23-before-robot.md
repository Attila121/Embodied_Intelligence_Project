# 2026-11-23 and earlier: state before the real robot session

Moved here verbatim from PROGRESS.md on 2026-11-29. Written on the older laptop for the
`cap-model-integration` branch; some files it names are not in this folder.

Updated: 2026-11-23. Branch: `cap-model-integration` (from `real-world-test`), pushed up to
17e89ef. No pull request yet. Uncommitted: `rig/assets/human/calibration.json`,
`scripts/rig_human_publisher.py` (see below). Earlier detail is in the git history.

## Done

- **Simulation:** `follow-demo` (with/without `--obstacles`), LiDAR guard, reactive
  avoidance, exploration with slam_toolbox + Nav2 + explore_lite. Verified headless in WSL.
- **Rig (cap model + robot detector):** models and calibrations tracked in `rig/assets/`
  (manifest SHA-256), `owner_identity.py` (time-based hysteresis, R2 cap removal),
  coordinate contract (`rig_plane.py`, bridge does the one field check, human heading fixed),
  camera/video/disabled sources, saved corners with order check, recorder with skew check,
  `run_rig.sh` launcher (local dry run, never drives). Docs: `docs/GUIDE.md`, `rig/README.md`.
- **2026-11-23, live human camera (one camera only):**
  - usbipd-win 5.3.0 shares camera 40399455 with WSL; udev rule
    `/etc/udev/rules.d/69-basler-cameras.rules` (vendor 2676, plugdev). The camera needs a
    USB 3.0 link (refuses USB 2.0); then 154 fps grab.
  - Fixes: `calibration.json` sensor size 1920x1200 -> 1936x1216 (as the camera reports);
    human publisher now caps the camera at 10 fps (uncapped cost ~1 core). 113 rig tests pass.
  - Live chain works; corners saved. 1.6 Hz before the fps fix, not re-measured since.
  - `rig/rig.env`: human camera live, robot disabled, plane still the 3.60 x 2.25 m
    placeholder. Clip corners kept as `rig/corners/human.clip.json.bak`.
- **2026-11-23, real robot (nothing changed on it; it never moved):**
  - Robot at 192.168.0.101 on Wi-Fi "Opera" (laptop now 192.168.0.103). SSH works from
    Windows PowerShell (user `ubuntu`). Port 22 open.
  - Robot: Ubuntu 22.04, ROS 2 Humble, `ROS_DOMAIN_ID=30`, `ROS_LOCALHOST_ONLY=0`, default
    RMW (Fast DDS). **TurtleBot3 waffle_pi**, LDS-02 LiDAR (`ld08_driver`), OpenCR on
    `/dev/ttyACM0`, LiDAR on `/dev/ttyUSB0`. Workspace `~/turtlebot3_ws` with
    `turtlebot3`, `turtlebot3_manipulation`, `ld08_driver`.
  - History: usually started with `turtlebot3_manipulation_bringup hardware.launch.py`
    (base + arm), once `turtlebot3_bringup robot.launch.py`; teleop `teleop_keyboard`.
  - Base-only bringup works (no arm):
    `export TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-02; ros2 launch turtlebot3_bringup robot.launch.py`.
    OpenCR port opened, LDS-02 found, gyro calibrated, `diff_drive_controller` running
    (differential drive, not mecanum). Wheels stayed still.
  - Read-only checks with bringup running: `/cmd_vel` (Twist), `/odom`, `/imu`, `/tf`,
    `/battery_state`; `/scan` 7.1 Hz steady, frame `base_scan`, full 360°
    (0.005-6.27 rad), `range_min` 0.0 (LDS-02 likely reports no return as 0: relevant for
    the guard); `/odom` at origin; TF `odom -> base_footprint` OK.
  - Robot has no SLAM/Nav2 (only the `turtlebot3_manipulation_cartographer` config
    package), 4 cores, 1.8 GB RAM. Decision: run SLAM on a laptop, not on the robot.
- **2026-11-23, WSL bridged networking attempt (failed, fully undone):**
  `New-VMSwitch` on the Realtek 8822CE Wi-Fi failed ("Adding ports ... object was not
  found") and left a Windows "Network Bridge"; deleted by hand in ncpa.cpl. `.wslconfig`
  is back to `memory=8GB`, `swap=2GB` only. WSL is on normal NAT again, pings the robot,
  usbipd attach works. Only the laptop was affected (not the router or the robot).

## Next (one step at a time, wait for OK between steps)

1. Choose how a laptop gets ROS discovery with the robot (WSL NAT cannot):
   a native Linux laptop or a Windows 11 PC (WSL mirrored mode) on "Opera" (preferred,
   nothing changes on the robot), or a Zenoh bridge (`zenoh-bridge-ros2dds`) on the robot
   and in WSL over one TCP link (needs the supervisor's OK: adds a file on the robot).
2. Start bringup again (command above), then check that the laptop receives `/scan`.
3. Supervised teleop (`teleop_keyboard`, low speed, wheels on the floor, someone on the
   power switch): forward/back/rotate, odometry direction.
4. Manual SLAM on the laptop with `use_sim_time:=false` (not the simulation launcher:
   it forces localhost-only and sim time), drive slowly, save the map.
5. Later: Nav2 + explore_lite on the real robot; the rig chain on the robot's network
   (GUIDE.md C2/C3; `run_rig.sh` refuses domain 30).

Also:

- Rig: report the human rate after the 10 fps fix (if < 4 Hz: `CAP_EVERY_N=4`,
  `POSE_IMGSZ=416`); test owner acquisition with the red cap (only briefly seen so far);
  measure the taped rectangle and set `RIG_PLANE_*` (corners must be clicked again then);
  record a clip with the cap; commit the two uncommitted fixes.
- Open a PR from `cap-model-integration` into `real-world-test` after team review.

## Open decisions and limitations

- **This laptop cannot do ROS discovery with the robot:** Windows 10 WSL2 NAT (no mirrored
  mode), and a Hyper-V bridge on its Realtek Wi-Fi fails. Ping and SSH work.
- **Robot type mismatch:** docs/ROBOT.md describes a modified four-wheel mecanum robot; the
  robot found is a TurtleBot3 waffle_pi with differential drive (possibly with
  OpenManipulator). Confirm with the supervisor, and whether the arm is mounted
  (`hardware.launch.py` powers it).
- The Basler camera dropped back to USB 2.0 (480M) after the WSL restart; re-seat the
  cable before the next camera run.
- Domain 30 is shared by the robot, the simulation and every default TurtleBot3: never run
  the simulation while on the robot's network; others on domain 30 could publish `/cmd_vel`.
- The WSL shell's `~/.bashrc` sets `ROS_DOMAIN_ID=1`; export the domain explicitly.
- Human calibration: the ROI offset used by Haichen's calibration is not recorded (kept 0;
  the camera was found at offset 8, 8). Robot-camera intrinsics are a provisional copy.
- Still open: Haichen's 0.20 m offset (now a bridge parameter, default 0), measured W x H,
  heading offset, the ±50 ms sync tolerance on the class laptop, Python 3.10 pins.
- Accepted risk (R2): a track-ID swap after the cap is removed is not corrected.
- Known test failure: the simulation ArUco tracker under OpenCV 4.10
  (`test_distractor_marker_does_not_change_selected_owner`); not used by the rig.
- Obstacle avoidance is reactive, 2-D, simulation-only. Pose2D streams have no capture
  timestamps. Shell scripts must stay LF (`sed -i 's/\r$//' scripts/*.sh`).
- Test fixture `tests/fixtures/robot_overhead_640x480.jpg` (bystander masked): confirm the
  team is fine committing it.
