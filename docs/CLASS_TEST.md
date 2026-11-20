# Real-world test session (class checklist)

`follow-demo --obstacles` proves the following and avoidance **logic** in Gazebo, with ideal
ArUco tracking, a simulated Waffle Pi and a perfect LiDAR. It does not prove the real cameras,
models, LiDAR or robot base. This checklist is the order for testing those in class. Steps 1-8
never command the robot: guarded output goes only to `/following/safe_cmd_vel`.

## What the simulation does not cover

- **Perception:** Basler cameras, Haichen's YOLO models and the rig bridge replace the markers.
  - Field size, heading offset and publish rates are unmeasured.
  - Owner identity is now stabilised (`scripts/owner_identity.py`). Track-ID swaps when
    people cross are still possible, though; after the cap is removed, nothing corrects a swap.
  - Avoidance was only tested with ±12 cm position error.
- **Owner vs. obstacle:** the avoider ignores LiDAR returns within 0.35 m of the reported owner
  position. A real person is wider than the sim stand, so with position error their legs may be
  treated as an obstacle.
- **LiDAR format:** the guard requires frame `base_scan`, a full 360° scan, and `+inf` for
  "no return". Many real LiDARs report `0.0` or `NaN`, which the guard rejects
  ("invalid scan reading"). That is safe, but the robot never moves.
- **Robot geometry:** LiDAR offset (-6.4 cm), body clearance (0.30 m) and corridor width are
  Waffle Pi values, not the mecanum robot's.
- **Base and network:**
  - Unconfirmed: the command topic, signs, units, the driver's command-loss timeout, and the
    robot's ROS domain. `turtlebot3_ws/activate.bash` uses 30, but the hardware checklist is
    blank.
  - Wi-Fi delay must fit the guard's 0.3 s command timeout.
  - WSL2 networking may block ROS discovery.
- **Real rooms:** the 2-D LiDAR sees only its own height (chair bases and table tops are
  invisible). Obstacles closer than ~2.6 m centre to centre leave no gap; the robot stops and
  waits.

## Before class

- [ ] Models and calibration are in the repository (`rig/assets/`, see its README). On the
      class laptop: `bash scripts/check_fresh_checkout.sh` and install
      `rig/requirements-rig.txt` (see [rig/README.md](../rig/README.md)).
- [ ] `cp rig/rig.env.example rig/rig.env`; set `RIG_ROS_DOMAIN_ID` (not 30).
      The human camera is 40399455 (from Haichen's script). The robot camera's serial is
      unknown; list the attached serials in class.
- [ ] Prefer a native Linux machine with the cameras attached; WSL2 will likely not see the
      Basler cameras or the robot's topics.
- [ ] Bring a tape measure, floor tape, the red cap, a chessboard for calibration, and a second
      person (stranger).

## In class, in this order

### 1. Identify the cameras and check the setup (nothing starts)

```bash
python3 -c "from pypylon import pylon; print([(d.GetSerialNumber(), d.GetFriendlyName()) for d in pylon.TlFactory.GetInstance().EnumerateDevices()])"
bash scripts/run_rig.sh --check
```

- [ ] Write both serials into `rig.env`, and the robot serial into
      `rig/assets/robot/calibration.json`.

### 2. Measure the floor rectangle

Tape and label corners A, B, C, D as in
[RIG_BRIDGE.md](RIG_BRIDGE.md#calibrate-one-physical-rectangle), then enter the measured size
as `RIG_PLANE_WIDTH_M` / `RIG_PLANE_HEIGHT_M` in `rig/rig.env`. Both publishers and the bridge
use it. Tape marks at known room coordinates for step 5, for example (1.0, 1.0), (2.5, 1.0)
and (1.0, 2.0).

### 3. Calibrate the robot camera's intrinsics

The robot camera's pair is a provisional copy of the human camera's. Calibrate the robot camera
with a chessboard (OpenCV `calibrateCamera`) at the resolution it runs at (full sensor
1920x1200 unless set otherwise). Then:

- [ ] Replace `rig/assets/robot/camera_matrix.npy` and `distortion_coefficients.npy`.
- [ ] Update `calibration.json`: serial, width, height, `provisional: false`.
- [ ] Update the two hashes in `rig/assets/manifest.json`
      (`python3 -c "import hashlib,sys;print(hashlib.sha256(open(sys.argv[1],'rb').read()).hexdigest())" FILE`).
- [ ] Re-run `--check`.

If there is no time, keep the provisional pair and note it in the results.

### 4. Record a paired session (needed for offline work afterwards)

```bash
python3 scripts/rig_record.py --human 40399455 --robot <robot serial> --seconds 90
```

The skew line must say OK (95th percentile ≤ 50 ms). Record these short sessions:

1. Owner with the cap walks slowly around the robot (robot still).
2. Owner takes the cap off and keeps walking (R2: should still be followed).
3. A stranger crosses between owner and robot, and they swap sides.
4. The owner leaves the field and comes back (with the cap).
5. Robot driven by teleop with the owner standing still (heading check).

Copy `recordings/` to the team drive. It stays out of Git.

### 5. Start cameras and the following chain (robot receives nothing)

```bash
bash scripts/run_rig.sh
```

Click the corners in each window in the order from [rig/README.md](../rig/README.md)
(human: D, C, A, B; robot: A, B, C, D). They are saved to `rig/corners/` for later runs.

### 6. Check perception

In a second terminal with the same `ROS_DOMAIN_ID`:

```bash
ros2 topic hz /owner_position      # processing rate; need >= 4 Hz
ros2 topic hz /robot_position      # need >= 4 Hz while visible
ros2 topic echo /owner/relative_position
```

- [ ] **Offset check:** stand on each taped mark. Compare the owner's room position with the
      mark: `ros2 topic echo /owner_position` gives the human plane, where
      `x_room = x` and `y_room = H - y`.
      - If there is a consistent shift (Haichen's code assumed 0.20 m), set
        `RIG_HUMAN_OFFSET_X_M` / `_Y_M` to the mean shift in room coordinates and restart.
      - If there is no consistent shift, keep 0.
- [ ] Stand 1.5 m ahead, left and right of the robot; compare with
      `/owner/relative_position` (x forward, y left, metres).
- [ ] If left/right or forward/back are swapped, set `robot_heading_offset_rad` in
      `config/rig_bridge.yaml` (usually 0 or pi) and restart.
- [ ] Cover the robot's stickers: `/owner/visible` must go false within about a second.
- [ ] **Identity:** watch the human window's labels while doing sessions 2–4 live. Note whether
      the owner ID survives cap removal, crossing and re-entry.
- [ ] If a rate is below 4 Hz, raise `TOY_EVERY_N` or `PROCESS_EVERY_N` before touching
      timeouts.

### 7. Check the follower's intent

```bash
ros2 topic echo /following/cmd_vel
```

- [ ] Forward motion when you are more than 1.1 m ahead; turning toward your side; zero when
      you step out of view. (`/following/safe_cmd_vel` stays zero until the guard gets a real
      scan.)

### 8. Check the real LiDAR (robot on the same domain, see [ROBOT.md](ROBOT.md))

```bash
ros2 topic echo /scan --once --qos-reliability best_effort
```

- [ ] Note `header.frame_id`, the angle range (full 360°?), and what "no return" looks like
      (`inf`, `0.0` or `nan`).
- [ ] Watch the guard's log in the `run_rig.sh` terminal. It prints why it stops
      (`unexpected scan frame`, `invalid scan reading`, `incomplete scan coverage`, ...).

### 9. Obstacle avoidance dry run

`run_rig.sh` starts the chain without avoidance. Stop it (Ctrl+C) and start the parts
manually, each in its own terminal with ROS sourced and the rig domain exported
(`export ROS_DOMAIN_ID=<rig domain> ROS_LOCALHOST_ONLY=0 PLANE_WIDTH_M=<W> PLANE_HEIGHT_M=<H>`):

```bash
SOURCE=camera CAMERA_SERIAL=<human serial> CORNERS_FILE=rig/corners/human.json \
  python3 scripts/rig_human_publisher.py

SOURCE=camera CAMERA_SERIAL=<robot serial> CORNERS_FILE=rig/corners/robot.json \
  python3 scripts/rig_robot_publisher.py

ros2 launch ./launch/room_follow.launch.py source:=rig avoid:=true \
  plane_width_m:=<W> plane_height_m:=<H>        # drive stays false
```

- [ ] Put a box between you and the robot; watch `ros2 topic echo /following/safe_cmd_vel`.
      It should steer around the box, not straight at it.
- [ ] Push the robot by hand past the box and check the commands change sensibly.

## Before driving (conditional fixes, none implemented yet)

Each item depends on what steps 1–9 find. Decide with the supervisor and follow
[ROBOT.md](ROBOT.md).

| If you find | Change needed |
| --- | --- |
| The robot really uses ROS domain 30 | `run_rig.sh` refuses 30 (the simulation's). Either move the robot to another domain, or add an explicit hardware mode to `run_rig.sh` that accepts the robot's domain only when the simulation is not running. |
| Base is mecanum and the driver accepts `linear.y` | The guard rejects any `linear.y`, and following does not need it. Keep it rejected unless strafing is wanted, then extend the guard's corridor checks first. |
| LiDAR reports `0.0` or `NaN` for "no return" | Map those values to `+inf` in a small scan adapter in front of the guard. Do not loosen the guard itself. |
| Scan frame is not `base_scan` or not 360° | Configure the guard's expected frame and coverage. Measure the LiDAR offset from the robot centre. |
| Robot footprint differs from the Waffle Pi | Update body clearance (0.30 m), corridor width (±0.28 m) and turn clearance (0.55 m) in the guard and avoider configs. |
| Command topic or timeout differs | Remap `/cmd_vel` and make sure the driver stops within the guard's 0.3 s command timeout. |

### 10. Real driving (only with the supervisor's agreement)

Do this only if steps 6–9 look right and the table above is resolved. `drive:=true`
publishes to `/cmd_vel`, but it has been tested only in simulation.

1. Wheels off the ground, connected to the robot's real command topic: check direction signs,
   and that killing the launch (and dropping Wi-Fi) stops the wheels.
2. On the floor, someone on the physical stop: no obstacles first, then one, then the
   three-obstacle layout at sim spacing (~2.6 m between centres).

## Write down

| Item | Value |
| --- | --- |
| Camera serials (human / robot) | |
| Robot's ROS domain | |
| `/owner_position` rate (Hz) | |
| `/robot_position` rate (Hz) | |
| Owner error at taped marks (room x, y) and chosen `RIG_HUMAN_OFFSET_*` | |
| Position error 1.5 m ahead / left / right of the robot | |
| `robot_heading_offset_rad` | |
| Measured `RIG_PLANE_WIDTH_M` x `RIG_PLANE_HEIGHT_M` | |
| Robot camera recalibrated? (reprojection error) | |
| Recording skew (median / 95th percentile, ms) | |
| Identity: cap removal / crossing / re-entry outcome | |
| `/scan` frame, angle range, "no return" value | |
| Robot command topic, message type, command-loss timeout | |
| Guard stop reasons seen | |

These numbers decide what needs changing before real following (guard scan frame/format,
footprint, owner exclusion radius, timeouts, offset). Steps 1–7 are a realistic goal for one
class. Steps 8 and 9 depend on getting the robot onto your ROS network.
