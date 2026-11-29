# 2026-11-29: loosened follower constraints (code only, robot not used)

Goal: remove the over-strict checks that blocked the 2026-11-26 floor tests, so we
can experiment at our own pace. Nothing was run on the robot.

## Removed or loosened

| Before (2026-11-26 test) | Now |
| --- | --- |
| Follower used the simulation guard (`CommandGate`): any NaN bin or missing rear coverage blocked motion; the arm's rear blind sector (about 36°) blocked every turn | Follower is standalone. LiDAR is read **only in the front sector** (±25°); NaN, zero and self-returns (< 0.10 m) are skipped. Rear and side readings are ignored |
| Turning needed clearance all around (0.55 m, or 0.30 m with the pivot option) | No clearance check for turning |
| Turn first, drive only when aligned within 0.06 rad; no turning while driving | Turns and drives at the same time. Forward speed shrinks linearly with the error and is 0 at `turn_in_place_angle` (0.8 rad) or more |
| Automatic turning off by default (`allow_automatic_turns`) | Always on; parameter removed |
| Following distance 1.3 m to the nearest front object | 0.8 m (`following_distance`) |
| No finite front LiDAR range: stop | Nothing ahead on LiDAR: follow the camera at full speed |
| 0.03 m/s, 0.20 rad/s; node refused anything above 0.12 m/s / 0.5 rad/s | 0.10 m/s, 0.6 rad/s defaults, any positive value accepted (Waffle Pi maximum 0.26 m/s, 1.82 rad/s) |
| Acceleration ramp from the guard | None |
| Vision timeout 0.4 s, preview drops frames older than 0.4 s | 1.0 s both (`vision_timeout`, `--max-frame-age`) |
| Both ankles visible with confidence ≥ 0.3 | One ankle is enough; with none, the bottom centre of the owner's box is used |
| Owner and robot stickers had to be inside the taped rectangle (±10%) | Allowed outside; the homography extends beyond it with lower accuracy |
| `following_guard.py` had a `pivot_body_clearance_only` option for the robot | Removed (unused now); guard and its tests are back to commit `d64fcb8`, so the simulation demo is unchanged |

## Kept (adjustable)

- Stop on stale or lost tracking (`vision_timeout`) or LiDAR (`scan_timeout`).
- Forward stop when something is within `stop_distance` (0.35 m) in the front sector;
  turning in place continues. `stop_distance:=0.0` disables it.
- Kept unchanged in the camera preview: the cap must match exactly one person; the
  robot's stickers must lie inside the robot detector's box; the camera serial,
  resolution and ROI offset must match `floor.json` (otherwise the steering would be
  wrong, not just inaccurate).

All follower parameters are read every control tick, so `ros2 param set
/camera_lidar_follower <name> <value>` takes effect immediately. Full list with
defaults: `DEFAULTS` in [scripts/camera_lidar_follower.py](../scripts/camera_lidar_follower.py).

## Files

- Rewritten: `scripts/camera_lidar_follower.py` (functions `front_distance`,
  `policy_command`, `decide`; no `following_guard` import).
- Changed: `scripts/single_camera_geometry.py` (`foot_pixel`, `steering_error(..., foot=)`,
  `in_field` removed), `scripts/camera_detection_preview.py` (passes the box bottom,
  `--max-frame-age`).
- Restored: `scripts/following_guard.py`, `tests/test_following_guard.py` (as `d64fcb8`).
- New tests: `tests/test_camera_lidar_follower.py` (19), `tests/test_single_camera_geometry.py`
  (7, uses the saved `floor.json`).
- Backup of the 2026-11-26 versions (temporary folder, may be cleared):
  `C:\Users\attil\AppData\Local\Temp\claude\ea3f436eff4a2f8f\fb8b008c-2953-4f4c-9ddf-0a9346ace222\scratchpad\backup_before_relaxing`.
  The old behaviour is also described in [docs/REAL_ROBOT_TEST_2026-11-26.md](../docs/REAL_ROBOT_TEST_2026-11-26.md).

## Checks run

- New tests were written first and failed against the old code (8 run: 1 failure, 3 errors).
- WSL Ubuntu-22.04, ROS Humble: `python3 -m unittest discover -s tests -p "test_*.py"`:
  205 tests, all pass.
- Node smoke test on an isolated domain (`ROS_DOMAIN_ID=77`, `ROS_LOCALHOST_ONLY=1`),
  fake camera topics and a scan that is NaN everywhere except 3.0 m straight ahead:
  aligned → (0.10 m/s, 0.0); error 0.4 rad → (0.05, 0.4); error 2.0 rad → (0.0, 0.6);
  tracking lost → (0, 0); LiDAR lost → (0, 0).
- Not tested: the camera preview with the real camera, anything on the robot.
