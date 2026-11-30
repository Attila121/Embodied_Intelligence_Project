# 2026-11-30 (part 2): camera owner distance and acceleration limiting (code only)

Second batch of follower-review items. Robot not used; nothing committed.

| Review item | Fix |
| --- | --- |
| LiDAR cannot tell the owner from obstacles (recommended) | The preview publishes `/owner/distance` (Float64, metres) from the metric floor plane: robot sticker midpoint → owner's feet (`CameraPlane.owner_distance`). The follower uses it for `following_distance` when fresh (`vision_timeout`). The front LiDAR then only gives the collision stops (`stop_distance`, coverage/gap, turn clearance); a person or box ahead no longer ends the approach. Without a camera distance the old LiDAR distance is used (`lidar_distance_fallback` 1.0; 0.0 → turn only, "no owner distance") |
| No acceleration limiting (recommended) | `ramp()`: speeding up limited by `max_linear_accel` 0.25 m/s² and `max_angular_accel` 1.5 rad/s² (0 = off; dt capped at 0.2 s). Slowing down, stopping and the drop to zero on a direction change are immediate. 0 → 0.10 m/s takes about 0.4 s |
| No persistent identity (optional) | Not done: the owner wears the cap continuously and `vision_timeout` (1.0 s) bridges short cap dropouts. `IdentityPipeline` (TODO.md A2) remains an option if dropouts stop the robot on the floor |

Notes:

- `/owner/distance` is only published with a measured rectangle (`plane.metric`). Until the
  floor is calibrated, the follower runs on the LiDAR fallback exactly as before.
- `following_distance` (0.8 m) now means sticker midpoint → feet when the camera distance is
  used, which is larger than the old LiDAR front → legs distance. Tune on the floor.
- The node logs a status line only when the kind of state changes, not for every new distance.

## Files

- `scripts/camera_lidar_follower.py`: `ramp`, `policy_command(..., owner_distance,
  lidar_distance_fallback)`, `decide(..., owner_distance, owner_distance_time)`,
  `/owner/distance` subscriber, three new `DEFAULTS`.
- `scripts/single_camera_geometry.py`: `_floor_points` helper, `owner_distance`.
- `scripts/camera_detection_preview.py`: publishes `/owner/distance`.
- Tests: `OwnerDistanceTests` (7), `RampTests` (6), two `MetricPlaneTests`.

## Checks run

- New tests failed first (missing `ramp`, `owner_distance`).
- WSL Ubuntu-22.04, ROS Humble: `bash scripts/check_fresh_checkout.sh --worktree` passed,
  351 tests OK (3 skipped).
- Node smoke test (domain 77, localhost only), LiDAR return 0.6 m ahead:
  `/owner/distance` 2.0 → "following (camera 2.00 m)", linear 0.0125, 0.025, … 0.10 within
  about 0.4 s; `/owner/visible` false → 0.0 on the next output; no camera distance →
  "at following distance (LiDAR 0.60 m)", (0, 0).
- Not run: the camera preview (needs the Basler).
