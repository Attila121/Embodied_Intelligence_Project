# 2026-11-30: front coverage, turn clearance and metric floor (code only, robot not used)

A review of the follower listed three weaknesses. All three are fixed in code as
**tunable parameters**, not hard refusals.

| Weakness (priority) | Fix |
| --- | --- |
| No valid front LiDAR returns → full speed on camera alone (must fix) | Front bins are classified: valid return, clear (`+inf` or beyond `range_max`, REP 117) or unknown (NaN, `-inf`, 0, below `range_min`, self-return < `ignore_closer_than`). Forward driving stops if usable share < `min_front_coverage` (0.5) or the longest unknown run > `max_front_gap_deg` (15°). Turning continues. Genuine clear space still follows at full speed |
| No clearance check during rotation (must fix) | Each valid return is moved to the wheel axle (`sensor_offset_x` -0.064 m). A turn is blocked (angular 0) if any return lies within `turn_clearance` (0.30 m). The arm's rear blind sector `blind_sector_start_deg`..`blind_sector_end_deg` (150–230°) is **ignored entirely** (team choice): obstacles hidden there are not checked. Unknown bins are not obstacles |
| Floor rectangle unmeasured (strongly recommended) | `CameraPlane` maps A,B,C,D to `[0,0],[W,0],[W,H],[0,H]` metres when `plane_width_m`/`plane_height_m` are positive (`plane.metric`); the steering error is then a real bearing. Otherwise the unit square as before. The preview warns when the size is unset; `--require-metric` with `--publish-steering` refuses to start |

Disable switches: `min_front_coverage:=0.0`, `max_front_gap_deg:=0.0`, `turn_clearance:=0.0`
(all live via `ros2 param set /camera_lidar_follower ...`).

## Files

- `scripts/camera_lidar_follower.py`: new `front_scan`, `turn_obstacle`, `classify`,
  `in_sector`; `policy_command(..., front_problem, turn_problem)`; `decide` computes both;
  six new `DEFAULTS`; startup log lists every stop.
- `scripts/single_camera_geometry.py`: metric destination, `CameraPlane.metric`.
- `scripts/camera_detection_preview.py`: warning and `--require-metric`.
- Tests: `tests/test_camera_lidar_follower.py` (+14: `FrontCoverageTests`,
  `TurnClearanceTests`; `DecideTests` scan now filled with `+inf`),
  `tests/test_single_camera_geometry.py` (+4: `MetricPlaneTests`).

## Checks run

- New tests written first; they failed against the old code (import error, missing `metric`).
- WSL Ubuntu-22.04, ROS Humble: full suite 336 tests OK (3 skipped);
  `bash scripts/check_fresh_checkout.sh --worktree` passed.
- Node smoke test (`ROS_DOMAIN_ID=77`, `ROS_LOCALHOST_ONLY=1`, synthetic scans):
  all-NaN front, error 0.4 → (0.0, 0.4) "insufficient front LiDAR coverage (0%)";
  `+inf` everywhere, aligned → (0.10, 0.0); side obstacle 0.25 m, error 1.5 → (0, 0)
  "turn blocked: obstacle 0.26 m from axle"; after `turn_clearance 0.0` → (0.0, 0.6).

## To check on the robot

- The LDS-02 reports empty angles as NaN, so in a large open space the coverage check
  may stop forward driving. Watch the status during the Phase C dry run and tune
  `min_front_coverage` / `max_front_gap_deg`.
- Confirm the blind sector angles (150–230°) and that the arm's own returns are not
  inside 0.30 m outside that sector (they would block every turn).
- Measure the taped rectangle (A→B, A→D) and rerun `calibrate_floor.py --width W --height H`.
