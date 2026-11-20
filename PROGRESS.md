# Progress

Updated: 2026-11-20. Branch: `cap-model-integration` (from `real-world-test`), committed
(b5ea0a9, 17e89ef) and pushed to `origin/cap-model-integration`. No pull request yet.

## Done

### Cap-model + robot-detector integration (2026-11-20, plan v2)

User requirements:

- **R1:** the selected models are tracked in Git.
- **R2:** the acquired owner is followed after removing the cap while their track lives.
  Positions come only from current observations.

What was built:

- **Assets (R1).** The four checkpoints and both calibration pairs are now tracked in
  `rig/assets/` (about 49 MiB, each file under 20 MiB, no LFS).
  - Explicit `.gitignore` exceptions; `*.pt`/`*.npy` are marked binary.
  - `manifest.json` holds SHA-256 hashes, original paths and Ultralytics versions.
  - Each camera has a `calibration.json` with serial, size, ROI offset and sensor size. The
    robot pair is marked provisional (it is a byte copy of the human pair).
  - `check_rig_assets.py --manifest` verifies the hashes.
- **Identity (`scripts/owner_identity.py`).** Haichen's stable-identity tracker, cap-to-head
  evidence and hysteresis are ported with all their helpers.
  - Thresholds are time-based with minimum frame counts (acquire 0.2 s / 3 frames, switch
    0.7 s / 4 frames, expire 2.0 s), so 4 Hz and 15 Hz behave alike.
  - Current-observation rule: no position comes from a coasting track.
  - Stranger selection excludes the pending owner.
  - 27 tests: acquire, short/sustained/alternating evidence, cap removal (R2), missed frame,
    no ankles, expiry and re-entry, crossing at 4/10/15 Hz, brief occlusion, a swap
    corrected by the cap, an uncorrected swap without the cap (accepted risk), reset.
  - Port and original behave identically on crossings. At 4 Hz, a crossing that starts from
    standing still mislabels at most one frame.
- **Coordinate contract (`scripts/rig_plane.py`, `rig_geometry.py`, docs/RIG_BRIDGE.md).**
  - One measured W x H (`RIG_PLANE_*`) goes to both publishers and the bridge, so there is
    no rescaling.
  - Publishers apply no offset and no bounds rejection.
  - The bridge applies one optional measured `human_offset_*_m` (default 0) and does the
    single field check. Edge detections that Haichen's 0.20 m subtraction dropped are now
    kept.
  - `tests/test_rig_contract.py` checks pixels → publisher → bridge → robot-relative position
    with synthetic oblique cameras. It found that **Haichen's human heading pointed
    backwards** (right-handed formula in a left-handed plane); fixed in `ground_pose_from_ankles`.
- **Publishers.**
  - `rig_human_publisher.py` is rewritten around a testable `HumanProcessor`. It publishes
    `9999` whenever there is no current owner observation.
  - `rig_robot_publisher.py` now works in metres from the shared plane.
  - Both: camera/video source, saved corners (`rig/corners/*.json`, checked against
    serial/size/plane/order), stay alive at end of clip, tracker reset on loop.
  - Calibration frame-size rules (`CALIB_MODE` strict/crop/scale; on these cameras
    Width/Height crop the sensor, so a known offset makes a size change exact).
- **Replay (`rig_capture.VideoSource`).**
  - Real-time pacing that skips frames when inference is slow (`LatestImageOnly`
    semantics), or `every`.
  - At EOF the source returns None and stays alive. Loop is optional.
  - Paired replay on recorded host times with a shared `REPLAY_T0`. Loop is refused there.
  - Tested with a fake clock plus one real clip.
- **Launcher (`run_rig.sh`).**
  - `HUMAN_SOURCE`/`ROBOT_SOURCE` = camera|video|disabled, with checks per source mode
    (serials only for cameras; disabled starts nothing).
  - Plane and offset are passed to the publishers and the bridge (new launch args).
  - Paired replay needs saved corners and frame-time sidecars.
- **Recorder (`scripts/rig_record.py`).**
  - Both cameras by serial at one frame rate, in threads.
  - `.frames.csv` with host, monotonic and camera timestamps; `.meta.json` with ROI offset,
    calibration hashes and measured fps.
  - Skew report with a ±50 ms tolerance on the 95th percentile.
- **Environment and acceptance.**
  - `rig/requirements-rig.txt` pins the verified set.
  - `tests/test_rig_models_smoke.py`: all four real models load and run. On a real overhead
    frame from Haichen's clip (bystander masked, `tests/fixtures/`) the robot detector finds
    the robot and both stickers.
  - `scripts/check_fresh_checkout.sh [--worktree]` checks for original-folder references,
    verifies the manifest, and runs the suite.
- **Docs.** Rewritten: `rig/README.md`, `rig/assets/README.md`, `rig/rig.env.example`,
  `docs/RIG_BRIDGE.md`. `docs/CLASS_TEST.md` has new steps (serials, robot-camera
  calibration, paired recording sessions, offset check, identity checks) and a "before
  driving" table of conditional fixes. None of those fixes is implemented.
- **Small fix.** `tests/test_owner_marker.py` falls back to `generateImageMarker` on
  OpenCV ≥ 4.7, like the runtime already does.

### First WSL runs on Haichen's clip and the fixes they led to (2026-11-20)

- WSL + ROS Humble with `~/rig-venv`: `check_fresh_checkout.sh --worktree` ran 284 tests.
  The only failure was the known OpenCV 4.10 ArUco case in the simulation tracker. That
  needed a fix: the script now translates the Windows `gitdir:` path of this worktree
  with `wslpath`.
- Robot-only replay (`output_robot_not_moving.avi`, crop mode):
  - processes about 7 Hz and publishes 5–7 Hz
  - stable pose (x ≈ 2.32, y ≈ 2.35 m), consistent heading
  - EOF stops publishing and the chain stays up
- Ctrl+C printed `local: can only be used in a function` from `supervise.sh`'s EXIT trap.
  With `set -e` that could skip `shutdown_all`. Fixed: no `local` there, and
  `shutdown_all || true`. The next Ctrl+C (human run) shut everything down cleanly.
- Human-only replay produced positions from −14 to +12 m. Cause: the corners were clicked
  in the wrong order.
  - Human: clicked around the rectangle instead of the Z order TL, TR, BL, BR.
  - Robot: clicked right-to-left, i.e. mirrored.
  - Fix: `rig_plane.check_corner_clicks` refuses crossed or mirrored corner sets (an
    overhead camera never mirrors the floor). Publishers ask to click again, saved files
    with a bad order are refused, and the click window shows the expected order.
  - The check also showed that the test suite's synthetic cameras were mirrored; corrected.
    The human heading fix still holds (heading is computed on the plane).
- Human rate was 0.6–2 Hz in WSL (3.1 Hz natively on Windows).
  - User chose: cap model every 3rd frame (`CAP_EVERY_N`), pose at 480 px (`POSE_IMGSZ`).
  - Frames without cap inference carry no evidence: they neither confirm nor reset a
    pending owner and do not count toward the minimum frame numbers (3 new identity tests).
  - Measured natively: 5.7 Hz.
- `rig/rig.env.example` had been reset on disk to the committed version. Restored the new
  template at the user's request, with the speed settings and the corner-order hint added.
- New `docs/GUIDE.md`: step-by-step for the team.
  - Part A at home: the human and robot detectors on Haichen's clip, then `follow-demo`.
  - Part B in class: cameras, rectangle, live checks, recordings, robot read-only.
  - Part C full run: preconditions, then a manual start with `drive:=true` (because
    `run_rig.sh` never drives), first-motion order, stopping.
  - Also: paired replay and troubleshooting.
  - Linked from `rig/README.md`.
  - Human-only replay in WSL: 5 Hz after the speed change; corner check refused a wrong
    first click attempt, then accepted.

### Verification (2026-11-20, Windows only; WSL was not accessible)

- System Python (no numpy/OpenCV): 230 tests. The same 5 ROS/OpenCV import errors as
  before, no other failures.
- Venv `Embodied_Intelligence_Project/.venv` (Python 3.12, numpy 1.26.4, OpenCV 4.10,
  ultralytics 8.3.0, torch 2.5.1 CPU): 248 tests. All new tests pass. Remaining:
  - 2 ROS import errors (`test_following_guard`, `test_room_camera`)
  - 1 failure in the simulation's ArUco tracker under OpenCV 4.10
    (`test_distractor_marker_does_not_change_selected_owner`: "reprojection error too
    high")
  - `test_run_rig.py` and the ROS bridge test are skipped (Linux/ROS only)
- `check_fresh_checkout.sh --worktree`: no original-folder references; manifest and assets
  OK in the clean copy. The suite step reports the environment errors above.
- `run_rig.sh` syntax-checked and dry-run under Git Bash with a fake Python: robot-only
  video passes `--check`; paired replay without corners is refused.
- Real clip check: Haichen's robot clips are 1920x1200 (full sensor), 1920x1080 or
  1280x720. Strict mode refuses them without an offset; `ROBOT_CALIB_MODE=crop` accepts the
  1920x1200 ones.
- Not run: any Basler camera, ROS/WSL, Gazebo, `test_run_rig.py`, the ROS bridge test, the
  cap model on a frame with the cap (no such footage exists), a live replay through ROS.

### Cap-model integration plan review (2026-11-20)

- Reviewed the proposed integration against the current rig and supplied `cap_detection`
  files; implementation has not started and no assets have been copied or committed.
- Confirmed the four selected model archives pass ZIP CRC checks. The pose checkpoint in
  `cap_Detection/src/basler_yolo_node/` is an invalid archive; use the complete
  `cap_detection/cap_detection/yolo11s-pose.pt` instead. Archive integrity does not yet
  establish successful Ultralytics loading or inference.
- Confirmed the two supplied calibration pairs are byte-identical, so they do not establish
  independent robot-camera calibration.
- User decisions: include the selected models in Git for a usable fresh checkout; continue
  following the acquired person when the cap is removed while they remain tracked.
- Review findings to resolve in the plan: ignored assets would not survive a clone; the
  0.20 m subtraction and publisher ROI rejection need a consistent geometry contract;
  camera/video/disabled source selection is needed for robot-only replay; EOF handling
  must accommodate supervision; paired recording needs serial selection and timing;
  frame-based identity hysteresis does not prevent track-ID swaps.
- Verification: no dedicated verify script found. Ran the documented full unittest
  discovery on Windows: 125 tests, 5 import errors (missing ROS/OpenCV), 21 skipped.
  WSL enumeration returned `Wsl/E_ACCESSDENIED`; no Linux/ROS or Gazebo verification
  was performed during this review. No dependencies were installed.

### Real-world test checklist (`docs/CLASS_TEST.md`)

- Lists what the simulation does not cover and the in-class order: `run_rig.sh --check`,
  floor rectangle, cameras + chain, perception rates/accuracy, follower intent, real `/scan`
  format, avoidance dry run (`source:=rig avoid:=true`), then supervised driving. Includes a
  table of values to record.

### One-command simulation demo (`docs/DEMO.md`)

- `bash scripts/run_ros_experiment.sh follow-demo [--headless] [--no-walk] [--owner-speed M/S]`
  (`scripts/follow_demo.sh`) starts the room world and the follower (`drive:=true`,
  simulation motion), then walks the owner stand at 0.06 m/s through three waypoints
  with pauses and settle checks, removes the stand (requires visibility false and
  `/cmd_vel` exactly zero for 1 s), respawns it, and keeps running until Ctrl+C.
- Every stage waits on received messages via `scripts/demo_monitor.py`
  (images from both cameras, `/owner/visible`, distance within 0.9-1.2 m for 3 s,
  stopped). Timeouts fail loudly.
- `scripts/supervise.sh`: each child in its own process group; SIGINT -> 10 s -> SIGTERM
  -> 5 s -> SIGKILL; a child exiting, or a required process vanishing inside a
  surviving `ros2 launch` (e.g. `gzserver`), aborts the run and cleans up.
- Verified in WSL (headless, software GL): the full walk completed with every stage OK
  on two separate runs; SIGTERM and SIGINT stopped everything in 1-2 s with no leftover
  processes; SIGKILL of `gzserver`
  mid-run was detected in 2 s (exit 1, no leftovers). That kill test exposed that
  watching only the `ros2 launch` wrapper missed a dead simulator; fixed with
  `require_process`.

### Obstacles and avoidance (`docs/OBSTACLES.md`)

- `follow-demo --obstacles` adds three low obstacles (`scripts/room_obstacles.py`, one
  source of truth for the scene, the checks and the simulation) and runs the follower
  with `room_follow.launch.py avoid:=true`: follower -> `scripts/obstacle_avoider.py` ->
  guard. **The follower and guard are unchanged**; the guard stays the final gate. Default
  demo and defaults of both launch files (`obstacles:=false`, `avoid:=false`) are unchanged.
- Logic in `scripts/avoidance.py` (pure Python). Driven by the guard's rules: any turn
  component is refused with anything within 0.55 m, so it plans paths with ~0.7 m
  clearance, curves smoothly when nothing is that close, and falls back to pure rotation,
  straight driving or a slow straight "escape". It never adds motion the follower did not
  ask for, ignores the owner stand's LiDAR returns, and stops on any missing/invalid input.
- A ground-truth monitor (`demo_monitor.py watch-clearance`) aborts the demo if the robot
  comes within 0.25 m of an obstacle and reports the closest approach at the end.
- Design lessons (kept in the docs): obstacles need ~2.6 m between centres at this
  clearance; my first layout had a 0.25 m inflated gap and trapped the robot. Early
  versions that rotated in place then drove straight drifted into the inflated zone and
  looped; tracking the clear heading with a smooth curve fixed that.
- Verified: closed-loop simulation with the real guard logic (without avoidance the robot
  freezes at the first obstacle for the whole run; with it every stage settles, closest
  approach 0.64 m, also under +/-12 cm position errors); full headless Gazebo run of
  `follow-demo --obstacles` with every stage OK and a measured closest approach of 0.65 m;
  the default demo re-run afterwards and still passes; stop with SIGINT left no processes.

### Real-camera rig, local dry run (`rig/README.md`)

- Drop models into `rig/assets/` (contract in `rig/assets/README.md`; ignored by Git),
  copy `rig/rig.env.example` to `rig/rig.env`, then `bash scripts/run_rig.sh --check`
  and `bash scripts/run_rig.sh`. `drive` stays false.
- `scripts/rig_human_publisher.py` and `scripts/rig_robot_publisher.py` are rig copies of
  Haichen's detectors (originals untouched). The real cap model is required (no
  YOLO-World/CLIP fallback). Camera selection is by serial and never guesses. Failed grabs
  are skipped and always released. The robot publisher publishes only for a fresh frame with
  the robot and both stickers found, so tracking loss now stops following through the
  bridge's 0.5 s timeout. It processes every frame (original: every 4th) and logs its rate.
- `scripts/check_rig_assets.py` validates the exact resolved paths (checkpoint archives,
  calibration arrays, imports, two distinct attached serials). `run_rig.sh` exports the
  rig domain after sourcing ROS (refuses 30), and gives each publisher its own
  `CAMERA_SERIAL`/`CALIB_DIR`.
- `scripts/rig_capture.py` holds the shared acquire/device/rate helpers.

### Earlier on this branch

- `scripts/rig_geometry.py`, `scripts/rig_bridge.py`, `config/rig_bridge.yaml`, the
  `source:=markers|rig` launch option and `docs/RIG_BRIDGE.md` (planar Pose2D streams to
  the follower topics, heading and axis-scale corrections, per-stream freshness checks).

### Verification

- WSL Ubuntu-22.04 with ROS Humble: full suite 179 tests passed (69 existing + 110 new). New tests cover stale-frame/stale-pose behaviour through the
  real `acquire`, partial detections on synthetic images with a fake YOLO model, the
  asset/serial checker, the demo monitor logic, `run_rig.sh` environment contract using
  fake executables, and the supervisor with real dummy processes (escalation to SIGKILL,
  child death, mid-step abort, lost required process).
- Windows: the new tests pass or skip cleanly (no numpy/OpenCV there). Five older test
  modules fail to import without ROS/OpenCV, as before.
- Not run: any real Basler camera, Haichen's models, or the human/robot publishers
  end to end (their camera and YOLO calls are exercised only through fakes).

## Next

- Open a pull request from `cap-model-integration` into `real-world-test` when the team has
  reviewed it (the branch includes the models, R1).
- In WSL/Ubuntu + ROS Humble:
  - install `rig/requirements-rig.txt` in a `--system-site-packages` venv
  - run the full suite, including `test_run_rig.py` and `test_rig_bridge_ros.py`
  - run `bash scripts/check_fresh_checkout.sh`
  - do a robot-only replay through ROS (`HUMAN_SOURCE=disabled`, `ROBOT_SOURCE=video`,
    `ROBOT_CALIB_MODE=crop`, `output_robot_not_moving.avi`) and check: `/robot_position`
    at 4 Hz or more, it stops at EOF, and the chain stays up
- In class, follow docs/CLASS_TEST.md: serials, robot-camera calibration, paired recordings
  (cap, cap removal, crossing, re-entry), offset check at taped marks, rates.
- Add a cap/owner smoke test from a recorded frame with the cap.
- Optional: the simulation's ArUco tracker under OpenCV 4.10 (one reprojection-error
  failure). It only matters if the sim is run with the rig venv's OpenCV.

- Look at `follow-demo --obstacles` with the Gazebo window (only the headless mode was run; the
  window itself, its rendering speed and the obstacle colours have not been seen).

- Copy the supplied models and provisional calibration into the project under the revised
  Git-tracking plan, obtain/validate robot-camera calibration, fill `rig/rig.env`, and run
  `bash scripts/run_rig.sh --check` on the machine with the cameras.
- On the rig: measure the real publish rates (`ros2 topic hz /owner_position`,
  `/robot_position`; aim for >= 4 Hz each), verify tracking loss stops following, and
  tune inference cost (`PROCESS_EVERY_N`, `TOY_EVERY_N`, image size) if rates are low.
- Measure the common field rectangle, label A/B/C/D physical corners, and calibrate both
  publishers to the documented corner correspondence (`docs/RIG_BRIDGE.md`).
- Confirm camera serial assignments and green-to-red sticker direction; set the heading
  offset; compare relative positions at marked locations and headings; evaluate the real
  cap model's owner assignment.
- Before hardware following, validate the real robot's command interface/guard using
  `docs/ROBOT.md`.
- If exploration is needed in this WSL environment, resolve the existing `explore_lite`
  setup separately.

## Open decisions and limitations

- The robot's actual ROS domain and camera serial assignments still need confirmation;
  the hardware checklist leaves the domain blank. The proposed domain-30 conflict is
  conditional until hardware settings are confirmed.
- Model storage in Git (R1) and continued following after cap removal (R2) are decided
  and implemented.
- Still open:
  - whether Haichen's 0.20 m offset is real; it is now a measured bridge parameter,
    default 0
  - the robot-camera intrinsics (provisional copy)
  - measured W x H
  - whether the ±50 ms software-sync tolerance holds on the class laptop
- Accepted risk (R2): a track-ID swap after the cap is removed is not corrected.
- `rig/requirements-rig.txt` pins were verified on Windows/Python 3.12 only. Confirm them
  on Python 3.10 with ROS Humble.
- Test fixture `tests/fixtures/robot_overhead_640x480.jpg` is a frame from Haichen's
  recording with the bystander blacked out. Check that the team is fine committing it.

- Obstacle avoidance is reactive (1.6 m look-ahead, no map): it can be boxed in by obstacles
  closer than ~2.6 m or U-shapes and then stops. Only 2-D LiDAR-height obstacles are seen;
  moving obstacles are treated as static. Simulation only; Waffle Pi geometry.

- Measured plane dimensions, heading offset and parallax measurements remain unknown.
  Parallax is disabled by default.
- Pose2D streams have no exposure timestamps; the bridge combines latest received samples
  without capture-time synchronization.
- Owner identity hysteresis is implemented (`owner_identity.py`). Track-ID swaps during
  crossings remain possible (see R2). Physical robot deployment is separate work; the
  simulation LiDAR guard only checks obstacle clearance.
- The rig launcher is a local dry run only; it is not a procedure for driving the robot.
- Working-tree line endings: this Windows checkout writes CRLF, while `.gitattributes`
  stores LF. Shell scripts must stay LF in the working tree to run under WSL/Linux
  (`sed -i 's/\r$//' scripts/*.sh` if an editor converts them).
