# Step-by-step guide: from the simulation to the robot following the cap wearer

This guide takes you from a fresh clone to the real robot following the person in the red
cap, in three stages:

| Part | Where | What it proves |
| --- | --- | --- |
| [A. At home](#part-a--at-home-detectors-on-clips-then-following-in-simulation) | Laptop (WSL) | Both detectors work on real recorded frames; the following logic works in Gazebo |
| [B. In class: detections and robot](#part-b--in-class-detections-and-robot-nothing-drives) | Lab, cameras attached | Live detections, positions, rates, identity; the robot is reachable; nothing drives |
| [C. Full run](#part-c--full-run-the-robot-follows-the-cap-wearer) | Lab, with the supervisor | The robot follows the owner |

How the parts fit together:

```text
human camera -> rig_human_publisher (pose + cap models) -> /owner_position --\
                                                                              rig_bridge -> /owner/relative_position
robot camera -> rig_robot_publisher (robot model + stickers) -> /robot_position -/            |
                                                                                  owner_follower -> following_guard (LiDAR) -> /cmd_vel
```

The simulation uses the same follower and guard. Only the perception differs: Gazebo cameras
see ArUco markers instead of the YOLO models.

Every command below runs in a **Linux terminal** (WSL Ubuntu 22.04 at home), from the
project folder:

```bash
cd /mnt/c/Users/attil/Desktop/Egyetem/MSC/HU/2_semester_HU/Embodied_Intelligence/Project/Embodied_Intelligence_Project_following
```

Adjust that path to wherever your clone lives.

---

## 0. One-time setup

1. **ROS 2 Humble and the simulation packages:** follow [SIMULATION.md](SIMULATION.md#install-once).
   `bash scripts/run_ros_experiment.sh check` must list everything as OK.
2. **Line endings:** a Windows editor can save scripts with CRLF, and bash then fails. Run
   this again whenever a `.sh` file was edited on Windows:
   ```bash
   sed -i 's/\r$//' scripts/*.sh
   ```
3. **Python environment for the detectors:**
   ```bash
   sudo apt install -y python3.10-venv
   source /opt/ros/humble/setup.bash
   python3 -m venv --system-site-packages ~/rig-venv
   ~/rig-venv/bin/pip install --upgrade pip
   ~/rig-venv/bin/pip install torch==2.5.1 torchvision==0.20.1 --index-url https://download.pytorch.org/whl/cpu
   ~/rig-venv/bin/pip install -r rig/requirements-rig.txt
   ```
4. **Check the clone** (models present and unchanged, all tests):
   ```bash
   RIG_PYTHON=~/rig-venv/bin/python bash scripts/check_fresh_checkout.sh --worktree
   ```
   Expected: `Rig assets OK` and the test summary. The only known failure is
   `test_distractor_marker_does_not_change_selected_owner`. It is the simulation's ArUco
   tracker under the venv's newer OpenCV and does not affect the rig.
5. **Rig settings file:**
   ```bash
   cp rig/rig.env.example rig/rig.env
   ```
   Then edit `rig/rig.env` and set at least:
   ```bash
   RIG_ROS_DOMAIN_ID=42
   RIG_PYTHON=/home/<your-wsl-user>/rig-venv/bin/python
   ```

**Second terminal.** Several steps say "in a second terminal". Open one and prepare it like
this (the domain must match `RIG_ROS_DOMAIN_ID`):

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
```

### Clicking the floor corners

Each detector needs the four corners of the floor rectangle once. A window opens on the
first frame; click them in this order:

| Camera | Order | Shape |
| --- | --- | --- |
| Human | **top-left, top-right, bottom-left, bottom-right** | a "Z" |
| Robot | **bottom-left, bottom-right, top-right, top-left** | around the rectangle |

The window shows the order. A wrong order is refused and you click again. The clicks are
saved in `rig/corners/human.json` and `rig/corners/robot.json` and reused next time. To
click again (new camera position, new rectangle), delete the file. Both cameras must use
the **same physical rectangle**, with corners A, B, C, D as in
[RIG_BRIDGE.md](RIG_BRIDGE.md#calibrate-one-physical-rectangle).

---

## Part A — At home: detectors on clips, then following in simulation

### A1. Human/cap detector on a recorded clip

This test checks that the pose model finds people and that their floor positions make sense.
Haichen's clip has a person **without** the cap, so expect "stranger" and no owner.

In `rig/rig.env`:

```bash
HUMAN_SOURCE=video
HUMAN_VIDEO_FILE=/mnt/c/Users/attil/Desktop/Egyetem/MSC/HU/2_semester_HU/Embodied_Intelligence/cap_detection/cap_detection/cap_Detection/my_robot_pkg_/media/output_robot_not_moving.avi
HUMAN_CALIB_MODE=crop
ROBOT_SOURCE=disabled
```

Run:

```bash
bash scripts/run_rig.sh --check     # must end with "Checks passed"
bash scripts/run_rig.sh             # click the corners (Z order) if asked
```

In the second terminal:

```bash
ros2 topic echo /stranger_position   # x 0-3.6, y 0-2.25 m while visible; 9999 when not seen
ros2 topic echo /owner_position      # always 9999 here (nobody wears the cap)
```

**Pass:**

- The window shows the skeleton labelled `stranger | ID:1`.
- `[rate] human frames processed` reads about 4–5 Hz.
- Positions change by centimetres, not metres.
- At the end of the clip, `END OF CLIP` appears and publishing stops.

Stop with Ctrl+C.

Once a clip **with the cap** exists (Part B, step B5), repeat this with that clip. The
person must then turn `owner`, and `/owner_position` must carry their position.

### A2. Robot detector on a recorded clip

This test checks that the robot model and the red/green stickers give a position and a heading.

In `rig/rig.env`:

```bash
HUMAN_SOURCE=disabled
ROBOT_SOURCE=video
ROBOT_VIDEO_FILE=/mnt/c/Users/attil/Desktop/Egyetem/MSC/HU/2_semester_HU/Embodied_Intelligence/cap_detection/cap_detection/cap_Detection/my_robot_pkg_/media/output_robot_not_moving.avi
ROBOT_CALIB_MODE=crop
```

Run `bash scripts/run_rig.sh` and click the corners in the "around" order. In the second
terminal:

```bash
ros2 topic hz /robot_position        # >= 4 Hz
ros2 topic echo /robot_position      # x, y inside the rectangle; theta steady
```

**Pass:**

- The "Tracking" window shows the robot box with both sticker dots.
- The rate is 4 Hz or more.
- The position is steady and inside the rectangle (the robot in this clip stands still).
- At the end of the clip, publishing stops.

### A3. Robot following in simulation

This test checks the follower, the LiDAR guard and (optionally) obstacle avoidance on a
simulated robot. It needs no models: the Gazebo cameras see ArUco markers on the robot and
on the "owner" stand. It uses ROS domain 30, separate from the rig.

```bash
bash scripts/run_ros_experiment.sh follow-demo               # with the Gazebo window
bash scripts/run_ros_experiment.sh follow-demo --obstacles   # plus three obstacles and avoidance
# add --headless on a slow machine
```

Each stage is checked automatically and printed: cameras up, owner seen and approached
to 0.9–1.2 m, a scripted walk through three waypoints, owner removed (the robot must stop),
owner respawned. **Pass:** it prints `Demo walk complete`. Gazebo keeps running afterwards
so you can move the owner yourself:

```bash
python3 scripts/room_target.py move --x 1.5 --y 0.5
python3 scripts/room_target.py remove
python3 scripts/room_target.py spawn
```

Ctrl+C stops everything. Details are in [DEMO.md](DEMO.md) and [OBSTACLES.md](OBSTACLES.md).

> **What Part A cannot prove:** live cameras and rates, the cap model on a real cap (no
> clip with the cap exists yet), the real LiDAR, and the real robot base. Part B covers those.

---

## Part B — In class: detections and robot (nothing drives)

In this whole part, `run_rig.sh` sends the guarded command only to
`/following/safe_cmd_vel`. The robot never receives a command.

**Bring:**

- tape measure and floor tape
- the red cap
- a printed chessboard (for calibrating the robot camera)
- a second person to act as the stranger

Use a **native Linux laptop** with both Basler cameras on USB if you can. WSL usually
cannot see USB cameras.

The full checklist with all values to record is [CLASS_TEST.md](CLASS_TEST.md). This is the
short version.

### B1. Identify the cameras

```bash
~/rig-venv/bin/python -c "from pypylon import pylon; print([(d.GetSerialNumber(), d.GetFriendlyName()) for d in pylon.TlFactory.GetInstance().EnumerateDevices()])"
```

The human camera is 40399455 (from Haichen's script); the other one is the robot camera.
Write both serials into `rig/rig.env`, and set the robot camera's serial in
`rig/assets/robot/calibration.json`.

### B2. Measure and tape the floor rectangle

Tape the four corners of the area both cameras see. Label them A (bottom-left), B, C, D
going counter-clockwise, as in [RIG_BRIDGE.md](RIG_BRIDGE.md#calibrate-one-physical-rectangle).
Measure them and set:

```bash
RIG_PLANE_WIDTH_M=<A to B in metres>
RIG_PLANE_HEIGHT_M=<A to D in metres>
```

Also tape three marks at known positions, e.g. (1.0, 1.0), (2.5, 1.0) and (1.0, 2.0)
measured from A.

### B3. (If there is time) calibrate the robot camera

The robot camera's calibration is a copy of the human camera's. To calibrate it properly,
follow [CLASS_TEST.md step 3](CLASS_TEST.md#3-calibrate-the-robot-cameras-intrinsics).

### B4. Live detections with both cameras

In `rig/rig.env`:

```bash
HUMAN_SOURCE=camera
ROBOT_SOURCE=camera
HUMAN_CAMERA_SERIAL=40399455
ROBOT_CAMERA_SERIAL=<robot camera serial>
# remove or comment out the *_VIDEO_FILE and *_CALIB_MODE=crop lines
```

```bash
rm -f rig/corners/human.json rig/corners/robot.json   # the clips' clicks do not fit the live cameras
bash scripts/run_rig.sh --check
bash scripts/run_rig.sh                               # click the TAPED corners in both windows
```

In the second terminal, check the following. Write the results in the table at the end
of [CLASS_TEST.md](CLASS_TEST.md).

| Check | How | Pass |
| --- | --- | --- |
| Rates | `ros2 topic hz /owner_position` and `/robot_position` | 4 Hz or more each |
| Owner acquired | Put on the cap and stand in the field | The window labels you `owner`, and `/owner_position` is not 9999 |
| Owner position | Stand on each taped mark; `ros2 topic echo /owner_position` (room x = x, room y = H − y) | Within about 15 cm. If there is a consistent shift, set `RIG_HUMAN_OFFSET_X_M` / `_Y_M` to it and restart |
| Robot position | Robot on a taped mark; `ros2 topic echo /robot_position` | Within about 15 cm |
| Relative position | Stand 1.5 m ahead / left / right of the robot; `ros2 topic echo /owner/relative_position` | x forward, y left, matching. If ahead and behind are swapped, set `robot_heading_offset_rad: 3.14159` in `config/rig_bridge.yaml` |
| Cap removed (R2) | Take the cap off and keep walking | Still labelled `owner` |
| Stranger | Second person walks in and crosses you | Labels stay correct, or recover once the cap is seen again |
| Loss | Cover the robot's stickers | `ros2 topic echo /owner/visible` goes false within about 1 s |
| Follower intent | `ros2 topic echo /following/cmd_vel` | Forward when you are more than 1.1 m ahead, turning toward you, zero when you leave |

`/following/safe_cmd_vel` stays at zero here, because the guard gets no `/scan` on the rig
domain. That is expected.

### B5. Record clips for later (most important)

```bash
~/rig-venv/bin/python scripts/rig_record.py --human 40399455 --robot <robot serial> --seconds 90
```

The last line must say the skew is OK. Record these five sessions:

1. Owner with the cap walks around the still robot.
2. Owner takes the cap off and keeps walking.
3. A stranger crosses between the owner and the robot.
4. The owner leaves the field and comes back.
5. The robot is driven by teleop while the owner stands still.

Copy `recordings/` to the team drive; it is not committed. These clips let you run the
whole detection chain at home: see [Paired replay](#paired-replay-at-home-after-class).

### B6. The robot on the network (read-only)

With the supervisor, follow [ROBOT.md](ROBOT.md) to connect to the robot. Write down:

- the robot's **ROS domain**
- its **command topic**
- what `/scan` looks like:
  ```bash
  ros2 topic echo /scan --once --qos-reliability best_effort
  ```
  Note the frame, whether it covers 360°, and the "no return" value (`inf`, `0` or `nan`).

Together these decide whether Part C can run as is. See the
["Before driving" table](CLASS_TEST.md#before-driving-conditional-fixes-none-implemented-yet).

---

## Part C — Full run: the robot follows the cap wearer

> **Only with the supervisor present and someone on the robot's physical stop.** This is
> the only part where commands reach the robot. `drive:=true` has been tested only in
> simulation so far.

### C0. Preconditions (all must be true)

- [ ] Part B passed: rates of 4 Hz or more, positions within about 15 cm, owner acquired
      and kept.
- [ ] Every row of the ["Before driving" table](CLASS_TEST.md#before-driving-conditional-fixes-none-implemented-yet)
      is resolved for this robot:
  - ROS domain
  - LiDAR "no return" format and frame
  - footprint values in the guard
  - command topic and its timeout
- [ ] The robot base was moved with the supervisor's own controller, and it stops when
      that controller stops.

### C1. Start the robot

Use the supervisor's normal bringup on the robot ([ROBOT.md](ROBOT.md)). On the laptop,
confirm that you receive its data:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=<robot domain> ROS_LOCALHOST_ONLY=0
ros2 topic echo /scan --once --qos-reliability best_effort    # a real message must arrive
```

### C2. Dry run on the robot's network (still no motion)

In `rig/rig.env`, set `RIG_ROS_DOMAIN_ID=<robot domain>` and `RIG_LOCALHOST_ONLY=0`, then
run `bash scripts/run_rig.sh`.

> `run_rig.sh` refuses domain 30. If the robot uses 30, either move it to another domain
> with the supervisor, or skip to C3 (manual start).

Because the guard now receives the real `/scan`, check that:

- `ros2 topic echo /following/safe_cmd_vel` moves when you walk away and is zero when you
  stand within 1.1 m.
- The guard log shows no repeated stop reason (`invalid scan reading`,
  `unexpected scan frame`, ...).

Stop with Ctrl+C.

### C3. Drive

`run_rig.sh` never drives, so start the parts yourself, each in its own terminal. In every
terminal, first run:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=<robot domain> ROS_LOCALHOST_ONLY=0
export PLANE_WIDTH_M=<W> PLANE_HEIGHT_M=<H>
cd <project folder>
```

Terminal 1 — human detector (it reuses the corners clicked in Part B):

```bash
SOURCE=camera CAMERA_SERIAL=40399455 CORNERS_FILE=rig/corners/human.json \
  ~/rig-venv/bin/python scripts/rig_human_publisher.py
```

Terminal 2 — robot detector:

```bash
SOURCE=camera CAMERA_SERIAL=<robot serial> CORNERS_FILE=rig/corners/robot.json \
  ~/rig-venv/bin/python scripts/rig_robot_publisher.py
```

Terminal 3 — bridge, follower and guard, **driving**:

```bash
ros2 launch ./launch/room_follow.launch.py source:=rig drive:=true \
  plane_width_m:=<W> plane_height_m:=<H> \
  human_offset_x_m:=<from B4, or 0> human_offset_y_m:=<from B4, or 0>
# add avoid:=true for obstacle avoidance (only after B/C dry runs with obstacles)
```

`drive:=true` sends the guarded command to `/cmd_vel`. If the robot listens on another
topic, add `--ros-args -r /cmd_vel:=<robot topic>` to the guard, or change the remap in
`launch/room_follow.launch.py`.

**First motion, in this order:**

1. **Wheels off the ground.** Walk in front of the cameras with the cap. The wheels should
   turn the right way. Stop Terminal 3 (Ctrl+C): the wheels must stop. Pull the network:
   the wheels must stop.
2. **On the floor, no obstacles.** Stand 2 m in front of the robot with the cap. It drives
   to about 1 m and stops. Walk slowly (the robot is limited to 0.12 m/s): it turns and
   follows. Step out of the field: it stops within about a second.
3. **Cap off while walking:** it keeps following you (R2).
4. **A stranger crosses:** watch which person it follows. Stop at once if it switches.
5. **Obstacles** (with `avoid:=true`): one first, then the three-obstacle layout (about
   2.6 m between centres).

### C4. Stop

Press Ctrl+C in Terminal 3 first; it stops the commands. Then stop the two detectors. The
physical stop always takes priority.

---

## Paired replay at home (after class)

With a recorded session from B5, you can replay both cameras at once and watch the whole
chain decide what the robot would do. In `rig/rig.env`:

```bash
HUMAN_SOURCE=video
ROBOT_SOURCE=video
HUMAN_VIDEO_FILE=recordings/<session>/human.mp4
ROBOT_VIDEO_FILE=recordings/<session>/robot.mp4
```

Paired replay needs saved corners for both clips. If you don't have them yet, replay each
clip alone once with the other source set to `disabled`, and click. Then run
`bash scripts/run_rig.sh`; both clips start together about 20 s later. In the second
terminal:

```bash
ros2 topic echo /owner/relative_position   # where the owner is relative to the robot
ros2 topic echo /following/cmd_vel         # what the robot would do
```

---

## Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| `$'\r': command not found` or odd bash errors | CRLF line endings | `sed -i 's/\r$//' scripts/*.sh` |
| `Corners refused ... crossed` / `mirrored` | Wrong click order | Human: Z order TL, TR, BL, BR. Robot: BL, BR, TR, TL |
| `saved corners ... unusable` | An old corners file in the wrong order | Delete `rig/corners/<camera>.json` and click again |
| Positions jump by metres | Wrong corners or a wrong rectangle | Delete the corners file and click the taped corners |
| `frames are 1920x1200 but the calibration is for 1900x1200` | An older clip without a sensor offset | Set `*_CALIB_MODE=crop` for that clip |
| Human rate below 4 Hz | Slow CPU (WSL is about half the native speed) | Raise `CAP_EVERY_N` to 4, lower `POSE_IMGSZ` to 416, or use a laptop with an NVIDIA GPU |
| `/owner/visible` always false | One input missing or stale, or the owner was never acquired | Check that both `/owner_position` (not 9999) and `/robot_position` publish |
| Guard never moves (`waiting for scan`, `invalid scan reading`) | No `/scan`, or the LiDAR reports 0/NaN | Expected on the dry rig; on the robot see the "Before driving" table |
| `ROS domain 30 is the simulation's` | The rig domain is set to 30 | Use another domain, or the manual start in C3 |
| Git errors in WSL (`not a git repository`) | This worktree was created by Windows Git | Run git from Windows; `check_fresh_checkout.sh` handles it itself |
