#!/usr/bin/env bash
# LOCAL DRY RUN of the real-camera rig: human publisher + robot publisher + rig bridge,
# follower and guard.  drive stays false, so guarded commands go only to
# /following/safe_cmd_vel; nothing here commands a physical robot (see docs/ROBOT.md).
#
#   bash scripts/run_rig.sh [--check]
#
# Settings come from rig/rig.env (copy rig/rig.env.example).  Each publisher's source is
# HUMAN_SOURCE / ROBOT_SOURCE = camera | video | disabled.  --check validates the
# configuration, models, calibration, clips and camera serials, then exits without
# starting anything.
# This script does NOT use run_ros_experiment.sh, whose simulation settings force domain 30.
set -eo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
check_only=0
case "${1:-}" in
  "") ;;
  --check) check_only=1 ;;
  -h | --help) sed -n '2,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
  *) printf 'Usage: bash scripts/run_rig.sh [--check]\n' >&2; exit 2 ;;
esac

fail() {
  printf 'error: %s\n' "$*" >&2
  exit 2
}

env_file="${RIG_ENV:-$ROOT/rig/rig.env}"
[[ -f "$env_file" ]] || fail "missing $env_file; copy rig/rig.env.example to rig/rig.env and fill it in"

source "${RIG_ROS_SETUP:-/opt/ros/humble/setup.bash}" # RIG_ROS_SETUP: non-default ROS install
# Load rig.env AFTER ROS setup so its domain wins; tolerate Windows line endings.
set -a
# shellcheck disable=SC1090
source <(tr -d '\r' <"$env_file")
set +a

domain="${RIG_ROS_DOMAIN_ID:-}"
[[ "$domain" =~ ^[0-9]+$ ]] && ((10#$domain <= 232)) || fail "RIG_ROS_DOMAIN_ID must be an integer 0-232 (got '$domain')"
domain=$((10#$domain))
((domain != 30)) || fail "ROS domain 30 is the simulation's; choose another RIG_ROS_DOMAIN_ID"
localhost="${RIG_LOCALHOST_ONLY:-1}"
[[ "$localhost" == 0 || "$localhost" == 1 ]] || fail "RIG_LOCALHOST_ONLY must be 0 or 1"

# ---- sources ---------------------------------------------------------------------------
human_source="${HUMAN_SOURCE:-camera}"
robot_source="${ROBOT_SOURCE:-camera}"
for pair in "HUMAN_SOURCE=$human_source" "ROBOT_SOURCE=$robot_source"; do
  [[ "${pair#*=}" =~ ^(camera|video|disabled)$ ]] || fail "${pair%%=*} must be camera, video or disabled (got '${pair#*=}')"
done
[[ "$human_source" != disabled || "$robot_source" != disabled ]] || fail "both sources are disabled; nothing to run"

human_serial="${HUMAN_CAMERA_SERIAL:-}"
robot_serial="${ROBOT_CAMERA_SERIAL:-}"
if [[ "$human_source" == camera && "$robot_source" == camera ]]; then
  [[ -n "$human_serial" && -n "$robot_serial" ]] || fail "set both HUMAN_CAMERA_SERIAL and ROBOT_CAMERA_SERIAL"
  [[ "$human_serial" != "$robot_serial" ]] || fail "HUMAN_CAMERA_SERIAL and ROBOT_CAMERA_SERIAL must differ"
elif [[ "$human_source" == camera ]]; then
  [[ -n "$human_serial" ]] || fail "HUMAN_SOURCE=camera needs HUMAN_CAMERA_SERIAL"
elif [[ "$robot_source" == camera ]]; then
  [[ -n "$robot_serial" ]] || fail "ROBOT_SOURCE=camera needs ROBOT_CAMERA_SERIAL"
fi

# ---- one measured rectangle for both publishers and the bridge (docs/RIG_BRIDGE.md) ----
number='^[0-9]+([.][0-9]+)?$'
signed='^-?[0-9]+([.][0-9]+)?$'
plane_w="${RIG_PLANE_WIDTH_M:-3.60}"
plane_h="${RIG_PLANE_HEIGHT_M:-2.25}"
offset_x="${RIG_HUMAN_OFFSET_X_M:-0.0}"
offset_y="${RIG_HUMAN_OFFSET_Y_M:-0.0}"
[[ "$plane_w" =~ $number && "$plane_h" =~ $number ]] || fail "RIG_PLANE_WIDTH_M / RIG_PLANE_HEIGHT_M must be positive numbers in metres"
[[ "$offset_x" =~ $signed && "$offset_y" =~ $signed ]] || fail "RIG_HUMAN_OFFSET_X_M / RIG_HUMAN_OFFSET_Y_M must be numbers in metres"
[[ -n "${RIG_PLANE_WIDTH_M:-}" && -n "${RIG_PLANE_HEIGHT_M:-}" ]] \
  || printf 'warning: RIG_PLANE_WIDTH_M/HEIGHT_M not set; using the 3.60 x 2.25 m placeholder\n' >&2

# ---- paths: resolved once; the checker and the publishers receive the same values -------
assets="$ROOT/rig/assets"
human_pose="${HUMAN_POSE_MODEL:-$assets/human/pose.pt}"
human_cap="${HUMAN_CAP_MODEL:-$assets/human/cap.pt}"
human_calib="${HUMAN_CALIB_DIR:-$assets/human}"
robot_model="${ROBOT_MODEL:-$assets/robot/robot.pt}"
robot_calib="${ROBOT_CALIB_DIR:-$assets/robot}"
robot_toy="${ROBOT_TOY_MODEL:-$assets/robot/toy.pt}"
if [[ -n "${ROBOT_TOY_MODEL:-}" && ! -f "$ROBOT_TOY_MODEL" ]]; then
  fail "ROBOT_TOY_MODEL is set but is not a file: $ROBOT_TOY_MODEL"
fi
human_corners="${HUMAN_CORNERS_FILE:-$ROOT/rig/corners/human.json}"
robot_corners="${ROBOT_CORNERS_FILE:-$ROOT/rig/corners/robot.json}"
human_video="${HUMAN_VIDEO_FILE:-}"
robot_video="${ROBOT_VIDEO_FILE:-}"
[[ "$human_source" != video || -n "$human_video" ]] || fail "HUMAN_SOURCE=video needs HUMAN_VIDEO_FILE"
[[ "$robot_source" != video || -n "$robot_video" ]] || fail "ROBOT_SOURCE=video needs ROBOT_VIDEO_FILE"
human_loop="${HUMAN_VIDEO_LOOP:-0}"
robot_loop="${ROBOT_VIDEO_LOOP:-0}"
pacing="${RIG_VIDEO_PACING:-realtime}"
human_calib_mode="${HUMAN_CALIB_MODE:-strict}"
robot_calib_mode="${ROBOT_CALIB_MODE:-strict}"
for pair in "HUMAN_CALIB_MODE=$human_calib_mode" "ROBOT_CALIB_MODE=$robot_calib_mode"; do
  [[ "${pair#*=}" =~ ^(strict|crop|scale)$ ]] || fail "${pair%%=*} must be strict, crop or scale (got '${pair#*=}')"
done
python="${RIG_PYTHON:-python3}"

# ---- paired replay: both clips on one timeline ------------------------------------------
replay_t0="" pair_origin="" human_times="" robot_times=""
if [[ "$human_source" == video && "$robot_source" == video ]]; then
  [[ "$human_loop" == 0 && "$robot_loop" == 0 ]] || fail "paired replay cannot loop; set HUMAN_VIDEO_LOOP=0 and ROBOT_VIDEO_LOOP=0"
  [[ -f "$human_corners" && -f "$robot_corners" ]] \
    || fail "paired replay needs saved corners ($human_corners, $robot_corners); run each clip alone once to click them"
  human_times="${HUMAN_FRAME_TIMES:-${human_video%.*}.frames.csv}"
  robot_times="${ROBOT_FRAME_TIMES:-${robot_video%.*}.frames.csv}"
  [[ -f "$human_times" && -f "$robot_times" ]] \
    || fail "paired replay needs both frame-time sidecars ($human_times, $robot_times) from scripts/rig_record.py"
fi

printf '== Rig configuration ==\n'
printf '  ROS domain %s, localhost-only %s, python %s\n' "$domain" "$localhost" "$python"
printf '  plane %s x %s m, human offset (%s, %s) m\n' "$plane_w" "$plane_h" "$offset_x" "$offset_y"
printf '  human: %s %s | pose %s | cap %s | calibration %s | corners %s\n' \
  "$human_source" "${human_video:-$human_serial}" "$human_pose" "$human_cap" "$human_calib" "$human_corners"
printf '  robot: %s %s | model %s | toy %s | calibration %s | corners %s\n' \
  "$robot_source" "${robot_video:-$robot_serial}" "$robot_model" "$robot_toy" "$robot_calib" "$robot_corners"

"$python" "$ROOT/scripts/check_rig_assets.py" \
  --manifest "$assets/manifest.json" \
  --human-source "$human_source" --robot-source "$robot_source" \
  --human-video "$human_video" --robot-video "$robot_video" \
  --human-calib-mode "$human_calib_mode" --robot-calib-mode "$robot_calib_mode" \
  --human-pose "$human_pose" --human-cap "$human_cap" --human-calib "$human_calib" \
  --robot-model "$robot_model" --robot-toy "$robot_toy" --robot-calib "$robot_calib" \
  --human-serial "$human_serial" --robot-serial "$robot_serial"

if ((check_only)); then
  printf 'Checks passed (--check): nothing started.\n'
  exit 0
fi
[[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]] || fail "no DISPLAY: the publishers open corner-click and preview windows"

if [[ -n "$human_times" ]]; then
  pair_origin="$("$python" "$ROOT/scripts/rig_capture.py" pair-start "$human_times" "$robot_times")"
  replay_t0="$(( $(date +%s) + ${RIG_REPLAY_DELAY_S:-20} ))"
  printf '== Paired replay: both clips start together at %s (in %ss, after model loading).\n' \
    "$replay_t0" "${RIG_REPLAY_DELAY_S:-20}"
fi

export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY="$localhost"
# shellcheck source=scripts/supervise.sh
source "$ROOT/scripts/supervise.sh"
supervise_init

printf '== LOCAL DRY RUN: guarded commands go to /following/safe_cmd_vel only. ==\n'
printf '== Click each window'"'"'s floor corners (see docs/RIG_BRIDGE.md) unless saved, then check rates:\n'
printf '   ros2 topic hz /owner_position ; ros2 topic hz /robot_position   (aim for >= 4 Hz each)\n'

common=(PLANE_WIDTH_M="$plane_w" PLANE_HEIGHT_M="$plane_h" VIDEO_PACING="$pacing"
        REPLAY_T0="$replay_t0" REPLAY_PAIR_START="$pair_origin")
if [[ "$human_source" != disabled ]]; then
  start_child human_publisher env "${common[@]}" \
    SOURCE="$human_source" VIDEO_FILE="$human_video" VIDEO_LOOP="$human_loop" FRAME_TIMES="$human_times" \
    CAMERA_SERIAL="$human_serial" CALIB_DIR="$human_calib" CALIB_MODE="$human_calib_mode" \
    CORNERS_FILE="$human_corners" \
    POSE_MODEL="$human_pose" CAP_MODEL="$human_cap" \
    "$python" "$ROOT/scripts/rig_human_publisher.py"
fi
if [[ "$robot_source" != disabled ]]; then
  start_child robot_publisher env "${common[@]}" \
    SOURCE="$robot_source" VIDEO_FILE="$robot_video" VIDEO_LOOP="$robot_loop" FRAME_TIMES="$robot_times" \
    CAMERA_SERIAL="$robot_serial" CALIB_DIR="$robot_calib" CALIB_MODE="$robot_calib_mode" \
    CORNERS_FILE="$robot_corners" \
    ROBOT_MODEL="$robot_model" TOY_MODEL="$robot_toy" \
    "$python" "$ROOT/scripts/rig_robot_publisher.py"
fi
start_child bridge_follower ros2 launch "$ROOT/launch/room_follow.launch.py" source:=rig drive:=false \
  plane_width_m:="$plane_w" plane_height_m:="$plane_h" \
  human_offset_x_m:="$offset_x" human_offset_y_m:="$offset_y"

watch_children
