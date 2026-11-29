#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Rig human/cap publisher: owner (red cap) and stranger floor positions as Pose2D.

Based on Haichen's cap_pose_publisher_stable_identity.py. The detection models,
thresholds, cap-to-head association, tracker and owner hysteresis are the same; the
identity logic lives in owner_identity.py (see its docstring for the time-based
thresholds and the current-observation rule). What differs from the original is in
rig/README.md. In short:

  * Source: SOURCE=camera (Basler by CAMERA_SERIAL, never guessed) or SOURCE=video
    (VIDEO_FILE replayed in real time; see rig_capture.VideoSource). At the end of a
    clip the publisher keeps running and publishes nothing.
  * Geometry (docs/RIG_BRIDGE.md): clicks TL, TR, BL, BR = physical corners D, C, A, B,
    mapped onto the measured PLANE_WIDTH_M x PLANE_HEIGHT_M. No 0.20 m offset and no
    out-of-bounds rejection here; the bridge does the field check.
  * /owner_position: the owner's ankle midpoint, only when the owner's track was
    detected in this frame with both ankles visible; otherwise x = y = 9999 (the
    bridge treats that as "not visible" at once). The owner stays the owner after
    the cap is removed, for as long as the track lives (R2).
  * Corners: CORNERS_FILE is loaded if it exists and matches this camera, frame size
    and plane; otherwise the clicks are saved to it.
  * Calibration is required; its calibration.json resolution must match the frames
    (CALIB_MODE: see check_rig_assets.resolve_intrinsics).
Nothing is downloaded at runtime.
"""

import os

if os.name != "nt":  # VM-friendly HighGUI settings (must precede importing cv2)
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    os.environ.setdefault("QT_X11_NO_MITSHM", "1")
    os.environ.setdefault("QT_OPENGL", "software")
os.environ.setdefault("YOLO_AUTOINSTALL", "false")
os.environ.setdefault("YOLO_OFFLINE", "true")

import sys
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import cv2
    import numpy as np
except ImportError:  # the logic is testable with fakes when these are absent
    cv2 = np = None

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rig_capture import RateMonitor, load_corners, make_source, require_file, save_corners, source_settings

if np is not None:
    import owner_identity as oi
    import rig_plane

REPO = Path(__file__).resolve().parents[1]
ASSET_DIR = REPO / "rig" / "assets" / "human"
OWNER_TOPIC, STRANGER_TOPIC = "owner_position", "stranger_position"
INVALID_POSE = (9999.0, 9999.0, 0.0)

CAM_WIDTH, CAM_HEIGHT = 1900, 1200
DISPLAY_SCALE = 0.60
CLICK_SCALE = 0.5
POSE_CONF_THRES = 0.25
KPT_CONF_THRES = 0.20
WIN = "Human + Cap - stable owner/stranger"

LEFT_KPTS = {1, 3, 5, 7, 9, 11, 13, 15}
RIGHT_KPTS = {2, 4, 6, 8, 10, 12, 14, 16}
SKELETON_PAIRS = [(5, 7), (7, 9), (6, 8), (8, 10), (11, 13), (13, 15), (12, 14), (14, 16),
                  (5, 6), (11, 12), (5, 11), (6, 12)]
COL_LEFT, COL_RIGHT, COL_MID = (0, 0, 255), (0, 255, 0), (220, 220, 220)
COL_OWNER, COL_STRANGER, COL_CAP = (255, 0, 0), (0, 255, 255), (170, 0, 170)
FONT = 0  # cv2.FONT_HERSHEY_SIMPLEX


# ========================= DETECTION + IDENTITY =========================

def _boxes(result):
    boxes = getattr(result, "boxes", None)
    if boxes is None or len(boxes) == 0:
        return np.empty((0, 4), np.float32), np.empty((0,), np.float32)
    return (boxes.xyxy.cpu().numpy().astype(np.float32),
            boxes.conf.cpu().numpy().astype(np.float32))


def _keypoints(result, kpt_conf):
    keypoints = getattr(result, "keypoints", None)
    if keypoints is None:
        return np.empty((0, 17, 2), np.float32)
    xy = keypoints.xy.cpu().numpy().astype(np.float32)
    conf = keypoints.conf.cpu().numpy().astype(np.float32) if keypoints.conf is not None else None
    return oi.sanitize_keypoints(xy, conf, kpt_conf)


@dataclass
class HumanResult:
    owner_pose: object        # (x, y, theta) plane metres/radians, or None
    stranger_pose: object
    identity: object          # owner_identity.FrameIdentity
    boxes: object
    kps: object
    cap_boxes: object
    cap_conf: object


def speed_settings(environ=None):
    """(CAP_EVERY_N, POSE_IMGSZ, CAP_IMGSZ); defaults 3, 480, 640.

    Measured on a 6-thread laptop CPU: pose 200 ms at 640 / 155 ms at 480, cap 280 ms at
    640. The cap model runs every Nth frame only; caps are small, so it keeps 640.
    """
    environ = os.environ if environ is None else environ
    values = []
    for name, default, check in (("CAP_EVERY_N", 3, lambda v: v >= 1),
                                 ("POSE_IMGSZ", 480, lambda v: v >= 32 and v % 32 == 0),
                                 ("CAP_IMGSZ", 640, lambda v: v >= 32 and v % 32 == 0)):
        text = str(environ.get(name, "")).strip()
        try:
            value = int(text) if text else default
        except ValueError:
            raise RuntimeError(f"{name} must be an integer, got {text!r}") from None
        if not check(value):
            raise RuntimeError(f"{name}={value} is invalid (CAP_EVERY_N >= 1; sizes multiples of 32)")
        values.append(value)
    return tuple(values)


class HumanProcessor:
    """frame -> owner/stranger plane poses. Models need __call__(frame, conf, verbose, imgsz)."""

    def __init__(self, pose_model, cap_model, homography, identity_config=None,
                 cap_conf=0.30, pose_conf=POSE_CONF_THRES, cap_every=1, pose_imgsz=None,
                 cap_imgsz=None):
        self.pose_model, self.cap_model, self.H = pose_model, cap_model, homography
        self.cap_conf, self.pose_conf = cap_conf, pose_conf
        self.cap_every, self.pose_imgsz, self.cap_imgsz = max(1, int(cap_every)), pose_imgsz, cap_imgsz
        self.config = identity_config or oi.IdentityConfig()
        self.identity = oi.IdentityPipeline(self.config)
        self.frames = 0

    def reset(self):
        self.identity.reset()
        self.frames = 0

    def process(self, frame, now):
        pose_result = self.pose_model(frame, conf=self.pose_conf, verbose=False, imgsz=self.pose_imgsz)[0]
        boxes, conf = _boxes(pose_result)
        kps = _keypoints(pose_result, self.config.kpt_conf_thres)
        if len(kps) != len(boxes):  # defensive: keypoints and boxes must pair up
            kps = np.full((len(boxes), 17, 2), np.nan, np.float32)
        keep = conf >= self.pose_conf
        boxes, kps, conf = oi.keep_top_two_people(boxes[keep], kps[keep], conf[keep])
        evaluate_cap = self.frames % self.cap_every == 0
        self.frames += 1
        if evaluate_cap:
            cap_boxes, cap_conf = _boxes(self.cap_model(frame, conf=self.cap_conf, verbose=False,
                                                        imgsz=self.cap_imgsz)[0])
            ident = self.identity.update(now, boxes, kps, conf, cap_boxes, cap_conf)
        else:  # no cap inference on this frame: no evidence either way
            cap_boxes, cap_conf = np.empty((0, 4), np.float32), np.empty((0,), np.float32)
            ident = self.identity.update(now, boxes, kps, conf, None, None)

        def pose_of(index):
            return None if index is None else oi.ground_pose_from_ankles(kps[index], self.H)

        return HumanResult(pose_of(ident.owner_detection), pose_of(ident.stranger_detection),
                           ident, boxes, kps, cap_boxes, cap_conf)


def message_values(pose):
    """Pose2D fields for a pose, or the 9999 'not visible' sentinel."""
    return INVALID_POSE if pose is None else tuple(float(v) for v in pose)


# ========================= DRAWING =========================

def put_label(img, text, org, bg=(255, 255, 255), fg=(0, 0, 0), scale=0.6, thickness=2):
    (tw, th), baseline = cv2.getTextSize(text, FONT, scale, thickness)
    x, y = int(org[0]), int(org[1])
    cv2.rectangle(img, (x, y - th - baseline - 4), (x + tw + 6, y + 4), bg, -1)
    cv2.putText(img, text, (x + 3, y - 4), FONT, scale, fg, thickness)


def draw(canvas, result, fps, extra=""):
    ident = result.identity
    for ci, box in enumerate(result.cap_boxes):
        x1, y1, x2, y2 = map(int, box)
        colour = COL_OWNER if ci == ident.owner_cap_index else COL_CAP
        cv2.rectangle(canvas, (x1, y1), (x2, y2), colour, 2)
        put_label(canvas, f"cap {float(result.cap_conf[ci]):.2f}", (x1, y1))
    for pi, box in enumerate(result.boxes):
        x1, y1, x2, y2 = map(int, box)
        track = ident.detection_to_track.get(pi)
        owner = pi == ident.owner_detection
        colour = COL_OWNER if owner else COL_STRANGER
        cv2.rectangle(canvas, (x1, y1), (x2, y2), colour, 2)
        role = "owner" if owner else ("pending" if track == ident.pending_track else "stranger")
        put_label(canvas, f"{role} | ID:{track}", (x1, y1 - 6), bg=colour,
                  fg=(255, 255, 255) if owner else (0, 0, 0))
        kps = result.kps[pi]
        valid = np.isfinite(kps).all(axis=1)
        for k, (px, py) in enumerate(kps):
            if valid[k]:
                cv2.circle(canvas, (int(px), int(py)), 3,
                           COL_LEFT if k in LEFT_KPTS else COL_RIGHT if k in RIGHT_KPTS else COL_MID, -1)
        for a, b in SKELETON_PAIRS:
            if valid[a] and valid[b]:
                cv2.line(canvas, tuple(map(int, kps[a])), tuple(map(int, kps[b])), COL_MID, 2)
        pose = result.owner_pose if owner else (result.stranger_pose if pi == ident.stranger_detection else None)
        if pose is not None:
            put_label(canvas, f"X:{pose[0]:.2f} Y:{pose[1]:.2f} m", (x1, y2 + 22))
    status = f"people {len(result.boxes)} | caps {len(result.cap_boxes)} | owner ID {ident.owner_track}"
    if ident.pending_track is not None:
        status += f" | pending ID {ident.pending_track}: {ident.pending_count}"
    put_label(canvas, status, (14, 36), bg=(230, 230, 230))
    put_label(canvas, f"FPS {fps:.1f} {extra}", (14, 72), bg=(230, 230, 230))
    return canvas


# ========================= SETUP HELPERS =========================

def pick_corners(frame, scale=CLICK_SCALE, win="Click floor corners TL, TR, BL, BR (= D, C, A, B); q aborts"):
    points = []
    display = cv2.resize(frame.copy(), None, fx=scale, fy=scale)
    cv2.putText(display, "Order: 1 top-left, 2 top-right, 3 bottom-left, 4 bottom-right (a Z)",
                (12, 28), FONT, 0.7, (0, 255, 255), 2)

    def click(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and len(points) < 4:
            points.append((x / scale, y / scale))
            cv2.circle(display, (x, y), 5, (0, 255, 0), -1)
            cv2.putText(display, str(len(points)), (x + 7, y - 7), FONT, 0.7, (0, 255, 0), 2)
            cv2.imshow(win, display)

    cv2.imshow(win, display)
    cv2.setMouseCallback(win, click)
    while len(points) < 4:
        if cv2.waitKey(20) & 0xFF in (27, ord("q")):
            break
    cv2.destroyWindow(win)
    return points


def corners_meta(serial, width, height, plane):
    return dict(camera="human", serial=serial or "", frame_width=width, frame_height=height,
                click_width=width, click_height=height, plane_width_m=plane[0],
                plane_height_m=plane[1], order=rig_plane.CLICK_ORDER["human"])


def get_corners(path, frame, meta, attempts=3):
    if path and Path(path).is_file():
        points = load_corners(path, meta)
        try:
            rig_plane.check_corner_clicks("human", points)
        except ValueError as error:
            raise RuntimeError(f"saved corners {path} are unusable: {error} "
                               "Delete the file and click again.") from None
        print(f"Corners loaded from {path}", flush=True)
        return points
    for attempt in range(attempts):
        points = pick_corners(frame)
        if len(points) != 4:
            raise RuntimeError("corner selection aborted (need TL, TR, BL, BR)")
        try:
            rig_plane.check_corner_clicks("human", points)
            break
        except ValueError as error:
            print(f"Corners refused ({attempt + 1}/{attempts}): {error}", flush=True)
    else:
        raise RuntimeError("no valid corner clicks; " + rig_plane.CLICK_HINT["human"])
    if path:
        save_corners(path, points, meta)
        print(f"Corners saved to {path}", flush=True)
    return points


def configure_camera(camera):
    try:
        camera.Width.SetValue(CAM_WIDTH)
        camera.Height.SetValue(CAM_HEIGHT)
    except Exception as error:
        print(f"Resolution set warning: {error}", flush=True)
    # Uncapped, this camera streams ~150 fps; with LatestImageOnly almost all of those
    # frames are discarded, but transferring them (worst over usbipd in WSL) costs about a
    # CPU core that inference needs. 10 fps, like the robot publisher and rig_record.py.
    try:
        camera.AcquisitionFrameRateEnable.SetValue(True)
        camera.AcquisitionFrameRate.SetValue(10.0)
    except Exception as error:
        print(f"Frame rate set warning: {error}", flush=True)


def first_frame(source, attempts=100):
    for _ in range(attempts):
        frame = source.read()
        if frame is not None:
            return frame
        if source.ended:
            break
    raise RuntimeError(f"{source.describe()} delivered no frame")


# ========================= MAIN =========================

def main():
    if cv2 is None:
        raise RuntimeError("OpenCV and numpy are required to run the human publisher")
    import rclpy
    from geometry_msgs.msg import Pose2D
    from ultralytics import YOLO
    from check_rig_assets import load_calibration, load_calibration_info, resolve_intrinsics

    settings = source_settings()
    plane = rig_plane.plane_from_env()
    identity_config = oi.IdentityConfig.from_env()
    calib_dir = os.environ.get("CALIB_DIR") or str(ASSET_DIR)
    K, D = load_calibration(calib_dir)
    calib_info = load_calibration_info(calib_dir)
    pose_model = YOLO(require_file(os.environ.get("POSE_MODEL") or ASSET_DIR / "pose.pt", "POSE_MODEL"))
    cap_model = YOLO(require_file(os.environ.get("CAP_MODEL") or ASSET_DIR / "cap.pt", "CAP_MODEL"))
    cap_conf = float(os.environ.get("CAP_CONF", "0.3"))
    cap_every, pose_imgsz, cap_imgsz = speed_settings()
    print(f"Plane {plane[0]:.3f} x {plane[1]:.3f} m | calibration {calib_dir} | {identity_config}", flush=True)

    source = make_source(settings, os.environ.get("CAMERA_SERIAL"), configure_camera)
    print(f"Human source: {source.describe()}", flush=True)
    rclpy.init()
    node = rclpy.create_node("rig_human_publisher")
    owner_pub = node.create_publisher(Pose2D, OWNER_TOPIC, 10)
    stranger_pub = node.create_publisher(Pose2D, STRANGER_TOPIC, 10)

    def publish(publisher, pose):
        x, y, theta = message_values(pose)
        publisher.publish(Pose2D(x=x, y=y, theta=theta))

    try:
        frame0 = first_frame(source)
        height, width = frame0.shape[:2]
        K_used = resolve_intrinsics(K, calib_info, width, height, os.environ.get("CALIB_MODE") or "strict", source.roi_offset)
        newK, _ = cv2.getOptimalNewCameraMatrix(K_used, D, (width, height), 0, (width, height))
        map1, map2 = cv2.initUndistortRectifyMap(K_used, D, None, newK, (width, height), cv2.CV_16SC2)
        undistort = lambda f: cv2.remap(f, map1, map2, interpolation=cv2.INTER_LINEAR)

        clicks = get_corners(os.environ.get("CORNERS_FILE", ""), undistort(frame0),
                             corners_meta(source.serial, width, height, plane))
        H = rig_plane.plane_homography("human", clicks, *plane)
        processor = HumanProcessor(pose_model, cap_model, H, identity_config, cap_conf,
                                   cap_every=cap_every, pose_imgsz=pose_imgsz, cap_imgsz=cap_imgsz)
        print(f"Speed: cap model every {cap_every} frame(s), pose imgsz {pose_imgsz}, cap imgsz {cap_imgsz}", flush=True)

        source.rewind()
        source.start(settings.t0)
        if settings.t0 is not None:
            print(f"Replay starts at shared T0 in {settings.t0 - time.time():.1f} s", flush=True)
        owner_rate = RateMonitor("owner_position visible")
        frame_rate = RateMonitor("human frames processed", min_hz=4.0)
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        cv2.resizeWindow(WIN, int(width * DISPLAY_SCALE), int(height * DISPLAY_SCALE))
        seen_loops, fps, prev, frames, end_shown, paused = 0, 0.0, time.time(), 0, False, False
        print("Running. ESC/q quit, p pause, c continue.", flush=True)

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key == ord("p"):
                paused = True
            elif key == ord("c"):
                paused = False
            if paused:
                time.sleep(0.05)
                continue
            frame = source.read()
            owner_rate.poll()
            frame_rate.poll()
            if source.loops != seen_loops:
                seen_loops = source.loops
                processor.reset()
                print("Clip looped: tracks and owner reset.", flush=True)
            if frame is None:
                if source.ended and not end_shown:
                    end_shown = True
                    print("END OF CLIP: publishing nothing; Ctrl+C or q to stop.", flush=True)
                    blank = np.zeros((int(height * DISPLAY_SCALE), int(width * DISPLAY_SCALE), 3), np.uint8)
                    put_label(blank, "END OF CLIP - not publishing", (30, 60))
                    cv2.imshow(WIN, blank)
                continue

            frame_u = undistort(frame)
            result = processor.process(frame_u, time.monotonic())
            publish(owner_pub, result.owner_pose)
            publish(stranger_pub, result.stranger_pose)
            frame_rate.tick()
            if result.owner_pose is not None:
                owner_rate.tick()
            frames += 1
            now = time.time()
            if now - prev >= 1.0:
                fps, frames, prev = frames / (now - prev), 0, now
            canvas = draw(frame_u, result, fps, source.describe())
            cv2.imshow(WIN, cv2.resize(canvas, (0, 0), fx=DISPLAY_SCALE, fy=DISPLAY_SCALE))
    except KeyboardInterrupt:
        pass
    finally:
        source.close()
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("Clean exit.", flush=True)


if __name__ == "__main__":
    main()
