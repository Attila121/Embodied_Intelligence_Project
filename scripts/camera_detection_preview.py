#!/usr/bin/env python3
"""Display Basler person poses and a visible-cap owner candidate.

Unlike the original human publisher, this preview keeps more than two people.
Owner selection is per frame and requires one unambiguous cap/person match.
It does not maintain a person's identity when the cap is hidden or removed.
Optional four-point robot tracking publishes steering, visibility and (with a
measured floor rectangle) the owner distance only.
"""

import argparse
import math
import os
from pathlib import Path
import signal
import time

ROOT = Path(__file__).resolve().parents[1]


def owner_candidate(people, caps, noses):
    """Return the uniquely cap-associated person, or None for absent/ambiguous caps."""
    matched = set()
    for cap in caps:
        cx, cy = (cap[0] + cap[2]) / 2, (cap[1] + cap[3]) / 2
        scores = []
        for index, (x1, y1, x2, y2) in enumerate(people):
            width, height = x2 - x1, y2 - y1
            if width <= 0 or height <= 0:
                continue
            if not (x1 - 0.1 * width <= cx <= x2 + 0.1 * width
                    and y1 - 0.15 * height <= cy <= y1 + 0.35 * height):
                continue
            nose = noses[index] if index < len(noses) else None
            if nose is None:
                nx, ny = (x1 + x2) / 2, y1 + 0.12 * height
            else:
                nx, ny = nose
            score = math.hypot((cx - nx) / width, (cy - ny) / (0.35 * height))
            scores.append((score, index))
        scores.sort()
        if not scores:
            continue
        if len(scores) > 1 and scores[1][0] - scores[0][0] < 0.15:
            return None
        matched.add(scores[0][1])
    return next(iter(matched)) if len(matched) == 1 else None


def robot_markers(model, frame):
    """Return green/red sticker pixels in the full image, only within a robot OBB."""
    import cv2
    import numpy as np
    from rig_robot_publisher import make_color_masks, find_largest_centroid
    resized = cv2.resize(frame, (640, 480))
    result = model.predict(resized, task='obb', imgsz=320, conf=0.60,
                           iou=0.45, max_det=1, classes=[0], device='cpu', verbose=False)[0]
    if result.obb is None or not len(result.obb):
        return None, None
    polygon = result.obb.xyxyxyxy[0].cpu().numpy()
    if not np.isfinite(polygon).all():
        return None, None
    mask = np.zeros((480, 640), dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.rint(polygon).astype(np.int32), 255)
    hsv = cv2.cvtColor(resized, cv2.COLOR_BGR2HSV)
    red_mask, green_mask = make_color_masks(cv2.bitwise_and(hsv, hsv, mask=mask))
    red, green = find_largest_centroid(red_mask), find_largest_centroid(green_mask)
    if red is None or green is None or math.dist(red, green) < 3:
        return None, None
    sx, sy = frame.shape[1]/640, frame.shape[0]/480
    return (green[0]*sx, green[1]*sy), (red[0]*sx, red[1]*sy)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-serial', default='40399455')
    parser.add_argument('--pose-model', type=Path, default=ROOT/'rig/assets/human/pose.pt')
    parser.add_argument('--cap-model', type=Path, default=ROOT/'rig/assets/human/cap.pt')
    parser.add_argument('--pose-only', action='store_true', help='Explicit people-only test')
    parser.add_argument('--expected-people', type=int, default=5)
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--threads', type=int, default=4)
    parser.add_argument('--cap-class', type=int, default=0)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--frames', type=int, default=0, help='0 runs until Q/Esc or Ctrl+C')
    parser.add_argument('--floor-calibration', type=Path)
    parser.add_argument('--robot-model', type=Path, default=ROOT/'rig/assets/robot/robot.pt')
    parser.add_argument('--publish-steering', action='store_true')
    parser.add_argument('--reverse-heading', action='store_true', help='Red-to-green is robot forward')
    parser.add_argument('--require-metric', action='store_true',
                        help='Refuse to publish steering until the floor rectangle size is measured')
    parser.add_argument('--max-frame-age', type=float, default=1.0,
                        help='Seconds; older processed frames publish visible=false')
    args = parser.parse_args()
    for path in [args.pose_model] + ([] if args.pose_only else [args.cap_model]):
        if not path.is_file():
            parser.error(f'Missing model: {path}')
    if min(args.expected_people, args.imgsz, args.threads) < 1 or args.frames < 0:
        parser.error('Expected count, image size and thread count must be positive; frames >= 0')
    if not args.max_frame_age > 0:
        parser.error('--max-frame-age must be positive')
    if args.publish_steering and (not args.floor_calibration or args.pose_only):
        parser.error('Steering output requires floor calibration and the cap detector')
    if args.floor_calibration:
        for path in (args.floor_calibration, args.robot_model):
            if not path.is_file():
                parser.error(f'Missing robot tracking input: {path}')
    return args


def main():
    args = parse_args()
    os.environ.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')
    os.environ.setdefault('QT_X11_NO_MITSHM', '1')
    os.environ.setdefault('YOLO_CONFIG_DIR', '/tmp/ei-ultralytics')
    os.environ['YOLO_AUTOINSTALL'] = 'false'
    os.environ['YOLO_OFFLINE'] = 'true'
    import cv2
    import numpy as np
    import torch
    from pypylon import pylon
    from ultralytics import YOLO

    torch.set_num_threads(args.threads)
    cv2.setNumThreads(2)
    pose = YOLO(str(args.pose_model), task='pose')
    cap = None if args.pose_only else YOLO(str(args.cap_model))
    plane = robot_model = None
    if args.floor_calibration:
        from single_camera_geometry import CameraPlane
        plane = CameraPlane.load(args.floor_calibration)
        if not plane.metric:
            message = ('Floor rectangle size is not measured: steering uses normalized '
                       'coordinates, not a real bearing. Measure A->B and A->D, then rerun '
                       'calibrate_floor.py --width W --height H.')
            if args.require_metric and args.publish_steering:
                raise SystemExit(message)
            print(f'WARNING: {message}', flush=True)
        robot_model = YOLO(str(args.robot_model))
        if robot_model.task != 'obb':
            raise ValueError('Robot model must be an oriented-box detector')
    if cap is not None:
        print(f'Cap model classes: {cap.names}; selected class: {args.cap_class}', flush=True)
        if args.cap_class not in cap.names:
            raise ValueError('Requested cap class is absent from the model')
    factory = pylon.TlFactory.GetInstance()
    devices = [d for d in factory.EnumerateDevices() if d.GetSerialNumber() == args.camera_serial]
    if len(devices) != 1:
        raise RuntimeError(f'Camera {args.camera_serial} is not available')
    camera = pylon.InstantCamera(factory.CreateDevice(devices[0]))
    running = True
    paused = False
    node = visible_pub = error_pub = distance_pub = None

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    window = 'EI people and cap detection - Q or Esc to close'
    try:
        camera.Open()
        if plane is not None:
            plane.validate_camera(args.camera_serial,
                                  (camera.Width.GetValue(), camera.Height.GetValue()),
                                  (camera.OffsetX.GetValue(), camera.OffsetY.GetValue()))
        if args.publish_steering:
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            from std_msgs.msg import Bool, Float64
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node('single_camera_owner')
            visible_pub = node.create_publisher(Bool, '/owner/visible', 1)
            error_pub = node.create_publisher(Float64, '/owner/steering_error', 1)
            distance_pub = node.create_publisher(Float64, '/owner/distance', 1)
            visible_pub.publish(Bool(data=False))
        camera.AcquisitionFrameRateEnable.SetValue(True)
        camera.AcquisitionFrameRate.SetValue(10.0)
        converter = pylon.ImageFormatConverter()
        converter.OutputPixelFormat = pylon.PixelType_BGR8packed
        # LatestImageOnly prevents slow inference from building an old-frame queue.
        camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly,
                             pylon.GrabLoop_ProvidedByUser)
        if not args.headless:
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(window, 1100, 700)
        print('Steering/visibility output only; no velocity commands or recording.'
              if node else 'Detection preview only: no ROS publications or recording.', flush=True)
        processed, last_log = 0, time.monotonic()
        started = last_log
        while running and camera.IsGrabbing():
            grab = camera.RetrieveResult(1000, pylon.TimeoutHandling_Return)
            if grab is None:
                if node:
                    visible_pub.publish(Bool(data=False))
                continue
            try:
                if not grab.GrabSucceeded():
                    print('Grab failed:', grab.GetErrorDescription(), flush=True)
                    if node:
                        visible_pub.publish(Bool(data=False))
                    continue
                acquired = time.monotonic()
                converted = converter.Convert(grab)
                frame = converted.GetArray().copy()
            finally:
                grab.Release()
            if plane is not None:
                frame = cv2.remap(frame, *plane.maps, cv2.INTER_LINEAR)
            prediction = pose.predict(frame, imgsz=args.imgsz, conf=0.25,
                                      classes=[0], max_det=30, device='cpu', verbose=False)[0]
            people = prediction.boxes.xyxy.cpu().numpy()
            noses = []
            for keypoints in prediction.keypoints.data.cpu().numpy():
                nose = keypoints[0]
                noses.append(tuple(nose[:2]) if nose[2] >= 0.3 and np.isfinite(nose).all() else None)
            cap_boxes = []
            if cap is not None:
                cap_prediction = cap.predict(frame, imgsz=args.imgsz, conf=0.3,
                                             classes=[args.cap_class], max_det=30,
                                             device='cpu', verbose=False)[0]
                cap_boxes = cap_prediction.boxes.xyxy.cpu().numpy()
            owner = owner_candidate(people, cap_boxes, noses)
            green = red = error = distance = None
            if plane is not None:
                green, red = robot_markers(robot_model, frame)
                if owner is not None:
                    points = prediction.keypoints.data[owner].cpu().numpy()
                    x1, _, x2, y2 = people[owner]
                    error = plane.steering_error(points, green, red, args.reverse_heading,
                                                 foot=((x1 + x2) / 2, y2))
                    distance = plane.owner_distance(points, green, red,
                                                    foot=((x1 + x2) / 2, y2))
            fresh = time.monotonic() - acquired < args.max_frame_age
            valid = error is not None and fresh and not paused
            if node:
                if valid:
                    error_pub.publish(Float64(data=float(error)))
                    if distance is not None:
                        distance_pub.publish(Float64(data=distance))
                visible_pub.publish(Bool(data=valid))
                rclpy.spin_once(node, timeout_sec=0)
            canvas = prediction.plot(labels=False)
            if plane is not None:
                corners = np.rint(plane.corners).astype(np.int32)
                cv2.polylines(canvas, [corners], True, (255, 180, 0), 2)
                for label, point in zip('ABCD', corners):
                    cv2.putText(canvas, label, tuple(point), cv2.FONT_HERSHEY_SIMPLEX,
                                0.8, (255, 180, 0), 2)
            if green is not None and red is not None:
                g, r = tuple(map(round, green)), tuple(map(round, red))
                cv2.circle(canvas, g, 9, (0, 255, 0), 3)
                cv2.circle(canvas, r, 9, (0, 0, 255), 3)
                rear, front = (r, g) if args.reverse_heading else (g, r)
                rear_pixel, front_pixel = (red, green) if args.reverse_heading else (green, red)
                dx, dy = front_pixel[0]-rear_pixel[0], front_pixel[1]-rear_pixel[1]
                length = 2*max(canvas.shape[:2]) / math.hypot(dx, dy)
                end = (round(front[0]+dx*length), round(front[1]+dy*length))
                cv2.line(canvas, front, end, (255, 255, 0), 2)
                cv2.arrowedLine(canvas, rear, front, (255, 255, 0), 3)
            for index, box in enumerate(people):
                x1, y1, x2, y2 = map(int, box)
                color = (0, 255, 0) if index == owner else (0, 200, 255)
                text = 'OWNER CANDIDATE (cap)' if index == owner else 'person'
                cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 3)
                cv2.putText(canvas, text, (x1, max(25, y1-8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
            for box in cap_boxes:
                x1, y1, x2, y2 = map(int, box)
                cv2.rectangle(canvas, (x1, y1), (x2, y2), (255, 0, 255), 3)
            processed += 1
            now = time.monotonic()
            fps = processed / max(now-started, 0.001)
            status = (f'People: {len(people)}/{args.expected_people} | caps: {len(cap_boxes)} | '
                      f'owner: {"candidate" if owner is not None else "unknown"} | {fps:.1f} fps')
            if plane is not None:
                steering = 'unavailable' if error is None else f'{error:+.3f}'
                detail = (f'Robot: {"tracked" if green is not None else "LOST"} | '
                          f'steering: {steering} | {"PAUSED" if paused else "tracking"} | Space pauses, R resumes')
                cv2.putText(canvas, detail, (12, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(canvas, status, (12, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            if processed == 1 or now-last_log >= 5:
                print(status, flush=True)
                if plane is not None:
                    print(detail, '| fresh:', fresh, '| target valid:', valid, flush=True)
                last_log = now
            if not args.headless:
                cv2.imshow(window, canvas)
                key = cv2.waitKey(1) & 0xff
                if key in (ord('q'), 27):
                    break
                if key == ord(' '):
                    paused = True
                    if node:
                        visible_pub.publish(Bool(data=False))
                if key == ord('r'):
                    paused = False
                if processed > 3 and cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) == 0:
                    break
            if args.frames and processed >= args.frames:
                break
    finally:
        if node:
            for _ in range(3):
                visible_pub.publish(Bool(data=False))
                time.sleep(0.05)
            node.destroy_node()
            rclpy.shutdown()
        if camera.IsGrabbing():
            camera.StopGrabbing()
        if camera.IsOpen():
            camera.Close()
        if not args.headless:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
