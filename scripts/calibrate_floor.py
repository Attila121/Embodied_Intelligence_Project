#!/usr/bin/env python3
"""Pick four floor corners from a Basler image; never publishes robot commands."""

import argparse
import json
import math
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def validate_corners(points):
    """Require a convex A/B/C/D floor polygon with image-up room +y."""
    if len(points) != 4 or not all(math.isfinite(v) for p in points for v in p):
        raise ValueError('Select four finite floor corners')
    turns = []
    for i in range(4):
        a, b, c = points[i], points[(i+1) % 4], points[(i+2) % 4]
        turns.append((b[0]-a[0])*(c[1]-b[1]) - (b[1]-a[1])*(c[0]-b[0]))
    if not all(turn < -100 for turn in turns):
        raise ValueError('Click A bottom-left, B bottom-right, C top-right, D top-left')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-serial', default='40399455')
    parser.add_argument('--calib-dir', type=Path, default=ROOT/'rig/assets/human')
    parser.add_argument('--output', type=Path, default=ROOT/'rig/assets/human/floor.json')
    parser.add_argument('--width', type=float)
    parser.add_argument('--height', type=float)
    args = parser.parse_args()
    if (args.width is None) != (args.height is None):
        parser.error('Supply both width and height, or leave both unset')
    if args.width is not None and not all(math.isfinite(v) and v > 0 for v in (args.width, args.height)):
        parser.error('Width and height must be positive metres')
    os.environ.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')
    os.environ.setdefault('QT_X11_NO_MITSHM', '1')
    import cv2
    import numpy as np
    from pypylon import pylon
    from check_rig_assets import load_calibration

    matrix, distortion = load_calibration(args.calib_dir)
    factory = pylon.TlFactory.GetInstance()
    devices = [d for d in factory.EnumerateDevices() if d.GetSerialNumber() == args.camera_serial]
    if len(devices) != 1:
        raise RuntimeError(f'Camera {args.camera_serial} is not available')
    camera = pylon.InstantCamera(factory.CreateDevice(devices[0]))
    window = 'EI floor calibration - click A B C D, Enter saves'
    points = []
    message = ''
    try:
        camera.Open()
        offset = [int(camera.OffsetX.GetValue()), int(camera.OffsetY.GetValue())]
        camera.AcquisitionFrameRateEnable.SetValue(True)
        camera.AcquisitionFrameRate.SetValue(10.0)
        converter = pylon.ImageFormatConverter()
        converter.OutputPixelFormat = pylon.PixelType_BGR8packed
        camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly, pylon.GrabLoop_ProvidedByUser)
        grab = camera.RetrieveResult(3000, pylon.TimeoutHandling_ThrowException)
        try:
            if not grab.GrabSucceeded():
                raise RuntimeError(grab.GetErrorDescription())
            converted = converter.Convert(grab)
            raw = converted.GetArray().copy()
        finally:
            grab.Release()
        frame = cv2.undistort(raw, matrix, distortion, None, matrix)
        height, width = frame.shape[:2]
        scale = min(1100 / width, 780 / height)
        display_size = (round(width * scale), round(height * scale))
        sx, sy = display_size[0] / width, display_size[1] / height

        def clicked(event, x, y, *_):
            nonlocal message
            if event == cv2.EVENT_LBUTTONDOWN and len(points) < 4:
                points.append([x/sx, y/sy])
                message = ''
            elif event == cv2.EVENT_RBUTTONDOWN and points:
                points.pop()
                message = ''

        cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(window, clicked)
        print('Click floor corners A bottom-left, B bottom-right, C top-right, D top-left.', flush=True)
        print('Enter saves; right click undoes; R resets; Q/Esc cancels. No robot commands.', flush=True)
        while True:
            display = cv2.resize(frame, display_size)
            drawn = [(round(p[0]*sx), round(p[1]*sy)) for p in points]
            for i, point in enumerate(drawn):
                cv2.circle(display, point, 7, (0, 255, 0), -1)
                cv2.putText(display, 'ABCD'[i], (point[0]+10, point[1]-10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                if i:
                    cv2.line(display, drawn[i-1], point, (0, 255, 0), 2)
            if len(drawn) == 4:
                cv2.line(display, drawn[-1], drawn[0], (0, 255, 0), 2)
            label = 'Click A bottom-left, B bottom-right, C top-right, D top-left | Enter saves'
            cv2.putText(display, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            if message:
                cv2.putText(display, message, (12, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
            cv2.imshow(window, display)
            key = cv2.waitKey(20) & 0xff
            if key in (ord('q'), 27):
                print('Calibration cancelled; no file written.', flush=True)
                break
            if key == ord('r'):
                points.clear()
                message = ''
            if key not in (10, 13):
                continue
            try:
                validate_corners(points)
            except ValueError as error:
                message = str(error)
                continue
            data = {'version': 1, 'camera_serial': args.camera_serial,
                    'image_size': [width, height], 'roi_offset': offset,
                    'undistorted': True, 'corners_abcd': points,
                    'plane_width_m': args.width, 'plane_height_m': args.height,
                    'camera_matrix': matrix.tolist(), 'distortion': distortion.tolist()}
            args.output.parent.mkdir(parents=True, exist_ok=True)
            temporary = args.output.with_suffix('.json.tmp')
            temporary.write_text(json.dumps(data, indent=2)+'\n')
            temporary.replace(args.output)
            print('Saved four corners:', args.output, flush=True)
            if args.width is None:
                print('Metric scale is unset. Real width and height are required before following.', flush=True)
            break
    finally:
        if camera.IsGrabbing():
            camera.StopGrabbing()
        if camera.IsOpen():
            camera.Close()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
