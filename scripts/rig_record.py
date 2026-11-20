#!/usr/bin/env python3
"""Record the rig cameras together, with per-frame timing, for offline replay.

    python3 scripts/rig_record.py --human 40399455 --robot 40399460 [--seconds 90] [--fps 10]

Adapted from Haichen's basler_record_video.py. That script opened the first camera found
and wrote a fixed 30 FPS with no timestamps; this one differs:
  * cameras are selected by serial (one or both), never guessed;
  * both cameras get the same AcquisitionFrameRate and are grabbed in parallel threads;
  * for every camera it writes recordings/<session>/<name>.mp4 plus
      <name>.frames.csv  index, host_time (epoch s), monotonic (s), camera_timestamp (ticks)
      <name>.meta.json   serial, size, sensor ROI offset, frame rate, exposure, the
                         calibration file hashes and the measured rate;
  * with two cameras it reports the frame-time skew between them. Software sync with a
    tolerance of +/-50 ms (half a frame at 10 fps) on the 95th percentile; the
    recording fails loudly if that is exceeded. Hardware triggering (Basler
    multi-camera docs) is the upgrade path if it ever is.
The CSV, not the nominal MP4 frame rate, is the timing that replay uses
(rig_capture.VideoSource with FRAME_TIMES). Recordings stay out of Git (recordings/).
Stop with SPACE/q in a preview window, Ctrl+C, or --seconds.
"""

import argparse
import json
import math
import os
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rig_capture import write_frame_times

REPO = Path(__file__).resolve().parents[1]
HUMAN_SIZE = (1900, 1200)  # what rig_human_publisher requests
DEFAULT_TOLERANCE_MS = 50.0


def grab_with_timestamp(camera, converter, timeout_handling, timeout_ms=1000):
    """(frame, camera_timestamp) for a new successful grab, else (None, None). Always releases."""
    grab = None
    try:
        grab = camera.RetrieveResult(timeout_ms, timeout_handling)
        if grab is None or (callable(getattr(grab, "IsValid", None)) and not grab.IsValid()) \
                or not grab.GrabSucceeded():
            return None, None
        stamp = getattr(grab, "TimeStamp", None)
        return converter.Convert(grab).GetArray(), (int(stamp) if stamp is not None else None)
    except Exception:
        return None, None
    finally:
        if grab is not None:
            try:
                grab.Release()
            except Exception:
                pass


class CameraRecorder:
    """Grab loop for one camera: every new frame is written and timestamped once."""

    def __init__(self, name, grab, writer_factory, wall=time.time, mono=time.monotonic):
        self.name, self.grab, self.writer_factory = name, grab, writer_factory
        self.wall, self.mono = wall, mono
        self.rows, self.writer, self.error = [], None, None
        self.latest = None
        self.size = None

    def step(self):
        frame, stamp = self.grab()
        if frame is None:
            return False
        host, mono = self.wall(), self.mono()
        if self.writer is None:
            height, width = frame.shape[:2]
            self.size = (width, height)
            self.writer = self.writer_factory(width, height)
        self.writer.write(frame)
        self.rows.append((len(self.rows), f"{host:.6f}", f"{mono:.6f}", "" if stamp is None else stamp))
        self.latest = frame
        return True

    def run(self, stop_event):
        try:
            while not stop_event.is_set():
                self.step()
        except Exception as error:  # reported by the main thread
            self.error = error
            stop_event.set()

    def host_times(self):
        return [float(row[1]) for row in self.rows]

    def close(self):
        if self.writer is not None:
            self.writer.release()


def measured_rate(times):
    return (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0


def pair_skew(times_a, times_b):
    """For each frame of A within B's span, |t_a - nearest t_b| in ms: (p50, p95, max, n)."""
    if not times_a or not times_b:
        return None
    import bisect

    lo, hi = times_b[0], times_b[-1]
    skews = []
    for t in times_a:
        if t < lo or t > hi:
            continue
        i = bisect.bisect_left(times_b, t)
        near = min(abs(t - times_b[j]) for j in (i - 1, i) if 0 <= j < len(times_b))
        skews.append(near * 1000.0)
    if not skews:
        return None
    skews.sort()

    def pct(p):
        return skews[min(len(skews) - 1, int(math.ceil(p / 100.0 * len(skews))) - 1)]

    return pct(50), pct(95), skews[-1], len(skews)


def skew_verdict(skew, tolerance_ms=DEFAULT_TOLERANCE_MS):
    if skew is None:
        return False, "no overlapping frames between the two clips"
    p50, p95, worst, n = skew
    ok = p95 <= tolerance_ms
    return ok, (f"frame-time skew over {n} frames: median {p50:.1f} ms, 95th percentile {p95:.1f} ms, "
                f"max {worst:.1f} ms (tolerance {tolerance_ms:.0f} ms on the 95th percentile): "
                + ("OK" if ok else "FAILED"))


def calibration_hashes(name):
    from check_rig_assets import sha256_file

    directory = REPO / "rig" / "assets" / name
    return {f: sha256_file(directory / f) for f in ("camera_matrix.npy", "distortion_coefficients.npy")
            if (directory / f).is_file()}


def write_meta(path, **fields):
    Path(path).write_text(json.dumps(fields, indent=2, default=str) + "\n")


def configure(camera, fps, size=None):
    applied = {}
    if size is not None:
        try:
            camera.Width.SetValue(size[0])
            camera.Height.SetValue(size[1])
        except Exception as error:
            print(f"warning: could not set {size[0]}x{size[1]}: {error}", flush=True)
    try:
        camera.AcquisitionFrameRateEnable.SetValue(True)
        camera.AcquisitionFrameRate.SetValue(float(fps))
        applied["frame_rate_set"] = float(fps)
    except Exception as error:
        print(f"warning: could not set the frame rate: {error}", flush=True)
    for key, node in (("roi_offset_x", "OffsetX"), ("roi_offset_y", "OffsetY"),
                      ("exposure_us", "ExposureTime"), ("width", "Width"), ("height", "Height")):
        try:
            applied[key] = getattr(camera, node).GetValue()
        except Exception:
            applied[key] = None
    return applied


def parse(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--human", default=os.environ.get("HUMAN_CAMERA_SERIAL", ""), help="human camera serial")
    parser.add_argument("--robot", default=os.environ.get("ROBOT_CAMERA_SERIAL", ""), help="robot camera serial")
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this long (0 = until stopped)")
    parser.add_argument("--out", default="", help="session directory (default recordings/<timestamp>)")
    parser.add_argument("--tolerance-ms", type=float, default=DEFAULT_TOLERANCE_MS)
    parser.add_argument("--no-preview", action="store_true")
    args = parser.parse_args(argv)
    if not (args.human or args.robot):
        parser.error("give --human and/or --robot serials (or set HUMAN_/ROBOT_CAMERA_SERIAL)")
    if args.human and args.human == args.robot:
        parser.error("--human and --robot must be different cameras")
    if not (0 < args.fps <= 60):
        parser.error("--fps must be in (0, 60]")
    return args


def main(argv=None):
    args = parse(argv)
    import cv2
    from pypylon import pylon
    from rig_capture import choose_device

    session = Path(args.out) if args.out else REPO / "recordings" / datetime.now().strftime("%Y%m%d_%H%M%S")
    session.mkdir(parents=True, exist_ok=True)
    factory = pylon.TlFactory.GetInstance()
    devices = list(factory.EnumerateDevices())
    cameras, recorders, settings = {}, {}, {}
    for name, serial in (("human", args.human), ("robot", args.robot)):
        if not serial:
            continue
        camera = pylon.InstantCamera(factory.CreateDevice(choose_device(devices, serial)))
        camera.Open()
        settings[name] = configure(camera, args.fps, HUMAN_SIZE if name == "human" else None)
        converter = pylon.ImageFormatConverter()
        converter.OutputPixelFormat = pylon.PixelType_BGR8packed
        converter.OutputBitAlignment = pylon.OutputBitAlignment_MsbAligned
        cameras[name] = camera
        clip = session / f"{name}.mp4"

        def writer_factory(width, height, clip=clip):
            writer = cv2.VideoWriter(str(clip), cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (width, height))
            if not writer.isOpened():
                raise RuntimeError(f"cannot open a VideoWriter for {clip}")
            return writer

        recorders[name] = CameraRecorder(
            name, lambda c=camera, v=converter: grab_with_timestamp(c, v, pylon.TimeoutHandling_Return),
            writer_factory)
        print(f"{name}: camera {serial}, {settings[name]}", flush=True)

    stop = threading.Event()
    for camera in cameras.values():
        camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)
    threads = [threading.Thread(target=r.run, args=(stop,), daemon=True) for r in recorders.values()]
    started = time.monotonic()
    for thread in threads:
        thread.start()
    print(f"Recording to {session}. SPACE/q in a preview window or Ctrl+C stops.", flush=True)
    try:
        while not stop.is_set():
            if args.seconds and time.monotonic() - started >= args.seconds:
                break
            if args.no_preview:
                time.sleep(0.1)
                continue
            for name, recorder in recorders.items():
                if recorder.latest is not None:
                    cv2.imshow(f"rec {name}", cv2.resize(recorder.latest, None, fx=0.4, fy=0.4))
            if cv2.waitKey(30) & 0xFF in (32, ord("q")):
                break
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=5)
        for camera in cameras.values():
            try:
                camera.StopGrabbing()
                camera.Close()
            except Exception:
                pass
        cv2.destroyAllWindows()

    failed = False
    for name, recorder in recorders.items():
        recorder.close()
        if recorder.error is not None:
            print(f"{name}: grab loop failed: {recorder.error}", file=sys.stderr)
            failed = True
        write_frame_times(session / f"{name}.frames.csv", recorder.rows)
        times = recorder.host_times()
        meta = dict(camera=name, serial=args.human if name == "human" else args.robot,
                    frames=len(times), measured_fps=round(measured_rate(times), 3),
                    first_host_time=times[0] if times else None, size=recorder.size,
                    calibration_sha256=calibration_hashes(name), **settings[name])
        write_meta(session / f"{name}.meta.json", **meta)
        print(f"{name}: {len(times)} frames, {meta['measured_fps']} fps -> {session / (name + '.mp4')}", flush=True)
        if not times:
            failed = True
    if len(recorders) == 2:
        ok, message = skew_verdict(pair_skew(recorders["human"].host_times(), recorders["robot"].host_times()),
                                   args.tolerance_ms)
        print(message, flush=True)
        failed |= not ok
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
