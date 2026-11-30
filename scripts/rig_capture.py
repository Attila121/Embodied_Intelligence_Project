"""Camera helpers shared by the rig publishers (no heavy imports; unit-testable).

The original scripts reused the previous frame after a failed grab and never released
failed grab results.  These helpers return a frame only for a *new* successful
acquisition and always release the grab result.
"""

import os
import time
from pathlib import Path

# pypylon.TimeoutHandling_Return; injected so tests do not need pypylon.
DEFAULT_TIMEOUT_MS = 1000


def acquire(camera, converter, timeout_handling, timeout_ms=DEFAULT_TIMEOUT_MS):
    """Return one new BGR frame, or None for a timeout/invalid/failed grab or convert error.

    A grab result that was retrieved is always released, whatever happens next.
    """
    grab = None
    try:
        grab = camera.RetrieveResult(timeout_ms, timeout_handling)
        if grab is None:
            return None
        is_valid = getattr(grab, "IsValid", None)
        if callable(is_valid) and not is_valid():
            return None
        if not grab.GrabSucceeded():
            return None
        return converter.Convert(grab).GetArray()
    except Exception:  # timeout exception, convert failure, camera error: no new frame
        return None
    finally:
        if grab is not None:
            try:
                grab.Release()
            except Exception:
                pass


def choose_device(devices, serial):
    """Pick one Basler device.

    With a serial it must match an attached camera.  Without one, the choice is only
    unambiguous when exactly one camera is attached; otherwise this refuses to guess,
    so two publishers can never silently open the same camera.
    """
    devices = list(devices)
    if not devices:
        raise RuntimeError("No Basler cameras detected.")
    serial = (serial or "").strip()
    if serial:
        for device in devices:
            if device.GetSerialNumber() == serial:
                return device
        attached = ", ".join(d.GetSerialNumber() for d in devices)
        raise RuntimeError(f"Basler camera with serial {serial} not found (attached: {attached}).")
    if len(devices) != 1:
        attached = ", ".join(d.GetSerialNumber() for d in devices)
        raise RuntimeError(
            f"CAMERA_SERIAL is not set and {len(devices)} cameras are attached ({attached}); "
            "set CAMERA_SERIAL so the publisher does not guess.")
    return devices[0]


def require_file(path, label):
    """Return an existing file path; reject the retired 'world' stand-in marker."""
    text = str(path or "").strip()
    if not text or text.lower() == "world":
        raise RuntimeError(
            f"{label}: a model file path is required (the YOLO-World stand-in is not supported "
            "here); copy the real model into rig/assets/.")
    if not Path(text).is_file():
        raise RuntimeError(f"{label}: file not found: {text}")
    return text


def env_int(name, default, minimum=1):
    value = os.environ.get(name, "").strip()
    if not value:
        return default
    try:
        number = int(value)
    except ValueError:
        raise RuntimeError(f"{name} must be an integer, got {value!r}") from None
    if number < minimum:
        raise RuntimeError(f"{name} must be >= {minimum}, got {number}")
    return number


class RateMonitor:
    """Counts events and reports their rate and worst gap every ``period`` seconds."""

    def __init__(self, label, period=5.0, min_hz=None, clock=time.monotonic, log=print):
        self.label, self.period, self.min_hz = label, period, min_hz
        self.clock, self.log = clock, log
        self.window_start = clock()
        self.count = 0
        self.last_event = None
        self.max_gap = 0.0

    def tick(self):
        now = self.clock()
        if self.last_event is not None:
            self.max_gap = max(self.max_gap, now - self.last_event)
        self.last_event = now
        self.count += 1

    def poll(self):
        """Report once per period.  Returns the rate when a report was made, else None."""
        now = self.clock()
        elapsed = now - self.window_start
        if elapsed < self.period:
            return None
        hz = self.count / elapsed
        gap = max(self.max_gap, now - self.last_event if self.last_event is not None else elapsed)
        message = f"[rate] {self.label}: {hz:.1f} Hz, longest gap {gap:.2f} s"
        if self.min_hz is not None and hz < self.min_hz:
            message += (f"  WARNING: below {self.min_hz:.1f} Hz; the bridge treats an input "
                        "older than 0.5 s as lost")
        self.log(message)
        self.window_start, self.count, self.max_gap = now, 0, 0.0
        return hz


# ========================= FRAME SOURCES =========================
# Every source has read() -> frame or None, plus .ended, .loops, .serial, .width/.height
# (0 if unknown) and close().  A publisher never needs to know which one it has.

import csv
import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone

# cv2.CAP_PROP_* values, so the replay logic is testable without OpenCV.
CAP_PROP_POS_FRAMES, CAP_PROP_FRAME_WIDTH, CAP_PROP_FRAME_HEIGHT = 1, 3, 4
CAP_PROP_FPS, CAP_PROP_FRAME_COUNT = 5, 7
PACING_MODES = ("realtime", "every")


class BaslerSource:
    """A started Basler camera; read() returns only newly acquired frames (see acquire)."""

    def __init__(self, camera, converter, timeout_handling, serial):
        self.camera, self.converter, self.timeout_handling = camera, converter, timeout_handling
        self.serial = serial
        self.ended, self.loops = False, 0
        self.width = self.height = 0
        self.roi_offset = None  # sensor (OffsetX, OffsetY), set by open_basler

    def start(self, t0=None):
        pass

    def rewind(self):
        pass  # a live camera has no past frames

    def read(self, timeout_ms=DEFAULT_TIMEOUT_MS):
        frame = acquire(self.camera, self.converter, self.timeout_handling, timeout_ms)
        if frame is not None:
            self.height, self.width = frame.shape[:2]
        return frame

    def describe(self):
        return f"Basler camera {self.serial}"

    def close(self):
        try:
            self.camera.StopGrabbing()
            self.camera.Close()
        except Exception:
            pass


def open_basler(serial, configure=None):
    """Open the camera with this serial (choose_device rules), configure it, start grabbing."""
    from pypylon import pylon

    factory = pylon.TlFactory.GetInstance()
    device = choose_device(factory.EnumerateDevices(), serial)
    camera = pylon.InstantCamera(factory.CreateDevice(device))
    camera.Open()
    if configure is not None:
        configure(camera)
    camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)
    converter = pylon.ImageFormatConverter()
    converter.OutputPixelFormat = pylon.PixelType_BGR8packed
    converter.OutputBitAlignment = pylon.OutputBitAlignment_MsbAligned
    source = BaslerSource(camera, converter, pylon.TimeoutHandling_Return, device.GetSerialNumber())
    try:
        source.roi_offset = (int(camera.OffsetX.GetValue()), int(camera.OffsetY.GetValue()))
    except Exception:
        source.roi_offset = None
    return source


class VideoSource:
    """Replays a clip as if it were a camera.

    realtime pacing (default): frame i is due at clip time t_i (i/fps, or the recorded
    per-frame times). read() returns the latest frame that is due, skipping older ones
    when the consumer is slower than the clip, like the camera's LatestImageOnly. It
    waits at most ``max_wait_s`` and returns None if nothing is due yet, so the caller
    keeps its UI and ROS loop running.
    every pacing: every frame in order, as fast as the consumer reads (accuracy runs).

    End of clip: read() returns None from then on and ``ended`` becomes True. The
    source never raises or exits, so the publisher stays up and the bridge's timeout
    can be observed. With ``loop`` it rewinds instead and increments ``loops``; the
    caller should reset its tracking state when ``loops`` changes.

    Paired replay: give the recorded host times as ``frame_times`` and the pair's
    common first time as ``origin``, and call start(t0) with the shared wall time.
    Both clips then advance on one timeline. Looping is refused in this mode because
    the two clips would drift apart.
    """

    def __init__(self, capture, fps=None, pacing="realtime", loop=False, clock=time.time,
                 sleep=time.sleep, frame_times=None, origin=None, max_wait_s=0.1):
        if pacing not in PACING_MODES:
            raise ValueError(f"pacing must be one of {PACING_MODES}, got {pacing!r}")
        if loop and origin is not None:
            raise ValueError("loop is not supported for paired replay (shared origin)")
        self.capture, self.pacing, self.loop = capture, pacing, bool(loop)
        self.clock, self.sleep, self.max_wait_s = clock, sleep, max_wait_s
        self.fps = float(fps or capture.get(CAP_PROP_FPS) or 0.0)
        count = int(capture.get(CAP_PROP_FRAME_COUNT) or 0)
        self.count = count if count > 0 else None
        if frame_times is not None:
            frame_times = [float(t) for t in frame_times]
            if not frame_times:
                raise ValueError("frame times are empty")
            if self.count is not None and len(frame_times) != self.count:
                raise ValueError(f"{len(frame_times)} frame times for a clip of {self.count} frames")
            base = frame_times[0] if origin is None else float(origin)
            self.times = [t - base for t in frame_times]
        else:
            if self.fps <= 0 or not math.isfinite(self.fps):
                raise ValueError("clip has no usable FPS; pass fps or frame times")
            self.times = None
        self.width = int(capture.get(CAP_PROP_FRAME_WIDTH) or 0)
        self.height = int(capture.get(CAP_PROP_FRAME_HEIGHT) or 0)
        self.serial = ""
        self.roi_offset = None  # sensor offset of the recorded frames, if known (clip.meta.json)
        self.t0 = None
        self.next_index = 0
        self.ended, self.loops, self.skipped = False, 0, 0

    def describe(self):
        return f"video ({self.pacing}{', loop' if self.loop else ''})"

    def _limit(self):
        if self.times is not None:
            return len(self.times) if self.count is None else min(len(self.times), self.count)
        return self.count

    def _time_of(self, index):
        return self.times[index] if self.times is not None else index / self.fps

    def start(self, t0=None):
        self.t0 = self.clock() if t0 is None else float(t0)

    def rewind(self):
        """Back to frame 0 (e.g. after using the first frame for corner clicks)."""
        self.capture.set(CAP_PROP_POS_FRAMES, 0)
        self.next_index, self.ended, self.skipped = 0, False, 0
        self.t0 = None

    def _end(self):
        if self.loop:
            self.capture.set(CAP_PROP_POS_FRAMES, 0)
            self.next_index = 0
            self.t0 = self.clock()
            self.loops += 1
        else:
            self.ended = True
        return None

    def _read_next(self):
        ok, frame = self.capture.read()
        if not ok or frame is None:
            return self._end()
        self.next_index += 1
        try:
            self.height, self.width = frame.shape[:2]
        except AttributeError:
            pass
        return frame

    def read(self):
        if self.t0 is None:
            self.start()
        if self.ended:
            return None
        limit = self._limit()
        if limit is not None and self.next_index >= limit:
            return self._end()
        if self.pacing == "every":
            return self._read_next()

        elapsed = self.clock() - self.t0
        due = self._time_of(self.next_index)
        if elapsed + 1e-9 < due:
            self.sleep(min(due - elapsed, self.max_wait_s))
            elapsed = self.clock() - self.t0
            if elapsed + 1e-9 < due:
                return None
        # Skip to the latest frame that is due now.
        while (limit is None or self.next_index + 1 < limit) \
                and self._time_of(self.next_index + 1) <= elapsed + 1e-9:
            if not self.capture.grab():
                return self._end()
            self.next_index += 1
            self.skipped += 1
        return self._read_next()

    def close(self):
        try:
            self.capture.release()
        except Exception:
            pass


def open_video(path, **kwargs):
    import cv2

    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        raise RuntimeError(f"cannot open video file: {path}")
    return VideoSource(capture, **kwargs)


# ---------------- frame-time sidecars (written by rig_record.py) ----------------
FRAME_TIMES_HEADER = ["index", "host_time", "monotonic", "camera_timestamp"]


def sidecar_path(video_path):
    """clip.mp4 -> clip.frames.csv (per-frame timing written by the recorder)."""
    return Path(video_path).with_suffix(".frames.csv")


def write_frame_times(path, rows):
    with Path(path).open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(FRAME_TIMES_HEADER)
        for row in rows:
            writer.writerow(row)


def load_frame_times(path):
    """Host wall times (seconds since the epoch) of every recorded frame."""
    with Path(path).open(newline="") as handle:
        times = [float(row["host_time"]) for row in csv.DictReader(handle)]
    if not times:
        raise ValueError(f"{path}: no frame times")
    if any(b <= a for a, b in zip(times, times[1:])) or not all(math.isfinite(t) for t in times):
        raise ValueError(f"{path}: frame times must be finite and strictly increasing")
    return times


def pair_start(paths):
    """Earliest first-frame host time across the clips of one recording session."""
    return min(load_frame_times(p)[0] for p in paths)


# ---------------- source settings from the environment ----------------
@dataclass(frozen=True)
class SourceSettings:
    kind: str = "camera"
    video_file: str = ""
    loop: bool = False
    pacing: str = "realtime"
    t0: float = None
    origin: float = None
    frame_times: str = ""


def _env_float(environ, name):
    text = str(environ.get(name, "")).strip()
    if not text:
        return None
    try:
        value = float(text)
    except ValueError:
        raise RuntimeError(f"{name} must be a number, got {text!r}") from None
    if not math.isfinite(value):
        raise RuntimeError(f"{name} must be finite")
    return value


def source_settings(environ=None):
    """Parse SOURCE (camera|video), VIDEO_FILE, VIDEO_LOOP, VIDEO_PACING, REPLAY_T0,
    REPLAY_PAIR_START and FRAME_TIMES.  A disabled publisher is never started, so
    'disabled' is an error here."""
    environ = os.environ if environ is None else environ
    kind = (environ.get("SOURCE") or "camera").strip().lower()
    if kind not in ("camera", "video"):
        raise RuntimeError(f"SOURCE must be camera or video for a running publisher, got {kind!r}")
    video = (environ.get("VIDEO_FILE") or "").strip()
    if kind == "video" and not video:
        raise RuntimeError("SOURCE=video needs VIDEO_FILE")
    loop = (environ.get("VIDEO_LOOP") or "0").strip()
    if loop not in ("0", "1"):
        raise RuntimeError("VIDEO_LOOP must be 0 or 1")
    pacing = (environ.get("VIDEO_PACING") or "realtime").strip().lower()
    if pacing not in PACING_MODES:
        raise RuntimeError(f"VIDEO_PACING must be one of {PACING_MODES}, got {pacing!r}")
    return SourceSettings(kind, video, loop == "1", pacing, _env_float(environ, "REPLAY_T0"),
                          _env_float(environ, "REPLAY_PAIR_START"),
                          (environ.get("FRAME_TIMES") or "").strip())


def make_source(settings, serial=None, configure=None):
    """Open the camera or the clip described by ``settings`` (see source_settings)."""
    if settings.kind == "camera":
        return open_basler(serial, configure)
    default_times = sidecar_path(settings.video_file)
    times_path = settings.frame_times or (str(default_times) if default_times.is_file() else "")
    if settings.origin is not None and not times_path:
        raise RuntimeError("paired replay needs the clip's frame-time sidecar (FRAME_TIMES)")
    frame_times = load_frame_times(times_path) if times_path else None
    source = open_video(settings.video_file, pacing=settings.pacing, loop=settings.loop,
                        frame_times=frame_times, origin=settings.origin)
    from check_rig_assets import clip_roi_offset

    source.roi_offset = clip_roi_offset(settings.video_file)
    return source


# ========================= CORNERS FILES =========================
# Clicked floor corners plus what they were clicked on.  A file is reused only for the
# same camera serial, frame size, click-image size, plane size and click order.
CORNER_KEYS = ("camera", "serial", "frame_width", "frame_height", "click_width",
               "click_height", "plane_width_m", "plane_height_m", "order")


def save_corners(path, points, meta):
    points = [[float(x), float(y)] for x, y in points]
    if len(points) != 4 or not all(math.isfinite(v) for p in points for v in p):
        raise ValueError("exactly four finite corner points are required")
    data = {key: meta.get(key) for key in CORNER_KEYS}
    data["points"] = points
    data["saved"] = datetime.now(timezone.utc).isoformat(timespec="seconds")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2) + "\n")


def load_corners(path, expected):
    """Return the four points; ValueError naming the first field that does not match."""
    data = json.loads(Path(path).read_text())
    for key in CORNER_KEYS:
        want, have = expected.get(key), data.get(key)
        if key == "serial" and (not want or not have):
            continue  # a replay has no camera serial to compare
        if isinstance(want, (int, float)) and isinstance(have, (int, float)):
            if abs(float(want) - float(have)) > 1e-6:
                raise ValueError(f"corners file {path}: {key} is {have}, expected {want}")
        elif want != have:
            raise ValueError(f"corners file {path}: {key} is {have!r}, expected {want!r}")
    points = data.get("points")
    if not isinstance(points, list) or len(points) != 4:
        raise ValueError(f"corners file {path}: needs four points")
    return [[float(x), float(y)] for x, y in points]


def main(argv=None):
    """Small CLI for run_rig.sh:  rig_capture.py pair-start A.frames.csv B.frames.csv"""
    import sys

    argv = sys.argv[1:] if argv is None else argv
    if len(argv) >= 2 and argv[0] == "pair-start":
        print(f"{pair_start(argv[1:]):.6f}")
        return 0
    print("usage: rig_capture.py pair-start CLIP_A.frames.csv CLIP_B.frames.csv", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
