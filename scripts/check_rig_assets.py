#!/usr/bin/env python3
"""Check the rig's models, calibration files and camera serials before launch.

``run_rig.sh`` passes the exact (override-resolved) paths and serials its publisher
processes will use, so this validates what will really be loaded.  Exit 0 only when
every required item passes and no optional item that exists is corrupt.  numpy is imported lazily; pypylon/ultralytics are only
needed for the hardware checks.

Assets-only check of a fresh clone (no cameras, no ultralytics):
    python3 scripts/check_rig_assets.py --manifest rig/assets/manifest.json --skip-hardware
"""

import argparse
import hashlib
import json
import sys
import zipfile
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Result:
    label: str
    ok: bool
    required: bool
    detail: str
    skipped: bool = False


def check_model_file(label, path, required=True):
    """A PyTorch checkpoint is a zip archive containing a data.pkl member."""
    if not path:
        return Result(label, not required, required, "not configured", skipped=not required)
    path = Path(path)
    if not path.is_file():
        return Result(label, not required, required, f"missing: {path}", skipped=not required)
    if not zipfile.is_zipfile(path):
        return Result(label, False, required, f"not a PyTorch zip archive (incomplete copy?): {path}")
    try:
        with zipfile.ZipFile(path) as archive:
            names = archive.namelist()
            bad = archive.testzip()
    except (zipfile.BadZipFile, OSError) as error:
        return Result(label, False, required, f"unreadable archive: {error}")
    if bad is not None:
        return Result(label, False, required, f"corrupt archive member {bad}")
    if not any(name.endswith("data.pkl") for name in names):
        return Result(label, False, required, "archive has no data.pkl; not a PyTorch checkpoint")
    return Result(label, True, required, f"{path} ({path.stat().st_size/1048576:.1f} MiB)")


def load_calibration(directory):
    """Return (camera_matrix, distortion) from a directory; raise ValueError if unusable."""
    directory = Path(directory)
    files = [directory / name for name in ("camera_matrix.npy", "distortion_coefficients.npy")]
    for file in files:
        if not file.is_file():
            raise ValueError(f"missing {file}")
    import numpy as np

    arrays = []
    for file in files:
        try:
            arrays.append(np.load(file, allow_pickle=False))
        except Exception as error:
            raise ValueError(f"cannot load {file}: {error}") from None
    matrix, distortion = (np.asarray(a, dtype=float) for a in arrays)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError(f"camera_matrix.npy must be a finite 3x3 array, got shape {matrix.shape}")
    if matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
        raise ValueError("camera_matrix.npy has non-positive focal lengths")
    distortion = distortion.reshape(-1)
    if not 4 <= distortion.size <= 14 or not np.isfinite(distortion).all():
        raise ValueError(
            f"distortion_coefficients.npy needs 4-14 finite values, got {distortion.size}")
    return matrix, distortion


def load_calibration_info(directory):
    """calibration.json next to the .npy files: serial, width, height, ROI offset, provisional.

    Returns None if the directory has no calibration.json (e.g. an override directory).
    """
    path = Path(directory) / "calibration.json"
    if not path.is_file():
        return None
    try:
        info = json.loads(path.read_text())
        width, height = int(info["width"]), int(info["height"])
    except (ValueError, KeyError, TypeError) as error:
        raise ValueError(f"{path}: needs integer width and height ({error})") from None
    if width <= 0 or height <= 0:
        raise ValueError(f"{path}: width and height must be positive")
    return info


CALIB_MODES = ("strict", "crop", "scale")


def clip_roi_offset(video_path):
    """Sensor ROI offset (x, y) recorded by rig_record.py in clip.meta.json, or None."""
    meta = Path(video_path).with_suffix(".meta.json")
    if not meta.is_file():
        return None
    try:
        data = json.loads(meta.read_text())
        return int(data["roi_offset_x"]), int(data["roi_offset_y"])
    except (ValueError, KeyError, TypeError):
        return None


def resolve_intrinsics(matrix, info, width, height, mode="strict", frame_offset=None):
    """Camera matrix valid for frames of width x height.

    The intrinsics belong to the image recorded in calibration.json (size and sensor
    ROI offset). On a Basler camera Width/Height/OffsetX/OffsetY CROP the sensor, so
    a frame of another size taken at a known ROI offset uses the same intrinsics with
    the principal point shifted by the offset difference. That is exact, and in strict
    mode it is applied automatically when ``frame_offset`` is known (camera, or a clip
    with the recorder's .meta.json).

    mode "crop": assume a crop when the offset is unknown (legacy clips; offset 0).
    mode "scale": the frames were RESIZED from the calibrated image; fx and cx scale
    with the width ratio and fy and cy with the height ratio.
    Otherwise a size mismatch is refused. The distortion coefficients never change.
    Without calibration.json the matrix is used unchanged.
    """
    import numpy as np

    if mode not in CALIB_MODES:
        raise ValueError(f"CALIB_MODE must be one of {CALIB_MODES}, got {mode!r}")
    matrix = np.asarray(matrix, dtype=float)
    if info is None:
        return matrix
    cal_w, cal_h = int(info["width"]), int(info["height"])
    cal_off = (int(info.get("roi_offset_x", 0) or 0), int(info.get("roi_offset_y", 0) or 0))
    same_offset = frame_offset is None or tuple(frame_offset) == cal_off
    if (width, height) == (cal_w, cal_h) and same_offset:
        return matrix
    if mode == "crop" or (mode == "strict" and frame_offset is not None):
        ox, oy = frame_offset if frame_offset is not None else (0, 0)
        sensor_w, sensor_h = info.get("sensor_width"), info.get("sensor_height")
        if sensor_w and sensor_h and (ox + width > int(sensor_w) or oy + height > int(sensor_h)):
            raise ValueError(f"a {width}x{height} crop at offset ({ox}, {oy}) does not fit the "
                             f"{sensor_w}x{sensor_h} sensor; the frames were resized (CALIB_MODE=scale?)")
        cropped = matrix.copy()
        cropped[0, 2] -= ox - cal_off[0]
        cropped[1, 2] -= oy - cal_off[1]
        return cropped
    if mode == "strict":
        raise ValueError(f"frames are {width}x{height} but the calibration is for {cal_w}x{cal_h} and "
                         "the frames' sensor offset is unknown; set CALIB_MODE=crop if they are an "
                         "un-resized sensor crop (Basler Width/Height), CALIB_MODE=scale if resized")
    if cal_off != (0, 0):
        raise ValueError("CALIB_MODE=scale cannot rescale a calibration recorded with an ROI offset")
    scaled = matrix.copy()
    sx, sy = width / cal_w, height / cal_h
    scaled[0, 0] *= sx
    scaled[0, 2] *= sx
    scaled[1, 1] *= sy
    scaled[1, 2] *= sy
    return scaled


def check_calibration(label, directory):
    if not directory:
        return Result(label, False, True, "not configured")
    try:
        load_calibration(directory)
        info = load_calibration_info(directory)
    except ValueError as error:
        return Result(label, False, True, str(error))
    if info is None:
        return Result(label, True, True, f"{directory} (no calibration.json: resolution not checked)")
    note = " PROVISIONAL" if info.get("provisional") else ""
    return Result(label, True, True, f"{directory} ({info['width']}x{info['height']}, "
                                     f"serial {info.get('camera_serial') or '?'}{note})")


def sha256_file(path, chunk=1 << 20):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for block in iter(lambda: handle.read(chunk), b""):
            digest.update(block)
    return digest.hexdigest()


def check_manifest(manifest_path):
    """Every file listed in rig/assets/manifest.json exists (unless optional) with its hash."""
    manifest_path = Path(manifest_path)
    try:
        files = json.loads(manifest_path.read_text())["files"]
    except (OSError, ValueError, KeyError) as error:
        return [Result("asset manifest", False, True, f"unreadable {manifest_path}: {error}")]
    results = []
    for relative, entry in sorted(files.items()):
        path = manifest_path.parent / relative
        label = f"manifest {relative}"
        if not path.is_file():
            optional = bool(entry.get("optional"))
            results.append(Result(label, optional, not optional, "missing", skipped=optional))
            continue
        actual = sha256_file(path)
        ok = actual == entry.get("sha256")
        results.append(Result(label, ok, True, "sha256 OK" if ok else
                              f"sha256 {actual[:12]}... differs from the manifest "
                              f"({str(entry.get('sha256'))[:12]}...); restore the file or update "
                              "manifest.json deliberately"))
    return results


def check_video(label, path, calib_dir, calib_mode="strict"):
    """The clip opens, and its frame size is usable with the camera's calibration.json."""
    if not path:
        return Result(label, False, True, "SOURCE=video but no video file configured")
    if not Path(path).is_file():
        return Result(label, False, True, f"missing: {path}")
    try:
        import cv2
    except ImportError as error:
        return Result(label, False, True, f"OpenCV needed to open the clip: {error}")
    capture = cv2.VideoCapture(str(path))
    try:
        if not capture.isOpened():
            return Result(label, False, True, f"cannot open {path}")
        width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = capture.get(cv2.CAP_PROP_FPS)
    finally:
        capture.release()
    try:
        info = load_calibration_info(calib_dir) if calib_dir else None
        if info is not None:
            import numpy as np

            resolve_intrinsics(np.eye(3), info, width, height, calib_mode, clip_roi_offset(path))
    except ValueError as error:
        return Result(label, False, True, f"{path}: {error}")
    return Result(label, True, True, f"{path} ({width}x{height}, {fps:.1f} fps, CALIB_MODE={calib_mode})")


def check_serials(human, robot, attached):
    """Both serials set, distinct, and attached.  ``attached`` is a list of serial strings."""
    human, robot = (human or "").strip(), (robot or "").strip()
    results = []
    if not human or not robot:
        results.append(Result("camera serials", False, True,
                              "HUMAN_CAMERA_SERIAL and ROBOT_CAMERA_SERIAL must both be set"))
        return results
    if human == robot:
        results.append(Result("camera serials", False, True,
                              f"both publishers would open camera {human}; they need distinct cameras"))
        return results
    for label, serial in (("human camera", human), ("robot camera", robot)):
        found = serial in attached
        results.append(Result(label, found, True,
                              f"{serial} attached" if found
                              else f"{serial} not attached (attached: {', '.join(attached) or 'none'})"))
    return results


def attached_serials():
    from pypylon import pylon

    return [d.GetSerialNumber() for d in pylon.TlFactory.GetInstance().EnumerateDevices()]


def check_import(module):
    try:
        __import__(module)
    except Exception as error:  # ImportError or a broken native library
        return Result(f"python module {module}", False, True, f"{type(error).__name__}: {error}")
    return Result(f"python module {module}", True, True, "importable")


SOURCES = ("camera", "video", "disabled")


def run_checks(args, serial_lister=attached_serials, importer=check_import):
    """Check what each publisher's source needs.

    camera: models, calibration, serial attached (pypylon). video: models,
    calibration, a readable clip whose size matches the calibration. disabled:
    nothing; that publisher is not started.
    """
    sources = {"human": getattr(args, "human_source", "camera") or "camera",
               "robot": getattr(args, "robot_source", "camera") or "camera"}
    bad = [Result(f"{name} source", False, True, f"must be one of {', '.join(SOURCES)}, got {src!r}")
           for name, src in sources.items() if src not in SOURCES]
    if bad:
        return bad

    results = check_manifest(args.manifest) if getattr(args, "manifest", "") else []
    if sources["human"] == "disabled":
        results.append(Result("human publisher", True, False, "disabled", skipped=True))
    else:
        results += [
            check_model_file("human pose model", args.human_pose),
            check_model_file("human cap model", args.human_cap),
            check_calibration("human calibration", args.human_calib),
        ]
    if sources["robot"] == "disabled":
        results.append(Result("robot publisher", True, False, "disabled", skipped=True))
    else:
        results += [
            check_model_file("robot model", args.robot_model),
            check_model_file("toy model (optional)", args.robot_toy, required=False),
            check_calibration("robot calibration", args.robot_calib),
        ]
    for name, calib in (("human", args.human_calib), ("robot", args.robot_calib)):
        if sources[name] == "video":
            results.append(check_video(f"{name} video", getattr(args, f"{name}_video", ""), calib,
                                       getattr(args, f"{name}_calib_mode", "strict") or "strict"))

    if args.skip_hardware:
        return results
    if any(src != "disabled" for src in sources.values()):
        results.append(importer("ultralytics"))
    serials = {"human": args.human_serial, "robot": args.robot_serial}
    cameras = [name for name, src in sources.items() if src == "camera"]
    if not cameras:
        return results
    pypylon = importer("pypylon")
    results.append(pypylon)
    if not pypylon.ok:
        results.append(Result("camera serials", False, True, "cannot enumerate without pypylon"))
        return results
    try:
        attached = serial_lister()
    except Exception as error:
        results.append(Result("camera enumeration", False, True, str(error)))
        return results
    if len(cameras) == 2:
        results += check_serials(args.human_serial, args.robot_serial, attached)
    else:
        name = cameras[0]
        serial = (serials[name] or "").strip()
        found = bool(serial) and serial in attached
        results.append(Result(f"{name} camera", found, True, f"{serial} attached" if found else
                              f"{name.upper()}_CAMERA_SERIAL {serial or '(unset)'} not attached "
                              f"(attached: {', '.join(attached) or 'none'})"))
    return results


def passed(results):
    # An absent optional item is ok (skipped); a present but invalid one blocks launch.
    return all(r.ok for r in results)


def parse(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    assets = Path(__file__).resolve().parents[1] / "rig" / "assets"
    parser.add_argument("--human-pose", default=str(assets / "human" / "pose.pt"))
    parser.add_argument("--human-cap", default=str(assets / "human" / "cap.pt"))
    parser.add_argument("--human-calib", default=str(assets / "human"))
    parser.add_argument("--robot-model", default=str(assets / "robot" / "robot.pt"))
    parser.add_argument("--robot-toy", default=str(assets / "robot" / "toy.pt"))
    parser.add_argument("--robot-calib", default=str(assets / "robot"))
    parser.add_argument("--human-serial", default="")
    parser.add_argument("--robot-serial", default="")
    parser.add_argument("--human-source", default="camera", choices=SOURCES)
    parser.add_argument("--robot-source", default="camera", choices=SOURCES)
    parser.add_argument("--human-video", default="")
    parser.add_argument("--robot-video", default="")
    parser.add_argument("--human-calib-mode", default="strict", choices=CALIB_MODES)
    parser.add_argument("--robot-calib-mode", default="strict", choices=CALIB_MODES)
    parser.add_argument("--manifest", default="",
                        help="rig/assets/manifest.json: verify the tracked assets' SHA-256 hashes")
    parser.add_argument("--skip-hardware", action="store_true",
                        help="check files only (tests/development); the launcher never uses this")
    return parser.parse_args(argv)


def main(argv=None):
    results = run_checks(parse(argv))
    for r in results:
        status = "SKIPPED " if r.skipped else ("OK      " if r.ok else "FAILED  ")
        print(f"{status} {r.label}: {r.detail}")
    if passed(results):
        print("Rig assets OK.")
        return 0
    print("Rig assets NOT ready; fix the required items above.", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
