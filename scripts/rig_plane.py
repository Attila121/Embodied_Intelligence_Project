"""Floor-plane homographies shared by both rig publishers (numpy only).

Coordinate contract (docs/RIG_BRIDGE.md): one measured rectangle W x H with physical
corners A (0,0), B (W,0), C (W,H), D (0,H) in the room frame.

  human camera: click TL, TR, BL, BR = D, C, A, B -> native origin D, x right, y down
  robot camera: click BL, BR, TR, TL = A, B, C, D -> native origin A, x right, y up

Both map onto the same W x H in metres. No offset is applied and nothing is rejected
for being outside the rectangle; the bridge converts to the room frame and does the
single field check.
"""

import math
import os

import numpy as np

CLICK_ORDER = {"human": "TL,TR,BL,BR", "robot": "BL,BR,TR,TL"}
DEFAULT_PLANE = (3.60, 2.25)


def corner_targets(camera, width_m, height_m):
    """Plane coordinates (metres) of the four clicks, in click order."""
    w, h = float(width_m), float(height_m)
    if camera == "human":
        return np.array([[0, 0], [w, 0], [0, h], [w, h]], dtype=np.float64)
    if camera == "robot":
        return np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float64)
    raise ValueError(f"camera must be human or robot, got {camera!r}")


def plane_from_env(environ=None):
    """(W, H) from PLANE_WIDTH_M / PLANE_HEIGHT_M (run_rig.sh sets both from rig.env)."""
    environ = os.environ if environ is None else environ
    values = []
    for name, default in zip(("PLANE_WIDTH_M", "PLANE_HEIGHT_M"), DEFAULT_PLANE):
        text = str(environ.get(name, "")).strip()
        try:
            value = float(text) if text else default
        except ValueError:
            raise RuntimeError(f"{name} must be a number, got {text!r}") from None
        if not math.isfinite(value) or value <= 0:
            raise RuntimeError(f"{name} must be positive and finite, got {value}")
        values.append(value)
    return tuple(values)


def fit_homography(src, dst):
    """3x3 H with dst ~ H @ src, from four or more point pairs (normalised DLT)."""
    src = np.asarray(src, dtype=np.float64).reshape(-1, 2)
    dst = np.asarray(dst, dtype=np.float64).reshape(-1, 2)
    if len(src) < 4 or len(src) != len(dst):
        raise ValueError("need at least four matching point pairs")

    def normaliser(points):
        centre = points.mean(axis=0)
        scale = math.sqrt(2) / max(np.mean(np.linalg.norm(points - centre, axis=1)), 1e-12)
        return np.array([[scale, 0, -scale * centre[0]], [0, scale, -scale * centre[1]], [0, 0, 1]])

    ts, td = normaliser(src), normaliser(dst)
    s = apply_homography(ts, src)
    d = apply_homography(td, dst)
    rows = []
    for (x, y), (u, v) in zip(s, d):
        rows.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        rows.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, singular, vt = np.linalg.svd(np.asarray(rows))
    if singular[-2] < 1e-10:
        raise ValueError("degenerate corners (three or more collinear points?)")
    hn = vt[-1].reshape(3, 3)
    H = np.linalg.inv(td) @ hn @ ts
    if abs(H[2, 2]) < 1e-12:
        raise ValueError("degenerate homography")
    return H / H[2, 2]


def apply_homography(H, points):
    """Map Nx2 points through a 3x3 homography (same result as cv2.perspectiveTransform)."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    homog = np.hstack([pts, np.ones((len(pts), 1))]) @ np.asarray(H, dtype=np.float64).T
    with np.errstate(divide="ignore", invalid="ignore"):
        return homog[:, :2] / homog[:, 2:3]


CLICK_HINT = {
    "human": "human camera: click TL, TR, BL, BR (a 'Z': top row left to right, then bottom row "
             "left to right) = physical corners D, C, A, B",
    "robot": "robot camera: click BL, BR, TR, TL (around the rectangle, starting bottom-left, "
             "going right first) = physical corners A, B, C, D",
}


def physical_corners(camera, clicks):
    """The clicked pixels reordered as physical corners A, B, C, D."""
    p = np.asarray(clicks, dtype=np.float64).reshape(4, 2)
    if camera == "human":  # clicks are D, C, A, B
        return np.array([p[2], p[3], p[1], p[0]])
    if camera == "robot":  # clicks are A, B, C, D
        return p
    raise ValueError(f"camera must be human or robot, got {camera!r}")


def check_corner_clicks(camera, clicks):
    """Refuse clicks in the wrong order.

    A camera looking down at the floor never mirrors it, so A, B, C, D (counter-clockwise
    seen from above) always form a convex quadrilateral that turns the same way in the
    image (negative turns with image y pointing down), whatever the camera's rotation.
    A self-crossing shape means two clicks were swapped; the opposite turning direction
    means the order was mirrored.
    """
    q = physical_corners(camera, clicks)

    def cross(u, v):  # 2-D cross product (np.cross rejects 2-D vectors in numpy >= 2)
        return float(u[0] * v[1] - u[1] * v[0])

    turns = [cross(q[(i + 1) % 4] - q[i], q[(i + 2) % 4] - q[(i + 1) % 4]) for i in range(4)]
    if all(t < 0 for t in turns):
        return
    if all(t > 0 for t in turns):
        problem = "the corners are mirrored (clicked in the reverse direction)"
    else:
        problem = "the corners form a crossed or degenerate shape (two clicks swapped?)"
    raise ValueError(f"{problem}. Expected order for the {CLICK_HINT[camera]}.")


def plane_homography(camera, clicks, width_m, height_m):
    """Pixel -> plane metres for this camera's click order (refuses a wrong order)."""
    clicks = np.asarray(clicks, dtype=np.float64).reshape(-1, 2)
    if len(clicks) != 4:
        raise ValueError(f"need four clicks ({CLICK_ORDER[camera]}), got {len(clicks)}")
    check_corner_clicks(camera, clicks)
    return fit_homography(clicks, corner_targets(camera, width_m, height_m))
