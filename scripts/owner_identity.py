"""Owner/stranger identity for the overhead human camera (numpy only, no cv2/ROS).

Ported from Haichen's ``cap_pose_publisher_stable_identity.py`` (tracker, cap-to-head
association, owner hysteresis, keypoint sanitising). Changes from the original:

1. Thresholds are in seconds, each with a minimum frame count, so behaviour does not
   depend on the processing rate. In the original they were frame counts: 12 frames
   at 4 Hz is 3 s, at 15 Hz 0.8 s. The defaults match the original at about 15 Hz.
2. Prediction and velocity are per second, and the prediction horizon is capped. The
   original advanced one step per missed frame with 0.85 decay, about 0.45 s total.
3. Current-observation rule: ``FrameIdentity.owner_detection`` is set only when the
   owner's track was matched to a detection *in this frame*. A predicted or coasting
   track keeps the identity but never produces a position.
4. Ground pose: positions are the ankle midpoint mapped through the homography, with
   no offset and no bounds rejection (coordinate contract in docs/RIG_BRIDGE.md).

What hysteresis does and does not do: it stops owner flips caused by intermittent or
wrong cap detections. It does not stop the tracker from swapping track IDs when people
cross or are occluded. A swap moves the owner label to the other person, and only
sustained cap evidence moves it back (after ``owner_switch_s``). Once the cap has been
removed, nothing corrects a swap. This is accepted and documented (R2 in PROGRESS.md).
"""

import math
import os
from dataclasses import dataclass, field, fields
from typing import Dict, List, Optional, Tuple

import numpy as np

from rig_plane import apply_homography  # noqa: F401  (re-exported for the publisher)

# ---------------- COCO keypoint indices ----------------
NOSE = 0
LEFT_EYE, RIGHT_EYE = 1, 2
LEFT_EAR, RIGHT_EAR = 3, 4
LEFT_SHOULDER, RIGHT_SHOULDER = 5, 6
LEFT_ELBOW, RIGHT_ELBOW = 7, 8
LEFT_WRIST, RIGHT_WRIST = 9, 10
LEFT_HIP, RIGHT_HIP = 11, 12
LEFT_KNEE, RIGHT_KNEE = 13, 14
LEFT_ANKLE, RIGHT_ANKLE = 15, 16
HEAD_KPTS = [NOSE, LEFT_EYE, RIGHT_EYE, LEFT_EAR, RIGHT_EAR]


@dataclass(frozen=True)
class IdentityConfig:
    # Tracking (pixels at 1900x1200; seconds).
    track_max_match_distance_px: float = 260.0
    track_gate_growth_px_per_s: float = 300.0   # original: +20 px per missed frame
    track_gate_growth_max_px: float = 120.0
    track_max_missed_s: float = 2.0             # original: 30 frames
    track_max_predict_s: float = 0.45           # original: 0.85-decayed steps
    track_velocity_alpha: float = 0.40
    # Owner evidence and hysteresis.
    owner_cap_max_distance_px: float = 180.0
    owner_acquire_s: float = 0.2                # original: 4 frames
    owner_acquire_min_frames: int = 3
    owner_switch_s: float = 0.7                 # original: 12 frames
    owner_switch_min_frames: int = 4
    kpt_conf_thres: float = 0.20

    def __post_init__(self):
        for f in fields(self):
            value = getattr(self, f.name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f"{f.name} must be finite and >= 0, got {value}")
        if self.owner_acquire_min_frames < 1 or self.owner_switch_min_frames < 1:
            raise ValueError("minimum frame counts must be >= 1")

    @classmethod
    def from_env(cls, environ=None):
        """Override any field with its upper-case name, e.g. OWNER_SWITCH_S=1.0."""
        environ = os.environ if environ is None else environ
        values = {}
        for f in fields(cls):
            text = str(environ.get(f.name.upper(), "")).strip()
            if text:
                try:
                    values[f.name] = int(text) if f.type in (int, "int") else float(text)
                except ValueError:
                    raise ValueError(f"{f.name.upper()} must be a number, got {text!r}") from None
        return cls(**values)


# ========================= GEOMETRY HELPERS =========================

def box_center(xyxy):
    x1, y1, x2, y2 = xyxy
    return np.array([(x1 + x2) * 0.5, (y1 + y2) * 0.5], dtype=np.float32)


def tracking_center(box):
    """The bbox centre is steadier than the ankles for frame-to-frame association."""
    return box_center(box)


def bbox_iou(box_a, box_b) -> float:
    ax1, ay1, ax2, ay2 = map(float, box_a)
    bx1, by1, bx2, by2 = map(float, box_b)
    iw = max(0.0, min(ax2, bx2) - max(ax1, bx1))
    ih = max(0.0, min(ay2, by2) - max(ay1, by1))
    inter = iw * ih
    union = (max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
             + max(0.0, bx2 - bx1) * max(0.0, by2 - by1) - inter)
    return inter / union if union > 1e-9 else 0.0


def sanitize_keypoints(kxy, kconf=None, kpt_conf_thres=0.20):
    """Turn (0,0), non-finite and low-confidence keypoints into NaN.

    Ultralytics reports invisible keypoints as (0, 0).
    """
    result = np.asarray(kxy, dtype=np.float32).copy()
    if result.size == 0:
        return result
    invalid = ~np.isfinite(result).all(axis=-1)
    invalid |= (np.abs(result[..., 0]) < 1e-6) & (np.abs(result[..., 1]) < 1e-6)
    if kconf is not None and np.size(kconf) > 0:
        invalid |= np.asarray(kconf) < kpt_conf_thres
    result[invalid] = np.nan
    return result


def head_reference_from_person(kps, box):
    """Nose; else the mean of visible head keypoints; else the upper centre of the box."""
    if kps is not None and len(kps) > NOSE:
        nose = kps[NOSE]
        if np.isfinite(nose).all():
            return nose.astype(np.float32)
        head = [kps[i] for i in HEAD_KPTS if i < len(kps) and np.isfinite(kps[i]).all()]
        if head:
            return np.mean(np.asarray(head, dtype=np.float32), axis=0)
    x1, y1, x2, y2 = map(float, box)
    return np.array([(x1 + x2) * 0.5, y1 + 0.16 * (y2 - y1)], dtype=np.float32)


def keep_top_two_people(ppl_xyxy, ppl_kxy, ppl_conf):
    """At most two people, ranked by confidence (or by box area without confidences)."""
    count = len(ppl_xyxy)
    if count <= 2:
        return ppl_xyxy, ppl_kxy, ppl_conf
    if ppl_conf is not None and len(ppl_conf) == count:
        order = np.argsort(-ppl_conf)
    else:
        areas = (ppl_xyxy[:, 2] - ppl_xyxy[:, 0]) * (ppl_xyxy[:, 3] - ppl_xyxy[:, 1])
        order = np.argsort(-areas)
    sel = order[:2]
    return (ppl_xyxy[sel],
            ppl_kxy[sel] if len(ppl_kxy) else ppl_kxy,
            ppl_conf[sel] if ppl_conf is not None and len(ppl_conf) else ppl_conf)


def ground_pose_from_ankles(kps, H):
    """(x, y, theta) on the floor plane from both ankles, or None.

    x/y: ankle midpoint in plane metres. theta: radians in the plane's own axes.

    The human plane (origin D, x towards C, y towards A) is LEFT-handed seen from
    above, so a person's forward direction is the left-to-right ankle vector turned
    by +90 degrees in plane coordinates: (side_y, -side_x). Haichen's original used
    (-side_y, side_x), the right-handed formula, which reports the person facing
    backwards (found by tests/test_rig_contract.py). COCO left/right are the person's
    own sides.

    No offset is applied and nothing is rejected for being outside the rectangle;
    the bridge does the field check once.
    """
    if H is None or kps is None or len(kps) <= RIGHT_ANKLE:
        return None
    left, right = kps[LEFT_ANKLE], kps[RIGHT_ANKLE]
    if not (np.isfinite(left).all() and np.isfinite(right).all()):
        return None
    feet = apply_homography(H, [left, right])
    if not np.isfinite(feet).all():
        return None
    side = feet[1] - feet[0]
    if np.linalg.norm(side) < 1e-6:
        return None
    centre = (feet[0] + feet[1]) * 0.5
    theta = math.atan2(-side[0], side[1])  # atan2 of forward (side_y, -side_x)
    return float(centre[0]), float(centre[1]), float(theta)


# ========================= TRACKING =========================

@dataclass
class PersonTrack:
    track_id: int
    center: np.ndarray
    bbox: np.ndarray
    last_seen: float
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2, dtype=np.float32))
    last_detection_index: Optional[int] = None

    def missed_for(self, now):
        return max(0.0, now - self.last_seen)

    def predicted_center(self, now, max_predict_s):
        return self.center + self.velocity * min(self.missed_for(now), max_predict_s)

    def update(self, center, bbox, detection_index, now, alpha):
        center = np.asarray(center, dtype=np.float32)
        dt = now - self.last_seen
        if dt > 1e-6:
            measured = (center - self.center) / dt
            self.velocity = ((1.0 - alpha) * self.velocity + alpha * measured).astype(np.float32)
        self.center = center
        self.bbox = np.asarray(bbox, dtype=np.float32)
        self.last_seen = now
        self.last_detection_index = int(detection_index)


class PersonTracker:
    """Small multi-object tracker for at most two people (exhaustive assignment)."""

    def __init__(self, config: IdentityConfig):
        self.config = config
        self.reset()

    def reset(self):
        self.tracks: Dict[int, PersonTrack] = {}
        self.next_track_id = 1

    def active_track_ids(self) -> List[int]:
        return list(self.tracks.keys())

    def update(self, boxes, now) -> Dict[int, int]:
        """Update tracks with this frame's boxes; return {detection_index: track_id}."""
        cfg = self.config
        boxes = np.asarray(boxes, dtype=np.float32).reshape(-1, 4)
        centers = [tracking_center(b) for b in boxes]
        tracks = list(self.tracks.values())
        for track in tracks:
            track.last_detection_index = None

        costs: List[List[Optional[float]]] = []
        for track in tracks:
            predicted = track.predicted_center(now, cfg.track_max_predict_s)
            gate = cfg.track_max_match_distance_px + min(
                cfg.track_gate_growth_max_px,
                cfg.track_gate_growth_px_per_s * track.missed_for(now))
            row = []
            for j, c in enumerate(centers):
                d = float(np.linalg.norm(predicted - c))
                row.append(None if d > gate else d + 80.0 * (1.0 - bbox_iou(track.bbox, boxes[j])))
            costs.append(row)

        best: List[Tuple[int, int]] = []
        best_key = (math.inf, math.inf)

        def search(i, used, assignment, total):
            nonlocal best, best_key
            if i >= len(tracks):
                key = (-len(assignment), total)
                if key < best_key:
                    best_key, best = key, assignment.copy()
                return
            search(i + 1, used, assignment, total)
            for j in range(len(centers)):
                if j in used or costs[i][j] is None:
                    continue
                used.add(j)
                assignment.append((i, j))
                search(i + 1, used, assignment, total + costs[i][j])
                assignment.pop()
                used.remove(j)

        search(0, set(), [], 0.0)

        detection_to_track: Dict[int, int] = {}
        for i, j in best:
            tracks[i].update(centers[j], boxes[j], j, now, cfg.track_velocity_alpha)
            detection_to_track[j] = tracks[i].track_id
        for j, c in enumerate(centers):
            if j in detection_to_track:
                continue
            tid = self.next_track_id
            self.next_track_id += 1
            self.tracks[tid] = PersonTrack(tid, np.asarray(c, dtype=np.float32), boxes[j].copy(),
                                           now, last_detection_index=j)
            detection_to_track[j] = tid
        for tid in [t for t, tr in self.tracks.items() if tr.missed_for(now) > cfg.track_max_missed_s]:
            del self.tracks[tid]
        return detection_to_track


# ========================= OWNER EVIDENCE =========================

def find_frame_owner_candidate(people_boxes, people_kps, detection_to_track, cap_boxes,
                               cap_confidences, config: IdentityConfig):
    """(track_id, cap_index, distance) of this frame's best cap-under-head match, or Nones.

    The cap centre must lie in the person's head window (box ±18% width, from 25% of
    the height above the top to 42% below it) and within an adaptive radius of the
    head reference. A candidate is only evidence; the stabilizer decides the owner.
    """
    if len(people_boxes) == 0 or len(cap_boxes) == 0:
        return None, None, math.inf
    best_track, best_cap, best_dist, best_score = None, None, math.inf, math.inf
    for ci, cap_box in enumerate(cap_boxes):
        cc = box_center(cap_box)
        conf = float(cap_confidences[ci]) if ci < len(cap_confidences) else 0.0
        for pi, pbox in enumerate(people_boxes):
            if pi not in detection_to_track:
                continue
            x1, y1, x2, y2 = map(float, pbox)
            w, h = max(1.0, x2 - x1), max(1.0, y2 - y1)
            if not ((x1 - 0.18 * w) <= cc[0] <= (x2 + 0.18 * w)
                    and (y1 - 0.25 * h) <= cc[1] <= (y1 + 0.42 * h)):
                continue
            kps = people_kps[pi] if pi < len(people_kps) else None
            dist = float(np.linalg.norm(cc - head_reference_from_person(kps, pbox)))
            if dist > min(240.0, max(config.owner_cap_max_distance_px, 0.28 * h)):
                continue
            score = dist - 30.0 * conf
            if score < best_score:
                best_track, best_cap, best_dist, best_score = detection_to_track[pi], ci, dist, score
    return best_track, best_cap, best_dist


class OwnerIdentityStabilizer:
    """Temporal hysteresis: a candidate must persist for a time *and* a frame count."""

    def __init__(self, config: IdentityConfig):
        self.config = config
        self.reset()

    def reset(self):
        self.owner: Optional[int] = None
        self._reset_pending()

    def _reset_pending(self):
        self.pending: Optional[int] = None
        self.pending_count = 0
        self.pending_since = 0.0

    def _push(self, candidate, now, seconds, min_frames):
        if self.pending == candidate:
            self.pending_count += 1
        else:
            self.pending, self.pending_count, self.pending_since = candidate, 1, now
        return self.pending_count >= min_frames and now - self.pending_since >= seconds - 1e-9

    def update(self, candidate, active_track_ids, now, evaluated=True) -> Optional[int]:
        """``evaluated=False``: the cap model did not run on this frame (CAP_EVERY_N), so
        the frame is no evidence either way. It neither confirms nor resets a pending
        candidate and does not count towards the minimum frame numbers."""
        cfg = self.config
        if self.owner is not None and self.owner not in set(active_track_ids):
            self.reset()  # the owner's track expired
        if not evaluated:
            return self.owner
        if self.owner is None:
            if candidate is None:
                self._reset_pending()
            elif self._push(candidate, now, cfg.owner_acquire_s, cfg.owner_acquire_min_frames):
                self.owner = candidate
                self._reset_pending()
            return self.owner
        if candidate is None or candidate == self.owner:
            self._reset_pending()  # no cap this frame keeps the owner (R2)
            return self.owner
        if self._push(candidate, now, cfg.owner_switch_s, cfg.owner_switch_min_frames):
            self.owner = candidate
            self._reset_pending()
        return self.owner


# ========================= PIPELINE =========================

@dataclass
class FrameIdentity:
    detection_to_track: Dict[int, int]
    owner_track: Optional[int]           # identity, kept while the track is alive
    owner_detection: Optional[int]       # detection index of the owner IN THIS FRAME, or None
    stranger_detection: Optional[int]    # first visible person that is not owner or pending
    owner_cap_index: Optional[int]
    pending_track: Optional[int]
    pending_count: int


class IdentityPipeline:
    def __init__(self, config: Optional[IdentityConfig] = None):
        self.config = config or IdentityConfig()
        self.tracker = PersonTracker(self.config)
        self.stabilizer = OwnerIdentityStabilizer(self.config)

    def reset(self):
        """Forget all tracks and the owner, e.g. when a replayed clip loops."""
        self.tracker.reset()
        self.stabilizer.reset()

    def update(self, now, people_boxes, people_kps, people_conf, cap_boxes, cap_conf) -> FrameIdentity:
        """people_kps must already be sanitised; at most two people are used.

        cap_boxes=None means the cap model did not run on this frame (no evidence).
        """
        people_boxes = np.asarray(people_boxes, dtype=np.float32).reshape(-1, 4)
        people_kps = np.asarray(people_kps, dtype=np.float32).reshape(-1, 17, 2)
        det_to_track = self.tracker.update(people_boxes, now)
        evaluated = cap_boxes is not None
        candidate, cap_index = None, None
        if evaluated:
            candidate, cap_index, _ = find_frame_owner_candidate(
                people_boxes, people_kps, det_to_track,
                np.asarray(cap_boxes, dtype=np.float32).reshape(-1, 4),
                np.asarray(cap_conf, dtype=np.float32).reshape(-1), self.config)
        owner = self.stabilizer.update(candidate, self.tracker.active_track_ids(), now, evaluated)
        owner_det = next((d for d, t in det_to_track.items() if owner is not None and t == owner), None)
        pending = self.stabilizer.pending
        stranger = next((d for d in sorted(det_to_track)
                         if det_to_track[d] != owner and det_to_track[d] != pending), None)
        return FrameIdentity(det_to_track, owner, owner_det, stranger,
                             cap_index if candidate is not None and candidate == owner else None,
                             pending, self.stabilizer.pending_count)
