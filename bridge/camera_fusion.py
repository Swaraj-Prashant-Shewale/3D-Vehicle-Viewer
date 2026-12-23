"""Attach camera class labels to LiDAR boxes (numpy only, no ROS).

    LiDAR track boxes (ego frame) + 2D detections from one camera image  ->  class label per track

For each tracked LiDAR box the 8 corners are projected into the image (camera_geometry) and the resulting rectangle is
compared with the detector's rectangles. The same idea as Autoware's roi_cluster_fusion (Apache-2.0): project each 3D
cluster to a 2D ROI, match by IoU, and let the camera's class override the geometric guess.

Things that make this less trivial than it sounds, and what is done about them:
  * the camera frame is older than the LiDAR state: tracks are moved back to the image time along their velocity;
  * a projected 3D box is looser than the object's silhouette, and a partly seen LiDAR box is smaller than the object:
    the IoU threshold is low, and the match is one-to-one, best score first;
  * a car whose LiDAR box was split in two pieces: the second piece may share the detection when it lies inside it at
    about the same depth and is not obviously another kind of thing;
  * a rider and the bicycle are two detections but one LiDAR object: they are merged into one 'bicycle' rectangle;
  * an object hidden behind another one, or too small for the detector, must not count as 'the camera cannot see it'.
Also reports how far the matched rectangles sit from where the boxes project, which tells you how wrong the
camera mount is (a yaw / pitch correction in degrees).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from bridge_core import _FAMILY, _compatible
from camera_geometry import CameraModel, Proj, box_corners, iou, overlap_frac

# COCO class name -> UI class. Anything else the detector finds still 'confirms' a LiDAR object (it is something) but
# says nothing about its class.
COCO_TO_UI = {"person": "pedestrian", "bicycle": "bicycle", "motorcycle": "motorcycle", "car": "car", "bus": "bus", "truck": "truck",
              # street furniture the LiDAR cannot name (it only sees a low box): COCO knows these three
              "bench": "bench", "potted plant": "planter", "stop sign": "sign"}
_TWO_WHEELERS = ("bicycle", "motorcycle")


@dataclass
class Det2D:
    name: str  # detector class name, e.g. 'car'
    score: float
    box: tuple  # (x1, y1, x2, y2) in image pixels of the (rectified) image the camera model describes

    @property
    def ui(self):
        return COCO_TO_UI.get(self.name)


@dataclass
class FusionCfg:
    min_score: float = 0.30        # detections below this are ignored
    iou_min: float = 0.25          # IoU needed when the LiDAR class and the camera class are the same kind of thing
    iou_min_mismatch: float = 0.40  # ... and when they disagree (a person box inside a car's rectangle is not a match)
    max_depth: float = 60.0        # objects farther than this (m along the optical axis) are not judged
    min_visible: float = 0.6       # a box mostly outside the image is neither matched as 'missed' nor trusted
    min_px: float = 72.0           # rectangles shorter than this (px of the full image) are too small for the detector
    occluded_by: float = 0.7       # a box this much covered by a nearer box is hidden: no verdict
    mount_max_size: float = 6.0    # the mount check only uses boxes up to this long/wide: the centre of a long, partly seen box (a bus, a truck) is not where its detection is
    share_inside: float = 0.8      # a second LiDAR piece may share a detection if this much of it is inside
    share_depth: float = 3.0       # ... and its depth is within max(this, 25 %) of the first piece's
    rider_inside: float = 0.4      # a person box is a rider if this much of it overlaps a (motor)bike box
    rider_bike_score: float = 0.5  # ... and the bike detection is at least this sure (a faint 'bicycle' on a pedestrian's legs is not a bike)
    ped_max_size: float = 2.0      # a LiDAR box longer or wider than this (m) is not a pedestrian, whatever the camera says
    full_weight_range: float = 30.0  # the detector is trusted fully up to here (m) and half as much at max_depth


@dataclass
class FusionResult:
    matches: list = field(default_factory=list)  # [(gid, ui class or None, range-weighted confidence, match score)]
    seen_unmatched: list = field(default_factory=list)  # gids in clear view with no detection
    offsets: list = field(default_factory=list)  # [(du_rad, dv_rad, gid)] detection minus projection, per good match
    n_dets: int = 0
    n_in_view: int = 0


def merge_riders(dets: list, cfg: FusionCfg) -> list:
    """A person on a bicycle or motorcycle: one object for the LiDAR, two rectangles for the detector. Replace the pair by
    one rectangle (their union) of the bike's class."""
    bikes = [d for d in dets if d.name in _TWO_WHEELERS]
    persons = [d for d in dets if d.name == "person"]
    if not bikes or not persons:
        return dets
    bikes = [replace(b) for b in bikes]  # the merged rectangle must not change the caller's detections
    drop = set()
    for b in bikes:
        for p in persons:
            if id(p) in drop:
                continue
            cx = (p.box[0] + p.box[2]) / 2
            on_bike = (b.score >= cfg.rider_bike_score and overlap_frac(p.box, b.box) >= cfg.rider_inside and b.box[0] <= cx <= b.box[2]
                       and p.box[1] < b.box[1] + 0.5 * (b.box[3] - b.box[1])  # the rider's head is above the bike's middle
                       and p.box[3] <= b.box[3] + 0.25 * (b.box[3] - b.box[1]))  # the rider's feet are not far below the bike
            if on_bike:
                drop.add(id(p))
                b.box = (min(b.box[0], p.box[0]), min(b.box[1], p.box[1]), max(b.box[2], p.box[2]), max(b.box[3], p.box[3]))
                b.score = min(b.score, p.score)  # the pair is only as sure as its weaker half
    kept = [d for d in dets if id(d) not in drop and d.name not in _TWO_WHEELERS]
    return kept + bikes


def fuse(states, dets, cam: CameraModel, cfg: FusionCfg | None = None) -> FusionResult:
    """states: [(gid, x, y, yaw, l, w, h, lidar_cls)] (ego frame, at the image time); dets: [Det2D]."""
    cfg = cfg or FusionCfg()
    res = FusionResult()
    dets = merge_riders([d for d in dets if d.score >= cfg.min_score], cfg)
    res.n_dets = len(dets)

    projs: list[tuple[tuple, Proj]] = []
    for st in states:
        gid, x, y, yaw, l, w, h, lcls = st
        pr = cam.project_box(box_corners(x, y, yaw, l, w, h))
        if pr is not None and pr.depth <= cfg.max_depth:
            projs.append((st, pr))
    res.n_in_view = len(projs)

    # candidate pairs, best score first
    pairs = []
    for i, (st, pr) in enumerate(projs):
        if pr.visible < cfg.min_visible:
            continue
        for j, d in enumerate(dets):
            if d.ui == "pedestrian" and max(st[4], st[5]) > cfg.ped_max_size:
                continue
            s = iou(pr.box, d.box)
            ok = _compatible(st[7], d.ui) if d.ui else True
            if s >= (cfg.iou_min if ok else cfg.iou_min_mismatch):
                pairs.append((s, i, j))
    pairs.sort(reverse=True)

    used_p, used_d, owner = set(), set(), {}
    for s, i, j in pairs:
        if i in used_p or j in used_d:
            continue
        used_p.add(i)
        used_d.add(j)
        owner[j] = i
        _record(res, projs[i], dets[j], s, cam, cfg)

    # a detection already taken by one LiDAR piece can be shared by another piece inside it at the same depth
    for i, (st, pr) in enumerate(projs):
        if i in used_p or pr.visible < cfg.min_visible:
            continue
        for j, d in enumerate(dets):
            if j not in owner or (d.ui and not _compatible(st[7], d.ui)) or (d.ui == "pedestrian" and max(st[4], st[5]) > cfg.ped_max_size):
                continue
            ost, opr = projs[owner[j]]
            d0 = opr.depth
            near = max(st[4], st[5]) >= 1.3  # a piece as wide as a car's face; not a bin, a bollard or a person standing next to it
            tall = 0.5 * ost[6] <= st[6] <= 1.3 * ost[6]  # a piece of a car is about as tall as the car; a bin, a bollard, a person is not
            if near and tall and overlap_frac(pr.box, d.box) >= cfg.share_inside and abs(pr.depth - d0) <= max(cfg.share_depth, 0.25 * d0):
                used_p.add(i)
                res.matches.append((st[0], d.ui, d.score * 0.7 * _range_weight(pr.depth, cfg), 0.0))
                break

    # a mount that is a few degrees off makes real pairs miss each other. For the mount check only, pair what is left by
    # distance between the feet-centre points (no label is given from these)
    left_p = [i for i, (st, pr) in enumerate(projs) if i not in used_p and pr.visible >= 0.95 and pr.depth <= 40.0
              and (pr.box[3] - pr.box[1]) >= cfg.min_px]
    left_d = [j for j in range(len(dets)) if j not in owner and dets[j].score >= 0.5 and dets[j].ui]
    loose, loose_paired = [], set()
    for i in left_p:
        pb = projs[i][1].box
        ph = pb[3] - pb[1]
        for j in left_d:
            d = dets[j]
            if not _compatible(projs[i][0][7], d.ui):
                continue
            dd = math.hypot((d.box[0] + d.box[2]) / 2 - (pb[0] + pb[2]) / 2, d.box[3] - pb[3]) / ph
            if dd <= 1.5:
                loose.append((dd, i, j))
    loose.sort()
    lp, ld = set(), set()
    for dd, i, j in loose:
        if i in lp or j in ld:
            continue
        lp.add(i)
        ld.add(j)
        loose_paired.add(i)
        pb, db = projs[i][1].box, dets[j].box
        if db[3] < cam.K.height - 2 and db[1] > 2 and max(projs[i][0][4], projs[i][0][5]) <= cfg.mount_max_size:
            res.offsets.append((*_angles(cam, (db[0] + db[2]) / 2, db[3], (pb[0] + pb[2]) / 2, pb[3]), projs[i][0][0]))

    # in clear view but no detection: only a verdict when the detector could have seen it
    order = sorted(range(len(projs)), key=lambda k: projs[k][1].depth)
    for rank, i in enumerate(order):
        st, pr = projs[i]
        if i in used_p or i in loose_paired or pr.visible < cfg.min_visible or (pr.box[3] - pr.box[1]) < cfg.min_px or not pr.inside:
            continue
        hidden = any(overlap_frac(pr.box, projs[k][1].box) >= cfg.occluded_by for k in order[:rank] if projs[k][1].depth < pr.depth - 0.5)
        if not hidden:
            res.seen_unmatched.append(st[0])
    return res


def _range_weight(depth: float, cfg: FusionCfg) -> float:
    """1 up to full_weight_range, falling linearly to 0.5 at max_depth: far detections are less reliable."""
    if depth <= cfg.full_weight_range or cfg.max_depth <= cfg.full_weight_range:
        return 1.0
    return max(0.5, 1.0 - 0.5 * (depth - cfg.full_weight_range) / (cfg.max_depth - cfg.full_weight_range))


def _record(res: FusionResult, st_pr, d: Det2D, score: float, cam: CameraModel, cfg: FusionCfg):
    (st, pr) = st_pr
    res.matches.append((st[0], d.ui, d.score * _range_weight(pr.depth, cfg), score))
    if score >= 0.3 and pr.visible >= 0.95 and d.box[3] < cam.K.height - 2 and d.box[1] > 2 and max(st[4], st[5]) <= cfg.mount_max_size:  # not cut by the image edge, not a long box
        # the feet line is the most reliable edge
        res.offsets.append((*_angles(cam, (d.box[0] + d.box[2]) / 2, d.box[3], (pr.box[0] + pr.box[2]) / 2, pr.box[3]), st[0]))


def _angles(cam: CameraModel, u_det, v_det, u_proj, v_proj):
    """(horizontal, vertical) angle in radians from the projected point to the detected point: pixel offsets are tangents,
    so off-axis points would otherwise give a too large correction."""
    K = cam.K
    return (math.atan((u_det - K.cx) / K.fx) - math.atan((u_proj - K.cx) / K.fx),
            math.atan((v_det - K.cy) / K.fy) - math.atan((v_proj - K.cy) / K.fy))


class MountCheck:
    """Collects the horizontal / vertical offsets between detections and projected boxes and says how to correct the
    camera mount. Each object counts once: samples of one object follow each other and are not independent (a lead car
    seen for 10 s would otherwise outvote everything else), so the answer is the median over the objects of each
    object's own median. It needs `min_objects` objects with a few samples each, and is a hint, not a calibration."""

    def __init__(self, per_object=30, keep_objects=40, min_objects=4, min_samples=5):
        self.per_object, self.keep_objects, self.min_objects, self.min_samples = per_object, keep_objects, min_objects, min_samples
        self.obj: dict = {}  # track id -> ([du], [dv]); the most recently seen object is last

    def add(self, offsets):
        for du, dv, gid in offsets:
            lists = self.obj.pop(gid, None) or ([], [])
            lists[0].append(du)
            lists[1].append(dv)
            del lists[0][:-self.per_object], lists[1][:-self.per_object]
            self.obj[gid] = lists
        while len(self.obj) > self.keep_objects:
            del self.obj[next(iter(self.obj))]

    def suggestion(self):
        """-> (yaw_deg, pitch_deg) to ADD to the camera mount's yaw and pitch, or None."""
        ready = [(np.median(du), np.median(dv)) for du, dv in self.obj.values() if len(du) >= self.min_samples]
        if len(ready) < self.min_objects:
            return None
        du, dv = float(np.median([r[0] for r in ready])), float(np.median([r[1] for r in ready]))
        # a detection right of the projection (du > 0): the real camera is turned further left, so yaw must increase.
        # the feet line lower in the image than projected (dv > 0): the real camera is tilted down less, so pitch decreases.
        return math.degrees(du), -math.degrees(dv)
