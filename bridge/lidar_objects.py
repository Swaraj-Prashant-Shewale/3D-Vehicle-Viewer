"""LiDAR-only object detection for the bridge (numpy only; scipy is used if installed).

    ego-frame points (one MID-360 frame) -> list[Det]   (class, centre, heading, l/w/h)

Pipeline: local ground removal -> obstacle points -> bird's-eye-view clustering -> min-area rectangle per cluster ->
heading + size + class from the cluster's shape and height -> completion of partly seen boxes.

This is a geometric detector, not a learned one. Expect: cars, trucks, people and cyclists on or beside the road to be
found and sized plausibly; classes to be wrong now and then (an SUV seen from behind looks like a car). It assumes the
ground is roughly flat and that the lidar mount is calibrated so the ground is at z = 0 (see the bridge's ground check).

"Vehicle" is a claim a cluster has to earn. A cluster the footprint/height rules would call a vehicle is demoted to
'unknown' (or dropped when it is longer than 6 m) when it has a property no road vehicle has (see vehicle_veto()):
taller than any truck or reaching the top of the scan (building walls, columns, trees), floating above the ground
(canopies, upper facades), too low for its class (hedges, planters, benches), or a short visible stub that would be
inflated to a truck. The thresholds come from replaying two real campus recordings with no vehicles in them (see
docs/02-bridge-lidar.md); they are checked against the simulator, NOT against real vehicles, which were not available.
After the gate, a vehicle label must also be EARNED by the 3-D points of the cluster (vehicle_evidence.py, lidar_objects.vehicle_evidence, default
on): not foliage, a flat-sided van / truck / bus, a body under 1.9 m for a car / suv, enough points. A cluster that fails is demoted like a vetoed
one. Measured on the two recordings and in the simulator (not on a real vehicle, none was available): see that module's docstring.
The gate is judged on one frame. On top of it the TRACKER makes the vehicle class a claim that has to be earned over time (bridge_core.VehicleEvidence,
lidar_objects.vehicle_evidence_time): a vehicle-class box is drawn as grey 'unknown' until it has moved at 3 m/s or more, or has read as a vehicle that
does not look like foliage for about 1.2 s. For that the detector hands over, with every vehicle-class Det, what the cluster looked like before its box was
completed to the nominal size (Det.aux, vehicle_aux(): visible extents, point count, flat-face share, scattering, gap to other clusters, range-limit
flag). No published algorithm is used for this; it is an n-of-m confirmation over a sliding window, the usual track-confirmation idea (not cited).
Known costs of the gate: a box truck or double-decker taller than veto_tall (3.6 m) is shown as 'structure'/'unknown'
(raise it: lidar_objects.vehicle_max_height). Static things 0.8 - 2.5 m high with a car-like footprint (hedges, low
walls, benches, barriers), a 3 m wall of truck length and small trees with a trunk (3 m in all) still look like vehicles
to geometry alone; the bridge's static-point check or a camera is needed to tell them apart.

What is NOT a vehicle, pedestrian, bicycle or cone is then named by cluster_kind(): 'tree' / 'bush' (foliage: the points scatter
in 3D instead of lying on a surface), 'structure' (solid: building, column, wall, fence), 'pole' (thin and tall). Only the
foliage-versus-solid split is backed by data (about 0.8 balanced accuracy between the two recordings, against camera
segmentation as stand-in ground truth: docs/02-bridge-lidar.md). A solid seen at a corner (two faces) scatters like foliage, so
foliage must also not lie on one or two flat vertical faces (rect_planarity, 0.10 m; cross-recording gain +0.03 / +0.01 balanced
accuracy; the simulator names no solid 'tree' with it, about half of corner views without). A hedge or screen thinner than about
0.35 m lies on one line and is then named 'structure'. Tree-versus-bush, pole, and the "structure" subtypes are not separable or
not measured; below 1.5 m vegetation and structure cannot be told apart at all, so those stay 'unknown'. 'bench' exists
but is off (no evidence). Foliage scatter after Weinmann et al. 2014 (eigenvalue features, reimplemented here).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

import vehicle_evidence
from bridge_core import Det

try:  # optional speed-up
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components as _cc
except Exception:  # pragma: no cover
    _cc = None

NOMINAL = {"car": (4.6, 1.9, 1.5), "suv": (4.9, 2.0, 1.8), "van": (5.2, 2.0, 2.0), "truck": (8.5, 2.5, 3.3), "bus": (11.5, 2.55, 3.3)}
VEHICLES = set(NOMINAL)


@dataclass
class LidarCfg:
    cell: float = 0.4           # BEV cluster cell (m)
    ground_cell: float = 2.0    # ground-height estimation cell (m)
    ground_clip: float = 0.3    # local ground is assumed to be within +-this of z = 0
    min_height: float = 0.2     # points this far above the local ground are obstacles
    max_height: float = 4.2
    min_points: int = 6
    max_range: float = 40.0
    max_extent: float = 12.0    # longer clusters (walls, fences, buildings) are dropped
    keep_unknown: bool = True   # report clusters that look like nothing in particular (<= 6 m) as 'unknown'
    far_gap_range: float = 15.0  # beyond this range cells also join across a one-cell gap (the scan gets sparse)
    origin: tuple = (-0.2, 0.0)  # sensor position in the ego frame (decides which side of a box is hidden)
    # vehicle gate (see vehicle_veto); all heights are above the local ground
    veto: bool = True
    veto_tall: float = 3.6       # taller than this is not a vehicle (a bus is ~3.3 m; box trucks up to ~4 m exist: raise it with lidar_objects.vehicle_max_height)
    veto_clip_points: int = 5    # this many points above max_height right over the cluster ...
    veto_clip_min_h: float = 3.0  # ... and the cluster itself at least this tall = it continues up (wall, tree). A low car under an overpass is not vetoed
    veto_floating: float = 0.65  # lowest point this high = nothing touches the ground (canopy, facade); sim vehicles <= 0.51 at the default mount
    sensor_z: float = 0.6        # sensor height above the ground: the lowest beam (-7 deg) cannot see below z = sensor_z - range * tan(7 deg)
    veto_low_carlike: float = 1.15   # car/suv/van lower than this are hedges, planters, benches ...
    veto_low_range: float = 25.0     # ... but only up to this range: beyond it real cars also look this low (sparse returns; sim cars at 30 m: 0.96 - 1.1 m)
    veto_min_height: tuple = (("van", 1.9), ("truck", 2.4), ("bus", 2.6))
    veto_min_visible: float = 2.0    # van/truck/bus must show at least this much of their length (a 1 m column is not a truck)
    evidence: bool = True            # a vehicle label must also be earned by the 3-D shape of its points (vehicle_evidence.py), lidar_objects.vehicle_evidence
    evidence_cfg: vehicle_evidence.EvidenceCfg = field(default_factory=vehicle_evidence.EvidenceCfg)
    grow_min_points: int = 20    # van/truck/bus clusters with fewer points are not completed to nominal size (cars always are)
    # kinds of things that are not vehicles / people / cones (see cluster_kind)
    kinds: bool = True
    kind_min_points: int = 8      # fewer points carry no usable shape
    kind_foliage: tuple = (0.14, 0.22)  # scattering sqrt(l3/l1) at or above this = foliage; (fewer than kind_split points, at least)
    kind_split: int = 30
    kind_low: float = 1.5         # below this height vegetation and structure cannot be told apart: stays 'unknown'
    kind_lifted: float = 0.65     # lowest point this high: a canopy (decides tree rather than bush)
    kind_tree_h: float = 2.0
    kind_planar: tuple = (0.10, 0.75, 15)   # foliage veto: line distance (m), min fraction of points on two lines, min points
    kind_pole: tuple = (0.3, 2.3, 0.7, 0.8)   # max footprint, min height, max lowest point, min linearity
    kind_bench: bool = False      # shape-only rule, no evidence in the recordings
    # what a vehicle-class detection looked like before its box was completed (Det.aux); the tracker's vehicle evidence reads it (bridge_core.VehicleEvidence)
    aux: bool = True
    alt: bool = True            # ... and what it is if it is not a vehicle (Det.aux['alt'], see alt_view): drawn by the tracker while the vehicle claim is not earned
    alt_min_size: float = 0.8   # m: an unearned vehicle box whose visible extent is smaller than this in both directions is not drawn at all


# ---------------------------------------------------------------------------------------------- stages


def split_ground(p: np.ndarray, cfg: LidarCfg):
    """Returns (obstacle mask, height above local ground). Local ground = lowest point per ground_cell, limited to
    +-ground_clip around z = 0 (so a cell that only shows a car body does not become 'ground')."""
    gc = cfg.ground_cell
    key = (np.floor(p[:, 0] / gc).astype(np.int64) + 100_000) * 200_003 + (np.floor(p[:, 1] / gc).astype(np.int64) + 100_000)
    uniq, inv = np.unique(key, return_inverse=True)
    minz = np.full(len(uniq), np.inf)
    np.minimum.at(minz, inv, p[:, 2])
    rel = p[:, 2] - np.clip(minz, -cfg.ground_clip, cfg.ground_clip)[inv]
    return (rel > cfg.min_height) & (p[:, 2] < cfg.max_height), rel


def cluster_bev(xy: np.ndarray, cfg: LidarCfg):
    """Connected components of occupied BEV cells. Near cells join their 8 neighbours; cells beyond far_gap_range also
    join across a one-cell gap. Returns a list of point-index arrays."""
    c = np.floor(xy / cfg.cell).astype(np.int64)
    key = (c[:, 0] + 50_000) * 100_003 + (c[:, 1] + 50_000)
    cells, inv = np.unique(key, return_inverse=True)
    n = len(cells)
    cx, cy = cells // 100_003 - 50_000, cells % 100_003 - 50_000
    far = np.hypot(cx, cy) * cfg.cell > cfg.far_gap_range
    ei, ej = [], []
    for dx in range(-2, 3):
        for dy in range(-2, 3):
            if (dx, dy) <= (0, 0):
                continue
            wide = max(abs(dx), abs(dy)) == 2
            src = np.flatnonzero(far if wide else np.ones(n, bool))
            nk = (cx[src] + dx + 50_000) * 100_003 + (cy[src] + dy + 50_000)
            pos = np.minimum(np.searchsorted(cells, nk), n - 1)
            hit = cells[pos] == nk
            ei.append(src[hit]); ej.append(pos[hit])
    ei, ej = (np.concatenate(ei), np.concatenate(ej)) if ei else (np.empty(0, int), np.empty(0, int))
    if _cc is not None:
        _, lab = _cc(coo_matrix((np.ones(len(ei)), (ei, ej)), shape=(n, n)), directed=False)
    else:
        lab = _components(n, ei, ej)
    point_lab = lab[inv]
    order = np.argsort(point_lab, kind="stable")
    bounds = np.flatnonzero(np.diff(point_lab[order])) + 1
    return np.split(order, bounds)


def _components(n, ei, ej):
    parent = list(range(n))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for a, b in zip(ei.tolist(), ej.tolist()):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[max(ra, rb)] = min(ra, rb)
    return np.array([find(i) for i in range(n)])


def min_area_rect(xy: np.ndarray):
    """Rectangle for a cluster -> (theta, (u0, u1), (v0, v1)) with axes u = (cos t, sin t), v = (-sin t, cos t).

    The angle maximises 'closeness' (Zhang et al., 2017): how many points lie right on an edge of the bounding
    rectangle. Unlike the smallest-area rectangle it is not tilted by a few stray points when only one face (or an L
    with a short second side) is visible, which is the usual case for a LiDAR at car height."""
    best = None
    for th in np.radians(np.arange(0.0, 90.0, 2.0)):
        c, s = math.cos(th), math.sin(th)
        u, v = xy @ [c, s], xy @ [-s, c]
        du = np.minimum(u - u.min(), u.max() - u)
        dv = np.minimum(v - v.min(), v.max() - v)
        score = float((1.0 / np.maximum(np.minimum(du, dv), 0.05)).sum())
        if best is None or score > best[0]:
            best = (score, th, (u.min(), u.max()), (v.min(), v.max()))
    return best[1], best[2], best[3]


# ---------------------------------------------------------------------------------------------- per cluster


def _vehicle_subtype(e_long: float, h: float) -> str:
    if e_long >= 9.0 and h > 2.4:
        return "bus"
    if e_long >= 5.8 or h > 2.5:
        return "truck" if h > 2.3 or e_long >= 7.0 else "van"
    if h >= 1.65:
        return "suv"
    return "car"


def classify(e_long: float, e_short: float, h: float, keep_unknown=True):
    """Class from the visible footprint (longest, shortest side) and height. None = not an object worth showing."""
    if h < 0.5:
        return None
    if e_long < 0.7 and h < 1.0:
        return "cone"
    if e_long < 1.2 and e_short < 1.0 and 0.9 <= h <= 2.2:
        return "pedestrian"
    if 1.2 <= e_long < 1.5 and e_short < 0.9 and 0.9 <= h <= 2.1:
        return "bicycle"  # from 1.5 m up it is as wide as a car's rear face: cyclists seen side-on usually read as cars
    if h >= 0.8 and e_long >= 1.3 and e_short <= 3.2:
        return _vehicle_subtype(e_long, h)
    return "unknown" if keep_unknown and e_long <= 6.0 else None


def vehicle_veto(cls: str, e_long: float, h: float, h_min: float, clipped: bool, cfg: LidarCfg, r_near: float = 0.0):
    """Why a vehicle-shaped cluster is not a road vehicle (a short reason), or None. h / h_min = highest / lowest point
    above the local ground; clipped = the cluster continues above max_height; r_near = distance of its nearest point from
    the sensor (the lowest beam only reaches the ground beyond sensor_z / tan(7 deg), so a high mount sees no wheels up close)."""
    if h >= cfg.veto_tall or clipped:
        return "tall"
    if h_min >= max(cfg.veto_floating, cfg.sensor_z - r_near * 0.1228 + 0.3):
        return "floating"
    if cls in ("car", "suv", "van") and h < cfg.veto_low_carlike and r_near <= cfg.veto_low_range:
        return "low"
    if cls in ("van", "truck", "bus"):
        if e_long < cfg.veto_min_visible:
            return "stub"
        if h < dict(cfg.veto_min_height)[cls]:
            return "short"
    return None


def eigen_features(p3: np.ndarray):
    """(linearity, scattering) of a 3D point set from the eigenvalues of its covariance (Weinmann et al. 2014):
    s1 >= s2 >= s3 are the square roots of the eigenvalues; linearity = (s1 - s2) / s1, scattering = s3 / s1."""
    c = p3 - p3.mean(0)
    w = np.sqrt(np.maximum(np.linalg.eigvalsh(c.T @ c / len(p3))[::-1], 1e-12))
    return float((w[0] - w[1]) / w[0]), float(w[2] / w[0])


def _densest_window(a: np.ndarray, d: float) -> float:
    """Centre of the 2d-wide window that holds the most values of a (1-D)."""
    s = np.sort(a)
    c = np.searchsorted(s, s + 2.0 * d, "right") - np.arange(len(s))
    return float(s[int(c.argmax())] + d)


def rect_planarity(xy: np.ndarray, th: float, d: float = 0.10) -> float:
    """Fraction of a cluster's bird's-eye points within d of one of TWO lines parallel to its footprint rectangle's axes (angle th,
    from min_area_rect), each line where the points are densest. One flat face is one line, a corner two lines; foliage is neither.
    At most 400 points are used (deterministic stride)."""
    xy = np.asarray(xy, dtype=np.float64)
    if len(xy) > 400:
        xy = xy[np.linspace(0, len(xy) - 1, 400).astype(np.int64)]
    c, s = math.cos(th), math.sin(th)
    u, v = xy[:, 0] * c + xy[:, 1] * s, xy[:, 1] * c - xy[:, 0] * s
    cu, cv = _densest_window(u, d), _densest_window(v, d)
    return float(((np.abs(u - cu) <= d) | (np.abs(v - cv) <= d)).mean())


def cluster_kind(p3: np.ndarray, rel: np.ndarray, e_long: float, e_short: float, clipped: bool, cfg: LidarCfg, th: float | None = None):
    """Name a cluster that is not a vehicle, person or cone -> 'tree' | 'bush' | 'pole' | 'structure' | 'bench' | None
    (None = cannot tell). p3: the cluster's ego-frame points, rel: their heights above the local ground."""
    n = len(p3)
    if n < cfg.kind_min_points:
        return None
    hmin, hmax = float(rel.min()), float(rel.max())
    lin, sca = eigen_features(p3)
    pe, ph, phmin, plin = cfg.kind_pole
    if e_long <= pe and hmax >= ph and hmin <= phmin and lin >= plin:
        return "pole"
    lifted = hmin >= cfg.kind_lifted
    foliage = sca >= cfg.kind_foliage[0 if n < cfg.kind_split else 1]
    if foliage and th is not None:   # a solid seen at a corner scatters like foliage, but its points lie on one or two flat faces
        pd, pthr, pn = cfg.kind_planar
        if n >= pn and rect_planarity(p3[:, :2], th, pd) >= pthr:
            foliage = False
    if hmax < cfg.kind_low and not lifted:
        if cfg.kind_bench and hmax >= 0.35 and 1.2 <= e_long <= 2.5 and e_short <= 0.6 and not foliage:
            return "bench"
        return None
    if foliage:
        return "tree" if (hmax >= cfg.kind_tree_h or lifted or clipped) else "bush"
    return "structure"


def _evidence_veto(cls, p3, rel, th, e_long, cfg, stats, range_m=0.0):
    """Reason why the 3-D points of a vehicle-shaped cluster do not earn the label (vehicle_evidence.assess), or None. A failure inside the
    evidence code never stops detection: the label is then kept as the footprint rules gave it, and the error is counted."""
    if p3 is None or rel is None or len(p3) < 3:
        return None
    try:
        score, why = vehicle_evidence.assess(cls, p3, rel, th, e_long, cfg.evidence_cfg, range_m)
    except Exception as e:   # never stop the node because of an evidence rule
        vehicle_evidence.note_error(e)
        if stats is not None:
            stats["evidence_error"] = stats.get("evidence_error", 0) + 1
        return None
    if score < cfg.evidence_cfg.reject:
        return None
    return "+".join(why) or "score"


def describe(pts_xy: np.ndarray, h: float, cfg: LidarCfg, h_min: float = 0.0, clipped: bool = False, n_points: int = 10**9,
             stats: dict | None = None, p3: np.ndarray | None = None, rel: np.ndarray | None = None, info: dict | None = None):
    th, (u0, u1), (v0, v1) = min_area_rect(pts_xy)
    eu, ev = u1 - u0, v1 - v0
    long_is_u = eu >= ev
    e_long, e_short = max(eu, ev), min(eu, ev)
    if info is not None:   # for alt_view(): the footprint rectangle of the cluster as seen
        info.update(th=th, e_long=e_long, e_short=e_short)
    a_long = th if long_is_u else th + math.pi / 2  # angle of the longest visible side
    if h < 0.5:
        return None
    cls = classify(e_long, e_short, h, True)    # None here = an 'unknown' longer than 6 m
    if cfg.veto and cls in VEHICLES:
        r_near = float(np.sqrt(((pts_xy - np.asarray(cfg.origin)) ** 2).sum(1).min()))
        why = vehicle_veto(cls, e_long, h, h_min, clipped, cfg, r_near)
        if why:
            if stats is not None:
                stats["veto_" + why] = stats.get("veto_" + why, 0) + 1
            cls = "unknown" if e_long <= 6.0 else None
    if cfg.evidence and cls in VEHICLES:
        rng = float(np.hypot(*(pts_xy.mean(0) - np.asarray(cfg.origin))))
        why = _evidence_veto(cls, p3, rel, th, e_long, cfg, stats, rng)
        if why:
            if stats is not None:
                stats["evidence_" + why] = stats.get("evidence_" + why, 0) + 1
            cls = "unknown" if e_long <= 6.0 else None
    if cls in (None, "unknown"):   # nothing claimed it: what kind of thing is it?
        kind = cluster_kind(p3, rel, e_long, e_short, clipped, cfg, th) if cfg.kinds and p3 is not None else None
        if kind is not None:
            if stats is not None:
                stats["kind_" + kind] = stats.get("kind_" + kind, 0) + 1
            cls = kind
        elif cls is None or not cfg.keep_unknown:
            return None

    # heading (mod pi). A long visible side is a car's flank or a full box, so it is the heading. A short side is the
    # rear/front face (or an L whose second side is only partly visible): the heading is then ambiguous between the two
    # rectangle axes, and traffic is far more often parallel to us than perpendicular.
    if cls in VEHICLES and e_long < 3.0:
        a = a_long if abs(math.cos(a_long)) >= abs(math.sin(a_long)) else a_long + math.pi / 2
        if e_short < 1.2:  # a thin line: its normal is the heading
            a = a_long + math.pi / 2
    else:
        a = a_long
    a %= math.pi

    ux, uy = math.cos(a), math.sin(a)
    pu, pv = pts_xy @ [ux, uy], pts_xy @ [-uy, ux]
    lo_u, hi_u, lo_v, hi_v = pu.min(), pu.max(), pv.min(), pv.max()
    # grow partly seen boxes towards the side the sensor cannot see (van/truck/bus only with enough points to trust the stub)
    if cls in VEHICLES and (n_points >= cfg.grow_min_points or cls in ("car", "suv")):
        nl, nw, _ = NOMINAL[cls]
        so, sv = cfg.origin[0] * ux + cfg.origin[1] * uy, -cfg.origin[0] * uy + cfg.origin[1] * ux
        lo_u, hi_u = _grow(lo_u, hi_u, nl, so)
        lo_v, hi_v = _grow(lo_v, hi_v, nw, sv)
    cu, cv = (lo_u + hi_u) / 2, (lo_v + hi_v) / 2
    return cls, cu * ux - cv * uy, cu * uy + cv * ux, a, hi_u - lo_u, hi_v - lo_v


def _grow(lo: float, hi: float, nominal: float, sensor: float):
    if hi - lo >= nominal:
        return lo, hi
    if sensor <= lo:
        return lo, lo + nominal
    if sensor >= hi:
        return hi - nominal, hi
    mid = (lo + hi) / 2
    return mid - nominal / 2, mid + nominal / 2


def alt_view(pts: np.ndarray, p3: np.ndarray, rel: np.ndarray, th: float, e_long: float, e_short: float, clipped: bool, cfg: LidarCfg):
    """What a vehicle-class cluster is when it is NOT (yet) a vehicle: the best honest thing the same points say, for the tracker to show while the
    vehicle claim is not earned (bridge_core.Tracker, Det.aux['alt']). -> (class, cx, cy, heading, l, w) or None (not worth showing: no kind, longer
    than 6 m, or smaller than a useful object). The box is the VISIBLE extent (the vehicle box is completed to the nominal size, which is a claim),
    its heading the longest visible side, its class what cluster_kind names it (tree / bush / structure / pole) or 'unknown'."""
    kind = cluster_kind(p3, rel, e_long, e_short, clipped, cfg, th) if cfg.kinds and p3 is not None else None
    if kind is None:
        if e_long > 6.0 or not cfg.keep_unknown:
            return None
        kind = "unknown"
    a = th if np.ptp(pts @ [math.cos(th), math.sin(th)]) >= np.ptp(pts @ [-math.sin(th), math.cos(th)]) else th + math.pi / 2
    a %= math.pi
    ux, uy = math.cos(a), math.sin(a)
    pu, pv = pts @ [ux, uy], pts @ [-uy, ux]
    l, w = float(np.ptp(pu)), float(np.ptp(pv))
    if max(l, w) < cfg.alt_min_size:
        return None
    cu, cv = (float(pu.min()) + float(pu.max())) / 2, (float(pv.min()) + float(pv.max())) / 2
    return kind, cu * ux - cv * uy, cu * uy + cv * ux, a, l, w


def vehicle_aux(pts: np.ndarray, p3: np.ndarray, rel: np.ndarray, box: tuple, others: np.ndarray, cfg: LidarCfg) -> dict:
    """Observations of one vehicle-class cluster that the completed box no longer shows (the box of a car / suv is always grown to its nominal
    size, so its l / w say nothing about what was really seen). pts: the cluster's bird's-eye points, p3 / rel: its 3D points and heights, box:
    (cx, cy, heading, l, w) as published, others: bird's-eye points of every OTHER cluster of this frame. Returns
      vl, vw   visible extents along / across the box heading (m, before completion)       n      points in the cluster
      planar   share of points on two flat lines parallel to the box axes (rect_planarity)   sca    scattering sqrt(l3/l1) of the 3D points (foliage-like when high)
      gap      distance (m, capped at 3) from the box to the 3rd nearest point of any other cluster: a clear gap around it, small = it touches something
      edge     1 when the cluster reaches the range limit (it may be cut there)             hmin   lowest point above the local ground (m)
    Measured on the two recordings and the simulator only (docs/02-bridge-lidar.md), never on a real vehicle."""
    cx, cy, a, l, w = box
    ux, uy = math.cos(a), math.sin(a)
    pu, pv = pts[:, 0] * ux + pts[:, 1] * uy, pts[:, 1] * ux - pts[:, 0] * uy
    vl, vw = float(np.ptp(pu)), float(np.ptp(pv))
    gap = 3.0
    if len(others):
        r = math.hypot(l, w) / 2 + 3.0
        near = others[(np.abs(others[:, 0] - cx) <= r) & (np.abs(others[:, 1] - cy) <= r)]
        if len(near) >= 3:
            ou, ov = (near[:, 0] - cx) * ux + (near[:, 1] - cy) * uy, (near[:, 1] - cy) * ux - (near[:, 0] - cx) * uy
            dist = np.hypot(np.maximum(np.abs(ou) - l / 2, 0.0), np.maximum(np.abs(ov) - w / 2, 0.0))
            gap = float(min(3.0, np.partition(dist, 2)[2]))
    rng = float(np.hypot(pts[:, 0] - cfg.origin[0], pts[:, 1] - cfg.origin[1]).max())
    return {"vl": round(max(vl, vw), 2), "vw": round(min(vl, vw), 2), "n": int(len(pts)), "planar": round(rect_planarity(pts, a), 3),
            "sca": round(eigen_features(p3)[1], 3), "gap": round(gap, 2), "edge": int(rng >= cfg.max_range - 1.0), "hmin": round(float(rel.min()), 2)}


# ---------------------------------------------------------------------------------------------- entry point


def detect(p_ego: np.ndarray, cfg: LidarCfg | None = None, stats: dict | None = None) -> list[Det]:
    """stats (optional dict) is filled with counters: clusters, veto_<reason>, evidence_<reason>, kind_<name>."""
    cfg = cfg or LidarCfg()
    p = np.asarray(p_ego, dtype=np.float64)
    p = p[np.isfinite(p).all(axis=1) & (np.hypot(p[:, 0], p[:, 1]) < cfg.max_range)]
    if len(p) < cfg.min_points:
        return []
    obstacle, rel = split_ground(p, cfg)
    high = p[(p[:, 2] >= cfg.max_height) & (rel > cfg.min_height), :2]   # returns above the scan window: walls, trees
    p, rel = p[obstacle], rel[obstacle]
    if len(p) < cfg.min_points:
        return []
    out = []
    clusters = [c for c in cluster_bev(p[:, :2], cfg) if len(c) >= cfg.min_points]
    owner = None
    if cfg.aux:   # which cluster each point belongs to (the clusters the loop below looks at; stray points do not count as a neighbour)
        owner = np.full(len(p), -1, np.int64)
        for k, c in enumerate(clusters):
            owner[c] = k
    for k, idx in enumerate(clusters):
        pts = p[idx, :2]
        if max(np.ptp(pts[:, 0]), np.ptp(pts[:, 1])) > cfg.max_extent:
            continue
        clipped = False
        if len(high) >= cfg.veto_clip_points:
            m = 0.4
            near = ((high[:, 0] >= pts[:, 0].min() - m) & (high[:, 0] <= pts[:, 0].max() + m) &
                    (high[:, 1] >= pts[:, 1].min() - m) & (high[:, 1] <= pts[:, 1].max() + m))
            clipped = int(near.sum()) >= cfg.veto_clip_points and float(rel[idx].max()) >= cfg.veto_clip_min_h
        if stats is not None:
            stats["clusters"] = stats.get("clusters", 0) + 1
        info = {} if owner is not None else None
        res = describe(pts, float(rel[idx].max()), cfg, float(rel[idx].min()), clipped, len(idx), stats, p[idx], rel[idx], info)
        if res is None:
            continue
        cls, cx, cy, a, l, w = res
        aux = None
        if owner is not None and cls in VEHICLES:
            try:
                aux = vehicle_aux(pts, p[idx], rel[idx], (cx, cy, a, l, w), p[(owner >= 0) & (owner != k), :2], cfg)
                aux["alt"] = alt_view(pts, p[idx], rel[idx], info["th"], info["e_long"], info["e_short"], clipped, cfg) if cfg.alt else None
            except Exception:   # evidence is a bonus: a failure here must not lose the detection
                aux = None
        out.append(Det(-1, cls, float(cx), float(cy), float(a), float(l), float(w), float(rel[idx].max()),
                       min(1.0, len(idx) / 30), None, noisy=True, aux=aux, npts=len(idx), lo=float(rel[idx].min())))
    return out
