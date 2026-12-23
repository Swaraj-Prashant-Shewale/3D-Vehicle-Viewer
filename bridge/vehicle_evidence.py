"""Evidence for a vehicle label, from the points of ONE LiDAR frame (numpy only).

    lidar_objects.describe() has a cluster whose footprint and height say car / suv / van / truck / bus and that passed vehicle_veto().
    assess() looks at the cluster's 3-D points and returns a score of signs AGAINST a road vehicle. A score of reject (default 1.0) or more
    means the label is not earned: the cluster is demoted exactly like a vetoed one ('unknown', or dropped when longer than 6 m, then named
    by cluster_kind: tree / bush / structure ...).

Why this exists. On the two campus recordings (no vehicles in them) the detector still published car / suv / van / truck / bus boxes, about 1.3
per message, after the veto. They are foliage, wall stubs, hedge and curb pieces and pole + planter combinations whose footprint and height happen
to fit a vehicle. The veto checks ONE number each (height, lowest point, footprint); this module asks for the 3-D shape.

The signs (each is a rule with a number, no learned model; all thresholds are in EvidenceCfg; every sign is worth 1.0 = rejects alone):

  few        fewer than 12 points (within 24 m of the sensor: farther out every cluster is sparse and nothing is judged by the count): a cluster
             that small cannot show a body. Simulated vehicles within 25 m have fewer in 1.5 - 2.5 % of the frames, the false alarms that remain after
             the other signs in 20 %. Judged per frame: a vehicle is labelled in the frames in which it has more points, and the tracker's class
             vote does the rest.
  narrow     a truck or bus (the footprint rules call anything over 2.5 m high and 1.3 m long a truck) whose visible footprint is under 2.3 m
             long: neither its 2.5 m wide rear face nor a flank. A column, a post with a sign, the edge of a wall.
  tall       a 'car' or 'suv' (footprint under 5.8 m, height 1.65 m or more) whose BODY is 1.9 m or higher (90th percentile of the heights of its
             points, not the highest point, so that a lamp post touching a parked car does not count): a real SUV is at most about 2.1 m; a thing
             of that height and 3 - 5 m length is a hedge end, a doorway, a kiosk, or (rarely) a van the footprint rules read as an SUV.
  slab       a van, truck or bus is slab-sided: its visible faces are flat. Fewer than 60 % of its points within 0.10 m of the two face lines
             (rect_planarity) = not one.  Needs >= min_points (20) points.
  foliage    the points scatter in 3-D (sqrt(l3/l1) >= 0.40, Weinmann et al. eigenvalue feature) and do NOT lie on one or two flat vertical
             faces (rect_planarity < 0.70): a crown, a bush, a trunk with leaves. cluster_kind() uses 0.14 / 0.22 for its own foliage call; the
             vehicle rule is stricter on purpose, because a real car is curved and scatters a little (Kenney sedan / suv model, ray cast: 0.07 -
             0.31 at the 90th percentile).  Needs >= min_points points.

What is measured and what is not. The signs were chosen by comparing (a) the 6500 vehicle-class clusters the detector produced in all nine 56 s
windows of the two recordings (all of them false alarms by premise) with (b) ray-cast simulated vehicles (boxes at the nominal sizes and the real
Kenney sedan / suv / van models, 6 - 25 m, several headings, the default and a high mount, with and without a wall or a foliage blob in front).
Thresholds of the foliage and slab signs were picked on four of the windows (s2_000, s2_112, s2_224, s2_336) and checked on the other five
(foliage kills 21.6 / 19.9 % of the remaining false clusters, slab 39.0 / 37.1 %, calibration / test windows). The simulator world is empty, flat,
noise is Gaussian, vehicles are boxes or smooth low-poly models and there is no truck or bus model: slab-sided flat faces are what the simulator gives
every truck for free. What a REAL vehicle looks like in this sensor is NOT measured: no real vehicle was ever seen. Known costs: a truck or bus with
ladders, wheel wells and lamps may fall under the slab limit (0.60); a van 1.9 m or more high whose footprint is short is read as an 'suv' by
the footprint rules and then rejected by 'tall'; a vehicle seen with fewer than 12 points within 24 m loses its label in that frame.

Tried and dropped (so that nobody repeats it blind):
  * 'embedded': a vehicle-sized cluster with 10 - 15 or more points of something taller than a car (>= 2 m) within 2 m of it. It removed 12 - 18 more
    points of false alarms per 100 (recordings) but also removed the parked cars of tests/drive_sim.py's street (cars 1.85 m in front of a 2.6 m wall)
    in every frame in which they had under 25 points, and made track ids churn. A 1 m radius left only 1 - 3 points of gain.
  * 'continues': neighbours on the cluster's own face line beyond its ends (a wall seen through gaps): about 4 points of gain, same street-canyon problem.
  * features that separated the recordings from the simulator but are sensor artefacts, not object properties (the simulator samples uniformly, the
    real MID-360 in rows): point count per size, share of occupied 0.25 m height bins, top-edge roughness. A roof is not visible from a 0.6 m mount.

Credits (the methods; the code is written from the descriptions, nothing copied):
  * Eigenvalue shape features (linearity, scattering): M. Weinmann, B. Jutzi, C. Mallet, "Semantic 3D scene interpretation: a framework combining
    optimal neighborhood size selection with relevant features", ISPRS Annals II-3 (2014) 181-188 (also: Weinmann, Jutzi, Hinz, Mallet, ISPRS Journal of
    Photogrammetry and Remote Sensing 105 (2015) 286-304). Citation as used in lidar_objects.py; not re-verified in this session.
  * The line-share test (rect_planarity) uses the footprint rectangle of lidar_objects.min_area_rect, which follows X. Zhang, W. Xu, C. Dong, J. M. Dolan,
    "Efficient L-shape fitting for vehicle detection using laser scanners", IEEE IV 2017 (see lidar_objects.py).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

errors = 0            # how many times assess() raised (lidar_objects counts it here and keeps the footprint label); the node logs a change
last_error = ""


def note_error(exc: BaseException) -> None:
    global errors, last_error
    errors += 1
    last_error = repr(exc)[:200]


@dataclass
class EvidenceCfg:
    min_points: int = 20               # the foliage and slab signs need at least this many points
    few_points: int = 12               # fewer points than this: not enough to show a vehicle ...
    few_range: float = 24.0            # ... within this range of the sensor (beyond it every cluster is sparse)
    truck_min_visible: float = 2.3     # m: a truck / bus shows at least its 2.5 m wide face (the veto's own stub limit is 2.0)
    suv_max_height: float = 1.9        # car / suv whose body (90th percentile of the heights of the points) is this high are not road vehicles
    slab_planar: float = 0.60          # van / truck / bus: at least this share of points on the two face lines
    foliage: tuple = (0.40, 0.70)      # scattering at or above this AND planarity below that = foliage
    plane_d: float = 0.10              # m, line distance of the planarity test (the same number cluster_kind uses)
    w_few: float = 1.0                 # weight of every sign; a sum of reject or more drops the vehicle label
    w_narrow: float = 1.0
    w_tall: float = 1.0
    w_slab: float = 1.0
    w_foliage: float = 1.0
    reject: float = 1.0                # score at or above this: the vehicle label is not earned


def assess(cls: str, p3: np.ndarray, rel: np.ndarray, th: float, e_long: float, cfg: EvidenceCfg | None = None, range_m: float = 0.0):
    """-> (score, reasons): sum of the signs against a road vehicle and their names (a subset of few, narrow, tall, slab, foliage).
    p3 / rel: the cluster's ego-frame points and heights above the local ground; th: angle of its footprint rectangle (min_area_rect);
    e_long: longest side of the footprint; range_m: distance of the cluster from the sensor."""
    cfg = cfg or EvidenceCfg()
    from lidar_objects import eigen_features, rect_planarity     # lazy: lidar_objects imports this module
    score, why = 0.0, []
    n = len(p3)
    if n < cfg.few_points and range_m <= cfg.few_range:
        score += cfg.w_few
        why.append("few")
    if cls in ("truck", "bus") and e_long < cfg.truck_min_visible:
        score += cfg.w_narrow
        why.append("narrow")
    if cls in ("car", "suv") and float(np.percentile(rel, 90)) >= cfg.suv_max_height:
        score += cfg.w_tall
        why.append("tall")
    if n >= cfg.min_points:
        planar = rect_planarity(p3[:, :2], th, cfg.plane_d)
        if cls in ("van", "truck", "bus") and planar < cfg.slab_planar:
            score += cfg.w_slab
            why.append("slab")
        elif eigen_features(p3)[1] >= cfg.foliage[0] and planar < cfg.foliage[1]:
            score += cfg.w_foliage
            why.append("foliage")
    return score, why
