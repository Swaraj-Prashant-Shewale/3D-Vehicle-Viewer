"""Building / facade outlines from LiDAR wall segments (numpy only, no I/O, deterministic).

    sm = StructureMap()
    sm.update(points_ego_xyz, dx, dy, dyaw, dt, dets)     # once per cloud frame (about 10 Hz); (dx, dy, dyaw, dt) = ego motion since the previous frame
    msg["structures"] = sm.structures()                    # the optional "structures" field of the world-state message
    keep = [d for d in dets if not sm.suppresses(d)]       # drop detections that are only a piece of a published outline

WHAT IT DOES
  The viewer used to get one separate 'structure' box per LiDAR cluster, so a building showed up as several boxes that popped and changed
  size with every view. This layer works from line geometry collected over time instead of single frames:

  1. WALL EVIDENCE.  In every frame the points above the local ground (lowest return per 2 m cell, +-0.3 m around z = 0 as in
     lidar_objects.split_ground) are counted into a ground-fixed 0.25 m grid, in four height bands (1-2, 2-3, 3-4.5 and 4.5 m and up above
     the ground), plus the sum of the in-cell offsets (so a cell keeps a sub-cell position) and the highest return. The grid lives in a frame
     fixed to the ground (the ego motion is integrated from (dx, dy, dyaw), so nothing is resampled and nothing blurs); the window follows the
     car in whole cells. It is sized from max_range (max_range + 4 m on every side of the car at all times, and 20 m of driving between two
     re-centrings: 128 m x 128 m at the default 40 m, 11.5 MB; 30 MB at 80 m), so what is within max_range is never cut by its edge. Counts decay
     with a time constant of 40 s. A cell that is seen as open ground (ground
     returns and nothing above 0.4 m, several times) loses its wall evidence and counts as FREE for the checks below. People never count
     (< 1 m up); points inside the boxes of people, bicycles, cones and vehicles found by the detector this frame are ignored too, with
     a margin of 0.3 m (a bus is not a wall), unless the box lies on an outline. While the car turns faster than 0.45 rad/s the frames are not
     added, and after a fast turn of 0.5 rad or more everything seen before it is dropped and rebuilt (the old picture is rotated by the
     odometry's timing errors against the new one; this costs about a second of outline after every sharp turn).
  2. LINE SEGMENTS, SPREAD OVER FRAMES.  Every `fit_every` frames (8; `fit_first` while nothing is shown) a fit starts as a generator and
     runs one stage per frame, so that no frame pays for the whole fit (measured: see COST): (a) the cells whose column reaches up without a
     gap (the 1-2 m band, or the 2-3 m band when a bush hides it, up to the band that holds `min_top`, 3.4 m by default, and the highest
     return above `min_top`: not a hedge, a fence or a bare canopy; a lower `min_top` lets lower walls count, down to 2 m); (b) those that look like a LINE (structure tensor over 7 x 7 cells by cumulative sums: one dominant direction; trees,
     foliage and masses are thick and drop out); (c) a sequential oriented Hough transform (2 degree x 0.25 m accumulator, a few peaks per
     frame). Each peak is grown and refitted by total least squares and split into runs at gaps; a run must be long enough (3.5 m), densely
     occupied along its length, tall and not lie over FREE cells (`seg_free`). Parallel overlapping segments (the layers of one facade) are
     merged by one refit over their cells (24 segments per frame). The tracker, the fuse and the chain build (3, 4) are loops over all tracked
     segments: they run in one frame while at most `split_segs` (24) are tracked, the chain build one frame later when there are more.
  3. SEGMENT TRACKER (the hysteresis).  Fit results are matched to tracked segments (angle, sideways offset, overlap). A segment is shown
     after `confirm` fits (`confirm_short` if short). Its line only moves when the new line is more than `hold` (0.10 m) away at one end
     (then `line_gain` of the way); its ends GROW at once when the evidence reaches further and SHRINK only after `shrink_fits` fits in a
     row that fall short by `shrink_db`, by at most `shrink_step` per fit, so a wall does not breathe. A segment missed for more than
     `coast` fits is dropped. Tracked pieces of one wall (parallel and overlapping, or collinear and touching) are fused into the older one.
     Tracked segments are cut to a circle of `window` (1.5) x max_range around the car and at most `max_segs` (96) are kept, the nearest to the
     car: a wall that runs on behind a fast car does not grow a tail (the end used to retreat 2 m per fit only, 2.5 m/s, and the viewer drops
     a structure that has a vertex beyond 1000 m); at the cap the farthest segments are dropped and found again when the car comes near (the
     evidence stays in the grid), so a very built-up area is outlined near the car first.
  4. CHAINS.  Segment ends are linked when they touch: collinear ends (gap up to `gap`, 2 m), right-angle / oblique corners (the lines'
     intersection at most 1.5 m beyond both ends), and small steps (a recessed bay: parallel segments up to 3.3 m apart that do not
     overlap). Links are made greedily, cheapest first, one per segment end; a link that exists is kept under looser limits (`relax`), and a
     link across FREE ground is not made. A chain is an open polyline = the visible facade, because a LiDAR sees only the side that faces it.
     A chain whose links go all the way round is a closed ring (counter-clockwise) only when it is a footprint seen from OUTSIDE: every
     segment must have been seen (cells hit within 0.3 s, from at least 1.5 m away) from the side that is outside of the ring, and the car, now
     or in the last 120 s, must never have been inside it. Walls round the car (a courtyard, a car park) stay an open polyline, cut at the cycle's
     dearest link: the viewer draws a roof on a ring. A footprint is NEVER closed from an L or a U. A young (< 20 s), short (< 15 m) segment that sticks out toward the car from a longer one by a
     step of 0.5 m or more is held back (a parked truck, a bus, a kiosk against a wall), unless it stays.
  5. IDS.  A chain keeps the id of the segments it is made of (the old chain that holds most of its length), so a chain that closes into a
     ring or two chains that join keep an id; others get a new id. Ids are never reused.

  suppresses(det): a detection of class structure / wall / unknown / pole / tree / bush whose centre is within `suppress_dist` of a published
  outline is a piece of that building; a vehicle-class box whose centre is inside the wall band (`suppress_vehicle_dist`) is a mislabelled piece too.
  People, bicycles and cones are never suppressed. The removal is SILENT (no log line, no counter): a vehicle-class box within `suppress_vehicle_dist` (0.6 m)
  of an outline, or a tree / bush box within `suppress_tree_dist` (0.7 m), simply does not reach the tracker, so a car parked against a wall can vanish as a
  box. The bridge applies the same test to a tree crown of crowns.py and to the visible-extent box of a vehicle that has not earned its class yet.
  structures.suppress: false (bridge_params.yaml) keeps the boxes as well as the outlines.

PUBLISHED: the part of every outline that lies within `window` x max_range (60 m) of the car, cut at the circle (edges, not only vertices: a
  long wall that passes close with both ends far away is kept). Where a line leaves the circle and comes back only the piece nearest to the
  car is sent; a ring that is cut becomes an open line.

HONEST LIMITS: single-sided; a tall box that stays against a building for more than about 20 s is drawn as part of it (a parked bus is
  held back only while it is young); walls lower than `min_top` (3.4 m by default: hedges, fences, low walls, a one-storey building) are not outlined (the bridge accepts
  2.0 to 5.5; walls of 2.5 m with a lower min_top were NOT run against the recordings' reference, which has no walls below 2.6 m);
  the cloud is cut at ego z = 6 m (bridge_core.to_ego keeps z < 6; the ego frame's origin is on the GROUND, so 6 m above the ground, not above the sensor), so `h` is a lower bound for tall buildings; rows of trees near a wall and deep colonnades can
  still give lines that are not a facade (the free-space and line-shape tests reduce them, they do not remove them); the odometry's own
  errors are not corrected, so a facade seen again after a long way drifts as the odometry does. Nothing was run on the vehicle, the Jetson
  or real ROS 2, and no vehicle is in the recordings the figures come from.

COST: the per-frame part (ground level, binning, decay) and one fit stage are numpy calls on a few thousand points. MEASURED on one desktop PC
  (Windows 11, AMD64 family 25, 16 threads, Python 3.12, numpy 2.2.6, other jobs running on it), update() only: on the six recorded
  windows (3467 frames) mean 6.0 ms, median 5.6, p99 12.9, worst frame 16.6 ms. In a dense synthetic city (25 x 25 blocks of 5 m, the cap of
  96 tracked segments reached, 250 frames, the faster of three runs of each frame) median 6 - 8 ms, p99 16, worst frame 17 ms; the version
  before (tracker, fuse, held-back test and chain build in one frame) had a median of 7 ms but frames of 270 - 380 ms there, one with every
  fit (every 8 frames). Re-centring the grid is one copy (2 ms at 40 m, 7 ms at 80 m). NOT measured on the Jetson or any other machine; a
  slower machine scales these numbers.

CREDITS (algorithms reimplemented here, no code copied):
  * Hough transform for lines: P. V. C. Hough, "Method and means for recognizing complex patterns", US patent 3,069,654 (1962); in the
    (theta, rho) form of R. O. Duda and P. E. Hart, "Use of the Hough transformation to detect lines and curves in pictures", Communications
    of the ACM 15(1), 1972, https://doi.org/10.1145/361237.361242
  * line extraction for range data and the comparison of the methods: V. Nguyen, S. Gaechter, A. Martinelli, N. Tomatis, R. Siegwart,
    "A comparison of line extraction algorithms using 2D range data for indoor mobile robotics", Autonomous Robots 23(2), 2007,
    https://doi.org/10.1007/s10514-007-9034-y (the grow-and-refit step and the split at gaps follow the usual line-regression scheme)
  * polyline simplification: D. H. Douglas and T. K. Peucker, "Algorithms for the reduction of the number of points required to represent a
    digitized line or its caricature", Cartographica 10(2), 1973.
  * local ground = lowest point per cell: the same idea as lidar_objects.split_ground of this project.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

STRUCT_VETO_CLASSES = frozenset(("structure", "wall", "unknown", "pole", "tree", "bush"))
VEHICLE_CLASSES = frozenset(("car", "suv", "van", "truck", "bus"))
EXCLUDE_CLASSES = frozenset(("pedestrian", "bicycle", "cone", "car", "suv", "van", "truck", "bus"))


@dataclass
class StructCfg:
    # ---- range and heights (all heights are above the local ground)
    max_range: float = 40.0      # m: evidence farther than this from the car is ignored (the cloud itself stops at lidar.max_range). The grid is sized from it
    min_top: float = 3.4         # m: a wall's columns must be populated without a gap from the 1-2 m band up to this height (the bands end at 2 / 3 / 4.5 / 6.5 m): perimeter walls, fences, hedges and a bare canopy stay out. The bridge accepts 2.0 to 5.5 (a person's returns stay under 2 m; the cloud is cut at 6 m)
    bands: tuple = (1.0, 2.0, 3.0, 4.5)   # m above the local ground: lower edges of the four height bands of the wall evidence. Below 1 m: hedges, benches, curbs. 2 m and up: a person never reaches it
    min_reach: int = -1          # band index the column must reach without a gap (1 = the 2-3 m band, 2 = the 3-4.5 m band); -1 = the lowest band whose upper edge is at least min_top (so min_top really sets the height)
    band_ok: float = 0.5         # decayed count that makes a band of a column "populated"
    ground_cell: float = 2.0     # m: local-ground cell (lowest return, clipped to +-ground_clip around z = 0)
    ground_clip: float = 0.3     # m
    # ---- ground-fixed evidence grid
    cell: float = 0.25           # m
    grid_n: int = 0              # cells per side; 0 = from max_range: (max_range + grid_pad) on each side of the car plus grid_slack of driving before the next re-centre (512 cells = 128 m at max_range 40). The window follows the car in whole cells
    grid_pad: float = 4.0        # m: the grid reaches this far beyond max_range at every moment, so evidence at max_range is never cut by the grid edge
    grid_slack: float = 20.0     # m the car may drive (per side) before the grid is re-centred (a re-centre copies the whole grid once: about 5 ms at max_range 40)
    tau: float = 40.0            # s: time constant of the evidence (a wall is static: it only has to outlive the time it is out of view)
    pos_cap: float = 60.0        # cap of the number of points behind a cell's mean position (older points then fade as new ones come)
    count_cap: float = 40.0      # cap of the decayed counts (so a long stop does not make a cell impossible to contradict)
    free_decay: float = 0.6      # factor applied to a cell's counts when it is seen as free ground (>= free_pts ground returns, nothing above 0.4 m)
    free_pts: int = 4
    free_mem: float = 20.0       # s: time constant of the open-ground count of a cell
    free_min: float = 2.5        # decayed number of open-ground frames that make a cell count as free (and it must hold no wall evidence)
    seg_free: float = 0.35       # a segment with more than this share of its length over free cells is not a wall
    link_free: float = 0.5       # a link across more than this share of free cells is not made
    box_margin: float = 0.3      # m: people / vehicle boxes of this frame are grown by this before their points are ignored
    # ---- evidence cells for the line fit
    min_up: float = 1.5          # decayed count of returns above 2 m that a cell needs (about 2 frames of one return)
    thick_box: int = 3           # shape test window: (2k+1)^2 cells (1.75 m) around a cell ...
    thick_frac: float = 0.80     # ... more than this share of cells occupied = a mass or foliage: removed
    nb_min: int = 4              # ... fewer occupied cells than this = isolated: removed
    line_ratio: float = 0.35     # ... smaller / larger eigenvalue of the cells' spread above this = not a line: removed
    line_spread: float = 0.12    # ... larger eigenvalue (m^2) below this = a dot, not a line: removed
    vote_spread: float = 6.0     # degrees: a cell votes for lines within this of its own direction
    # ---- segments
    fit_every: int = 8           # frames between the starts of two segment fits (a fit is spread over several frames, see peaks_per_stage)
    fit_first: int = 4           # ... while no outline is confirmed yet (a quicker start)
    peaks_per_stage: int = 3     # Hough peaks taken per frame
    hough_step_deg: float = 2.0
    rho_step: float = 0.25       # m
    band: float = 0.45           # m: first inlier band around a Hough peak
    band_fit: float = 0.35       # m: band after the first refit
    gap_split: float = 1.5       # m: a line is cut into runs at gaps larger than this
    min_seg_len: float = 3.5     # m
    min_votes: int = 8           # cells a Hough peak needs
    min_density: float = 3.0     # cells per metre of a run (a wall is a dense line of cells; scattered tree cells are not)
    min_cover: float = 0.40      # share of 0.25 m bins along a run that hold a cell
    max_lines: int = 70
    max_fails: int = 6           # a fit stops after this many Hough peaks in a row that gave no wall
    # ---- chains
    gap: float = 2.0             # m: collinear ends this close are one wall (doors, pilasters, a hole in the evidence)
    merge_deg: float = 10.0      # parallel segments: angle
    merge_off: float = 1.2       # m: lateral offset up to which two parallel overlapping segments are one wall (facade depth)
    merge_overlap: float = 0.2   # share of the shorter one that must overlap along the line ...
    merge_overlap_min: float = 0.4   # ... and at least this many metres
    straight_deg: float = 15.0   # collinear: angle between the segments
    straight_off: float = 0.9    # m: lateral offset of the second end from the first line
    corner_deg: float = 50.0     # corner: angle between the segments at least this (buildings are rectangular; a chamfer under 50 degrees is not chained)
    corner_ext: float = 1.5      # m: the lines' intersection may lie this far beyond a segment's end
    corner_in: float = 0.8       # m: or this far inside the segment
    step_off: float = 3.3        # m: recessed bay / jog: parallel non-overlapping segments up to this far apart are chained with an orthogonal step
    step_gap: float = 1.0        # m: along-line gap of such a step
    min_len: float = 5.0         # m: shorter chains (columns, kiosks, bits of a hedge) are not published
    min_main: float = 4.0        # m: ... and a chain needs one segment at least this long
    ring_min_len: float = 10.0   # m: perimeter of a closed ring
    simplify: float = 0.10       # m: Douglas-Peucker tolerance of the vertices
    # ---- ids and vertices
    confirm: int = 2             # fits that must have found a segment before it is published
    confirm_short: int = 3       # ... for a segment shorter than confirm_short_len
    confirm_short_len: float = 8.0
    coast: int = 2               # fits a segment is kept without evidence
    hold: float = 0.10           # m: a tracked segment's line is kept while both its ends are within this of the new fit's line
    line_gain: float = 0.6       # share of the way a segment's line is pulled to the new fit when it is not kept
    grow_db: float = 0.10        # m: an end that the new fit reaches beyond by more than this grows at once ...
    shrink_db: float = 0.6       # m: ... one that it falls short of by more than this shrinks only after shrink_fits fits in a row, shrink_step each
    shrink_fits: int = 2
    shrink_step: float = 2.0     # m
    match_deg: float = 8.0       # tracking: a new segment is the same wall as a tracked one when within this angle ...
    match_off: float = 0.6       # ... this far sideways (at the middle of the overlap) ...
    match_ov: float = 0.3        # ... and overlapping along the line by this share of the shorter (at least 0.5 m)
    fuse_deg: float = 8.0        # two tracked segments that are parallel within this, overlap and are within fuse_off sideways are one wall
    fuse_off: float = 0.6        # m
    fuse_gap: float = 0.5        # m: ... as are collinear ones (within fuse_lat sideways) that touch or overlap by up to this
    fuse_lat: float = 0.3        # m
    relax: float = 1.35          # an existing link is kept while it satisfies the link limits loosened by this factor
    bump_len: float = 15.0       # m: a segment shorter than this ...
    bump_age: float = 20.0       # s: ... and younger than this ...
    bump_off: float = 0.5        # m: ... that sticks out this far toward the car from a longer one by a step does not bend the outline yet
    split_segs: int = 24         # more tracked segments than this: the chain build runs one frame after the tracker and the fuse (a few segments: all in one frame, as the outline then shows one frame earlier)
    max_segs: int = 96           # tracked segments: when more are tracked, the ones farthest from the car are dropped (the evidence stays in the grid and they come back when the car gets near). Bounds the cost of a frame in built-up areas
    window: float = 1.5          # published outlines (and tracked segments) are cut to a circle of window x max_range around the car (the end of a long wall behind the car goes, whatever the speed)
    trail_s: float = 120.0       # s: ring test: the car's track of this long must not lie inside a ring
    fresh_s: float = 0.3         # s: a cell hit this recently is seen from (about) the car's place now, so the side of the wall it is seen from is known; older evidence says nothing about where the car was
    side_min: float = 1.5        # m: the car must be this far from the line of a wall for the fit to say which side it is seen from (near the line's extension the side flips within a frame)
    fresh_min: int = 5           # cells of a fitted segment that must be fresh, ...
    fresh_len: float = 2.5       # m: ... and they must span this much of its line (the cells at the corner of a neighbouring wall do not), before its fit counts for the side the segment was seen from
    max_structs: int = 64
    max_verts: int = 64
    thickness: float = 0.4       # m: default open-polyline thickness (not sent when equal)
    # ---- detections
    suppress_dist: float = 1.0   # m: a structure-like detection this near an outline is a piece of it
    suppress_edge: float = 0.25  # m: a structure / unknown box whose outline comes this close to an outline is a piece of it
    suppress_tree_dist: float = 0.7
    suppress_vehicle_dist: float = 0.6
    max_turn_rate: float = 0.45  # rad/s: while the car turns faster than this the frames are not added (odometry timing errors smear walls into arcs)
    turn_hold: float = 0.2       # s: a fast turn lasts this long after its last fast frame
    turn_drop: float = 0.5       # rad: after a fast turn of at least this much everything seen before it is dropped (it is rotated against what is seen now)
    max_step: float = 8.0        # m: a frame-to-frame motion larger than this is an odometry jump: reset


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _seg_dist(p, a, b):
    """Distance of points p (n,2) to segments a-b (m,2): -> (n, m)."""
    ab = b - a
    l2 = np.maximum((ab * ab).sum(1), 1e-12)
    t = np.clip(((p[:, None, :] - a[None]) * ab[None]).sum(2) / l2[None], 0.0, 1.0)
    q = a[None] + t[..., None] * ab[None]
    return np.sqrt(((p[:, None, :] - q) ** 2).sum(2))


def _simplify(pts: np.ndarray, eps: float, closed: bool = False) -> np.ndarray:
    """Douglas-Peucker (iterative); a closed ring is cut at its farthest vertex first."""
    n = len(pts)
    if n <= 2:
        return pts
    if closed:
        k = int(np.argmax(((pts - pts[0]) ** 2).sum(1)))
        a = _simplify(pts[:k + 1], eps)
        b = _simplify(np.vstack([pts[k:], pts[:1]]), eps)
        return np.vstack([a[:-1], b[:-1]])
    keep = np.zeros(n, bool)
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        a, b = pts[i], pts[j]
        ab = b - a
        l = float(np.hypot(*ab))
        seg = pts[i + 1:j]
        d = np.hypot(*(seg - a).T) if l < 1e-9 else np.abs(ab[0] * (seg[:, 1] - a[1]) - ab[1] * (seg[:, 0] - a[0])) / l
        k = int(np.argmax(d))
        if d[k] > eps:
            keep[i + 1 + k] = True
            stack.append((i, i + 1 + k))
            stack.append((i + 1 + k, j))
    return pts[keep]


def _length(pts, closed=False):
    q = np.vstack([pts, pts[:1]]) if closed else pts
    return float(np.hypot(*np.diff(q, axis=0).T).sum())


def _area(pts):
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * float((x * np.roll(y, -1) - np.roll(x, -1) * y).sum())


def _in_poly(pts, poly):
    """Which of the points pts (n, 2) lie inside the polygon poly (m, 2) (even-odd rule)."""
    x, y = pts[:, 0:1], pts[:, 1:2]
    x1, y1 = poly[:, 0][None], poly[:, 1][None]
    x2, y2 = np.roll(poly[:, 0], -1)[None], np.roll(poly[:, 1], -1)[None]
    straddle = ((y1 <= y) & (y < y2)) | ((y2 <= y) & (y < y1))
    xc = x1 + (y - y1) * (x2 - x1) / np.where(y2 != y1, y2 - y1, 1.0)
    return ((straddle & (x < xc)).sum(1) % 2) == 1


def _clip_edge(a, b, R):
    """The part of the edge a-b (points relative to the circle's centre) inside the circle of radius R as (t0, t1) along the edge, or None."""
    d = b - a
    A = float(d @ d)
    if A < 1e-12:
        return (0.0, 1.0) if float(a @ a) <= R * R else None
    B = float(a @ d)
    disc = B * B - A * (float(a @ a) - R * R)
    if disc < 0.0:
        return None
    r = math.sqrt(disc)
    t0, t1 = max((-B - r) / A, 0.0), min((-B + r) / A, 1.0)
    return (t0, t1) if t0 < t1 else None


def _clip_poly(e, closed, R):
    """Cut the polyline (or ring) e (n, 2), in a frame centred on the car, to the circle of radius R: edges are cut where they cross the circle
    (a wall that passes close with both ends far away keeps its middle). Only the piece nearest to the car is kept when the line leaves the circle
    and comes back. -> (points, closed); a ring that is cut becomes an open polyline. None when nothing is left."""
    if float(np.hypot(e[:, 0], e[:, 1]).max()) <= R:
        return e, closed
    q = np.vstack([e, e[:1]]) if closed else e
    pieces, cur = [], None
    for i in range(len(q) - 1):
        a, b = q[i], q[i + 1]
        tt = _clip_edge(a, b, R)
        if tt is None:
            cur = None
            continue
        p0, p1 = a + (b - a) * tt[0], a + (b - a) * tt[1]
        if cur is not None and tt[0] == 0.0:
            cur.append(p1)
        else:
            cur = [p0, p1]
            pieces.append(cur)
        if tt[1] < 1.0:
            cur = None
    best, best_d = None, 1e18
    for pc in pieces:
        P = np.array(pc)
        if _length(P) < 0.05:
            continue
        dmin = float(_seg_dist(np.zeros((1, 2)), P[:-1], P[1:]).min())
        if dmin < best_d:
            best, best_d = P, dmin
    return None if best is None else (best, False)


def advance(items, dx, dyaw):
    """Move published structures (ego frame of an older moment) into the ego frame after the car drove dx forward and turned dyaw
    (rad, left +): x_new = R(-dyaw) (x_old - (dx, 0)). Returns new dicts; the input is not changed."""
    c, s = math.cos(dyaw), math.sin(dyaw)
    out = []
    for it in items:
        pts = []
        for x, y in it["pts"]:
            x -= dx
            pts.append([round(c * x + s * y, 2), round(-s * x + c * y, 2)])
        o = dict(it)
        o["pts"] = pts
        out.append(o)
    return out


class StructureMap:
    def __init__(self, cfg: StructCfg | None = None):
        self.cfg = cfg or StructCfg()
        self._next_id = 0                # chain ids and segment ids are never reused, not even after a reset
        self._next_sid = 0
        self.reset()

    # ------------------------------------------------------------------------------------------ state
    def reset(self):
        c = self.cfg
        # grid size: the car is kept `m` cells away from every edge (m = max_range + grid_pad), so what is within max_range is always inside; the grid is
        # re-centred when the car gets closer to an edge than that, `grid_slack` metres after the last centring
        if c.grid_n > 0:
            n, self._m = c.grid_n, c.grid_n // 4
        else:
            self._m = int(math.ceil((c.max_range + c.grid_pad) / c.cell))
            n = 2 * (self._m + int(math.ceil(c.grid_slack / c.cell)))
        self._n = n
        # channels: 0..3 decayed counts of the four height bands, 4 / 5 sum of the x / y offsets inside the cell, 6 time of last update, 7 highest return,
        # 8 number of points behind the offset sums (capped together with them, so sums / count stays the cell's mean position),
        # 9 / 10 decayed number of frames in which the cell was seen as open ground (a ground return in it and nothing above 0.4 m) and the time of the last one
        self.A = np.zeros((11, n, n), np.float32)
        self.i0 = self.j0 = 0
        self.pose = [0.0, 0.0, 0.0]      # ego pose in the ground-fixed frame W: x, y, heading
        self.t = 0.0
        self.frame = 0
        self.started = False
        self.segs: list[dict] = []       # tracked wall segments, in W (see _track)
        self.chains: list[dict] = []     # {"id", "w": (n, 2) vertices in W, "closed", "h"}: what is published
        self._links: set = set()         # end pairs that are linked now (a link, once made, is kept under looser limits)
        self._chain_of: dict = {}        # segment id -> chain id of the last build
        self._job = None                 # the segment fit in progress (a generator, advanced one stage per frame)
        self._since = 0                  # frames since the last fit started
        self._turn_hold = 0.0            # s left of the "turning fast" state
        self._turn_acc = 0.0             # rad turned in the current fast turn
        self._fresh = np.zeros(0, bool)  # (running fit) which of its cells were hit just now
        self._eye = (0.0, 0.0)           # the car's place (W) when the running fit started: the side of a wall that the evidence was seen from
        self._trail: list = []           # (t, x, y) of the car in W, one per metre of driving, the last trail_s seconds (ring test)
        self._mark = np.zeros(n * n, bool)   # scratch: cells that hold an obstacle in the current frame
        self._out = None                 # cached structures() of the current frame
        self._poly = None                # cached arrays for suppresses()
        self._tall = None                # (x, y) in W of the tall columns of the last fit, for wall_distance()

    def _forget(self):
        """Throw away the evidence and everything built from it (after a fast turn); the pose and the ids stay."""
        self.A[:] = 0.0
        self.segs, self.chains, self._links, self._chain_of = [], [], set(), {}
        self._job = None
        self._since = 0
        self._out = self._poly = None
        self._tall = None

    # ------------------------------------------------------------------------------------------ update
    def update(self, p_ego_xyz, dx, dy, dyaw, dt, dets=None):
        c = self.cfg
        if not (math.isfinite(dx) and math.isfinite(dy) and math.isfinite(dyaw)) or math.hypot(dx, dy) > c.max_step or abs(dyaw) > 1.5:
            self.reset()
            dx = dy = dyaw = 0.0
        dt = 0.1 if not (isinstance(dt, (int, float)) and math.isfinite(dt) and 0.0 < dt <= 1.0) else float(dt)
        X, Y, th = self.pose
        cs, sn = math.cos(th), math.sin(th)
        self.pose = [X + cs * dx - sn * dy, Y + sn * dx + cs * dy, _wrap(th + dyaw)]
        self.t += dt
        self.frame += 1
        self._out = self._poly = None
        tr = self._trail
        if not tr or math.hypot(self.pose[0] - tr[-1][1], self.pose[1] - tr[-1][2]) >= 1.0:
            tr.append((self.t, self.pose[0], self.pose[1]))
            while tr[0][0] < self.t - c.trail_s:
                tr.pop(0)
        # a fast turn: its frames are not added (the odometry's timing errors would smear walls into arcs) and, when it is over, everything
        # that was seen before it is dropped (the same errors leave the old picture rotated by a few degrees against the new one)
        if abs(dyaw) > c.max_turn_rate * dt:
            self._turn_hold = c.turn_hold
            self._turn_acc += abs(dyaw)
        elif self._turn_hold > 0.0:
            self._turn_hold -= dt
            if self._turn_hold <= 0.0:
                if self._turn_acc >= c.turn_drop:
                    self._forget()
                self._turn_acc = 0.0
        p = np.asarray(p_ego_xyz, np.float64).reshape(-1, 3)
        r2 = p[:, 0] ** 2 + p[:, 1] ** 2
        p = p[np.isfinite(p).all(axis=1) & (np.nan_to_num(r2, nan=1e9) < c.max_range ** 2) & (np.abs(p[:, 2]) < 50.0)]
        if len(p) >= 20:
            if not self.started:
                self.started = True
                self.i0 = int(math.floor(self.pose[0] / c.cell)) - self._n // 2
                self.j0 = int(math.floor(self.pose[1] / c.cell)) - self._n // 2
            self._recentre()
            if self._turn_hold <= 0.0:
                self._accumulate(p, dets)
        self._advance_fit()

    def _recentre(self):
        c = self.cfg
        n, m = self._n, self._m
        ei = int(math.floor(self.pose[0] / c.cell)) - self.i0
        ej = int(math.floor(self.pose[1] / c.cell)) - self.j0
        if m <= ei < n - m and m <= ej < n - m:
            return
        ni = int(math.floor(self.pose[0] / c.cell)) - n // 2
        nj = int(math.floor(self.pose[1] / c.cell)) - n // 2
        di, dj = ni - self.i0, nj - self.j0
        new = np.zeros_like(self.A)
        # old index (i, j) becomes (i - di, j - dj)
        os_i, os_j = max(di, 0), max(dj, 0)
        ns_i, ns_j = max(-di, 0), max(-dj, 0)
        w, h = n - abs(di), n - abs(dj)
        if w > 0 and h > 0:
            new[:, ns_i:ns_i + w, ns_j:ns_j + h] = self.A[:, os_i:os_i + w, os_j:os_j + h]
        self.A, self.i0, self.j0 = new, ni, nj

    # ------------------------------------------------------------------------------------------ evidence
    def _accumulate(self, p, dets):
        c = self.cfg
        n = self._n
        # ---- local ground (lowest return of a 2 m cell, +-ground_clip) and height above it. The index spans +-max_range (the points are cut there), so
        # no two places share a cell
        gc = c.ground_cell
        gh = int(math.ceil(c.max_range / gc)) + 1
        gi = np.clip(np.floor(p[:, 0] / gc).astype(np.int64) + gh, 0, 2 * gh - 1)
        gj = np.clip(np.floor(p[:, 1] / gc).astype(np.int64) + gh, 0, 2 * gh - 1)
        gk = gi * (2 * gh) + gj
        low = p[:, 2] < c.ground_clip
        minz = np.full(4 * gh * gh, c.ground_clip)
        np.minimum.at(minz, gk[low], p[low, 2])
        rel = p[:, 2] - np.maximum(minz[gk], -c.ground_clip)
        # ---- ground-fixed cell of every point
        X, Y, th = self.pose
        cs, sn = math.cos(th), math.sin(th)
        wx = X + cs * p[:, 0] - sn * p[:, 1]
        wy = Y + sn * p[:, 0] + cs * p[:, 1]
        fx, fy = wx / c.cell, wy / c.cell
        ix, iy = np.floor(fx).astype(np.int64), np.floor(fy).astype(np.int64)
        ci, cj = ix - self.i0, iy - self.j0
        inside = (ci >= 0) & (ci < n) & (cj >= 0) & (cj < n)
        key = np.where(inside, ci * n + cj, -1)
        # ---- wall evidence candidates, minus people / vehicles found by the detector
        cand = (rel >= c.bands[0]) & inside
        if dets and cand.any():
            cand &= ~self._in_boxes(p, dets)
        A = self.A.reshape(11, -1)
        if cand.any():
            kc = key[cand]
            uk, inv = np.unique(kc, return_inverse=True)
            m = len(uk)
            rc = rel[cand]
            band = np.searchsorted(np.asarray(c.bands), rc, side="right") - 1      # 0..3
            G = A[:9, uk].astype(np.float64)                                     # the cells' old channels, (9, m)
            fac = np.exp(-(self.t - G[6]) / c.tau)
            old_up = (G[1] + G[2] + G[3]) * fac
            top = np.zeros(m)
            np.maximum.at(top, inv, rc)
            cnt = np.bincount(band * m + inv, minlength=4 * m).reshape(4, m)
            G[0:4] = np.minimum(G[0:4] * fac + cnt, c.count_cap)
            npos = G[8] * fac + np.bincount(inv, minlength=m)
            sxn = G[4] * fac + np.bincount(inv, weights=(fx[cand] - ix[cand]) * c.cell, minlength=m)
            syn = G[5] * fac + np.bincount(inv, weights=(fy[cand] - iy[cand]) * c.cell, minlength=m)
            sc = np.minimum(1.0, c.pos_cap / npos)
            G[8], G[4], G[5] = npos * sc, sxn * sc, syn * sc
            G[7] = np.maximum(np.where(old_up < 0.2, 0.0, G[7]), top)
            G[6] = self.t
            A[:9, uk] = G
        # ---- free space: ground seen in a cell and nothing above 0.4 m. The cell is counted as open ground, and wall evidence in it that is
        # contradicted by several ground returns is cut (it was a moving thing or was wrong)
        g = (rel < 0.2) & inside
        if g.any():
            ug, cnt = np.unique(key[g], return_counts=True)
            mark = self._mark
            ko = key[(rel >= 0.4) & inside]
            mark[ko] = True
            keep = ~mark[ug]
            mark[ko] = False
            ug, cnt = ug[keep], cnt[keep]
            if len(ug):
                A[9, ug] = np.minimum(A[9, ug] * np.exp(-(self.t - A[10, ug].astype(np.float64)) / c.free_mem) + 1.0, 30.0)
                A[10, ug] = self.t
                cut = ug[(cnt >= c.free_pts) & (A[1, ug] + A[2, ug] + A[3, ug] > 0)]
                if len(cut):
                    for ch in (0, 1, 2, 3, 4, 5, 8):
                        A[ch, cut] *= np.float32(c.free_decay)

    def _in_boxes(self, p, dets):
        """Mask of the points p (n, 3) that lie inside the box (grown by box_margin) of a person / bicycle / cone / vehicle found in this frame. A
        vehicle-class box that lies on a published outline is skipped: it is probably a piece of the building."""
        c = self.cfg
        hit = np.zeros(len(p), bool)
        px, py = p[:, 0], p[:, 1]
        for d in dets:
            if d.cls not in EXCLUDE_CLASSES:
                continue
            if d.cls in VEHICLE_CLASSES and self.suppresses(d):
                continue
            if d.axis is None:
                hu = hv = max(d.l, d.w) / 2 + c.box_margin
                ca, sa = 1.0, 0.0
            else:
                hu, hv = d.l / 2 + c.box_margin, d.w / 2 + c.box_margin
                ca, sa = math.cos(d.axis), math.sin(d.axis)
            r = math.hypot(hu, hv)
            near = np.flatnonzero((np.abs(px - d.x) <= r) & (np.abs(py - d.y) <= r))
            if len(near):
                u = (px[near] - d.x) * ca + (py[near] - d.y) * sa
                v = -(px[near] - d.x) * sa + (py[near] - d.y) * ca
                hit[near[(np.abs(u) <= hu) & (np.abs(v) <= hv)]] = True
        return hit

    # ------------------------------------------------------------------------------------------ segment fit (in stages)
    def _advance_fit(self):
        """Start a segment fit every `fit_every` frames (`fit_first` while nothing is published) and run ONE stage of it per frame, so that no frame
        pays for the whole fit."""
        if not self.started:
            return
        c = self.cfg
        self._since += 1
        if self._job is None and self._since >= (c.fit_every if self._confirmed() else c.fit_first):
            self._since = 0
            self._job = self._fit_job()
        if self._job is not None:
            try:
                next(self._job)
            except StopIteration:
                self._job = None

    def _fit_job(self):
        """The fit as a generator: each `yield` ends a stage (a frame); the result goes into the segment tracker, the fuse and the chain build at the
        end, each as a stage of its own (they are loops over all tracked segments: in a built-up area one of them alone took 40 - 100 ms in
        a frame). Everything up to the tracker happens in the ego frame of the moment the fit started and is moved into W then."""
        X, Y, th = self.pose
        self._eye = (X, Y)
        cells = self._cells()
        if cells is not None:   # the tall columns of this fit in W (wall_distance(): the grey-box gate asks whether a small box lies on something tall)
            cs0, sn0 = math.cos(th), math.sin(th)
            self._tall = (X + cs0 * cells[0] - sn0 * cells[1], Y + sn0 * cells[0] + cs0 * cells[1])
        else:
            self._tall = None
        yield
        segs = []
        if cells is not None:
            ex, ey, top, ii, jj, fresh = cells
            shape = yield from self._shape(ex, ey, ii, jj)
            if shape is not None:
                thin, line_dir = shape
                xy = np.stack([ex[thin], ey[thin]], 1)
                top = top[thin]
                self._fresh = fresh[thin]
                segs = yield from self._lines(xy, top, line_dir[thin] + math.pi / 2)
                segs = yield from self._merge_parallel(segs, xy, top)
        self._track(self._to_world(segs, X, Y, th))
        self._fuse()
        if len(self.segs) > self.cfg.split_segs:       # a few segments cost little: one frame; many: the chain build is a stage of its own
            yield
        self._build()

    @staticmethod
    def _to_world(segs, X, Y, th):
        cs, sn = math.cos(th), math.sin(th)
        out = []
        for g in segs:
            p0, p1 = g["p0"], g["p1"]
            out.append({"p0": np.array([X + cs * p0[0] - sn * p0[1], Y + sn * p0[0] + cs * p0[1]]),
                        "p1": np.array([X + cs * p1[0] - sn * p1[1], Y + sn * p1[0] + cs * p1[1]]),
                        "len": g["len"], "h": g["h"], "w": g["w"], "fresh": g.get("fresh", 0)})
        return out

    def _cells(self):
        """Stage 1: the evidence cells that can be wall (columns that reach up without a gap), in the ego frame. None = nothing."""
        c = self.cfg
        n = self._n
        X, Y, th = self.pose
        ei = int(math.floor(X / c.cell)) - self.i0
        ej = int(math.floor(Y / c.cell)) - self.j0
        R = int(c.max_range / c.cell) + 2
        i1, i2 = max(ei - R, 0), min(ei + R + 1, n)
        j1, j2 = max(ej - R, 0), min(ej + R + 1, n)
        crop = self.A[:, i1:i2, j1:j2]
        sel = (crop[1] + crop[2] + crop[3]) > 0.3
        if not sel.any():
            return None
        ii, jj = np.nonzero(sel)
        cols = crop[:, ii, jj].astype(np.float64)                      # (9, m)
        fac = np.exp(-(self.t - cols[6]) / c.tau)
        cols[[0, 1, 2, 3, 4, 5, 8]] *= fac
        n_up = cols[1] + cols[2] + cols[3]
        # reach of a column: the highest band reached without a gap, starting at the 1-2 m band (or the 2-3 m band when a bush hides the lowest one)
        ok = cols[0:4] >= c.band_ok
        start = np.where(ok[0], 0, np.where(ok[1], 1, 4))
        reach = np.full(len(start), -1)
        for b in range(4):
            reach = np.where(ok[b] & ((start == b) | (reach == b - 1)), b, reach)
        tops = np.array(tuple(c.bands[1:]) + (6.5,))            # the upper edge of every band
        top_all = np.minimum(cols[7], tops[np.clip(reach, 0, 3)])
        min_reach = c.min_reach if c.min_reach >= 0 else min(int(np.searchsorted(tops, c.min_top)), 3)      # the lowest band that can hold min_top
        good = (n_up >= c.min_up) & (reach >= min_reach) & (top_all >= c.min_top)
        if good.sum() < c.min_votes:
            return None
        ii, jj, cols, top = ii[good], jj[good], cols[:, good], top_all[good]
        tot = np.maximum(cols[8], 1e-6)
        wx = (ii + i1 + self.i0) * c.cell + cols[4] / tot
        wy = (jj + j1 + self.j0) * c.cell + cols[5] / tot
        cs, sn = math.cos(th), math.sin(th)
        ex = cs * (wx - X) + sn * (wy - Y)
        ey = -sn * (wx - X) + cs * (wy - Y)
        near = ex * ex + ey * ey <= c.max_range ** 2
        if near.sum() < c.min_votes:
            return None
        fresh = (self.t - cols[6][near]) <= c.fresh_s            # cells that were hit within the last fresh_s seconds: the car sees that face now
        return ex[near], ey[near], top[near], ii[near], jj[near], fresh

    def _shape(self, ex, ey, ii, jj):
        """Stage 2 (generator): local shape of the evidence, the structure tensor of the occupied cells in a (2k+1)^2 window. Foliage, masses and
        clutter are blobs (many neighbours, no direction); a wall is a thin line (few neighbours, one direction). -> (thin mask, line direction)."""
        c = self.cfg
        k = c.thick_box
        # box sums by cumulative sums over a dense crop of the occupied cells (the same numbers as adding the (2k+1)^2 neighbours one by one)
        i_lo, j_lo = int(ii.min()), int(jj.min())
        h, wd = int(ii.max()) - i_lo + 1 + 2 * k, int(jj.max()) - j_lo + 1 + 2 * k
        V = np.zeros((6, h + 1, wd + 1))
        a_, b_ = ii - i_lo + k + 1, jj - j_lo + k + 1
        V[0, a_, b_], V[1, a_, b_], V[2, a_, b_], V[3, a_, b_], V[4, a_, b_], V[5, a_, b_] = 1.0, ex, ey, ex * ex, ex * ey, ey * ey
        yield
        np.cumsum(V, axis=1, out=V)
        np.cumsum(V, axis=2, out=V)
        w = 2 * k + 1
        ia, ja = a_ - k - 1, b_ - k - 1                       # window (ia, a_ + k] x (ja, b_ + k]
        ib, jb = a_ + k, b_ + k
        S = V[:, ib, jb] - V[:, ia, jb] - V[:, ib, ja] + V[:, ia, ja]
        nb = S[0]
        mx, my = S[1] / nb, S[2] / nb
        sxx = S[3] / nb - mx * mx
        sxy = S[4] / nb - mx * my
        syy = S[5] / nb - my * my
        tr = sxx + syy
        disc = np.sqrt(np.maximum((sxx - syy) ** 2 / 4 + sxy * sxy, 0.0))
        l1, l2 = tr / 2 + disc, np.maximum(tr / 2 - disc, 0.0)
        line_dir = 0.5 * np.arctan2(2 * sxy, sxx - syy)             # direction of the line (radians)
        thin = (nb >= c.nb_min) & (nb <= c.thick_frac * w * w) & (l2 <= c.line_ratio * l1) & (l1 >= c.line_spread)
        if thin.sum() < c.min_votes:
            return None
        return thin, line_dir

    # ---- sequential Hough, every cell votes only for lines within +-vote_spread degrees of its own direction
    def _lines(self, xy, top, nrm):
        c = self.cfg
        N = len(xy)
        step = math.radians(c.hough_step_deg)
        K = int(round(math.pi / step))
        nbin = int(2 * (c.max_range + 6) / c.rho_step) + 3
        off = nbin // 2
        spread = int(round(c.vote_spread / c.hough_step_deg))
        k0 = np.rint(nrm / step).astype(np.int64)                    # nearest angle index of every cell's normal
        ds = np.arange(-spread, spread + 1)
        kraw = k0[:, None] + ds[None, :]                             # (N, D)
        wrap = np.floor_divide(kraw, K)
        kk = kraw - wrap * K
        th = kraw * step
        rho = xy[:, 0:1] * np.cos(th) + xy[:, 1:2] * np.sin(th)
        rho = np.where(wrap != 0, -rho, rho)                         # the normal at angle + pi has the opposite sign
        bins = np.clip(np.floor(rho / c.rho_step).astype(np.int64) + off, 0, nbin - 1)
        flat = kk * nbin + bins                                      # (N, D)
        votes = np.bincount(flat.ravel(), minlength=K * nbin).reshape(K, nbin).astype(np.int32)
        v3 = votes.copy()                    # votes of a bin and its two neighbours across rho; kept up to date when cells are taken out
        v3[:, 1:] += votes[:, :-1]
        v3[:, :-1] += votes[:, 1:]
        yield
        alive = np.ones(N, bool)
        segs = []
        fails = 0
        for it in range(c.max_lines * 3):
            if it and it % c.peaks_per_stage == 0:
                yield
            kb = int(np.argmax(v3))
            k, b = divmod(kb, nbin)
            if v3[k, b] < c.min_votes:
                break
            ang = k * step
            n0 = np.array([math.cos(ang), math.sin(ang)])
            r0 = ((b - off) + 0.5) * c.rho_step
            line = self._grow(xy, alive, n0, r0)
            got = []
            if line is not None:
                got = self._runs(xy, alive, top, line)
            if got:
                idx = np.concatenate([sg["idx"] for sg in got])
                segs.extend(got)
                gone = np.bincount(flat[idx].ravel(), minlength=K * nbin)
                nz = np.flatnonzero(gone)
                d = gone[nz].astype(np.int32)
                v3.ravel()[nz] -= d
                row, col = nz // nbin, nz % nbin
                left, right = col > 0, col < nbin - 1
                v3[row[left], col[left] - 1] -= d[left]
                v3[row[right], col[right] + 1] -= d[right]
                alive[idx] = False
                fails = 0
                if len(segs) >= c.max_lines:
                    break
            else:
                fails += 1
                if fails > c.max_fails:
                    break
                for dk in (-1, 0, 1):       # this peak gave no wall: its bins are not tried again (their cells stay available to other lines)
                    v3[(k + dk) % K, max(b - 1, 0):b + 2] = -(1 << 20)
        return segs

    def _grow(self, xy, alive, n, rho):
        c = self.cfg
        band = c.band
        for _ in range(3):
            m = alive & (np.abs(xy @ n - rho) <= band)
            if m.sum() < 4:
                return None
            pts = xy[m]
            ctr = pts.mean(0)
            q = pts - ctr
            ang = 0.5 * math.atan2(2 * (q[:, 0] * q[:, 1]).sum(), (q[:, 0] ** 2).sum() - (q[:, 1] ** 2).sum())
            u = np.array([math.cos(ang), math.sin(ang)])
            n = np.array([-u[1], u[0]])
            rho = float(ctr @ n)
            band = c.band_fit
        return ctr, u, n, rho

    def _runs(self, xy, alive, top, line):
        """Split the inliers of a grown line into runs at gaps, check each run, return segment dicts."""
        c = self.cfg
        ctr, u, n, rho = line
        d = xy @ n - rho
        m = np.flatnonzero(alive & (np.abs(d) <= c.band_fit))
        if len(m) < 4:
            return []
        s = (xy[m] - ctr) @ u
        o = np.argsort(s)
        m, s = m[o], s[o]
        cuts = np.flatnonzero(np.diff(s) > c.gap_split) + 1
        out = []
        for part in np.split(np.arange(len(m)), cuts):
            if len(part) < 5:
                continue
            idx = m[part]
            ss = s[part]
            length = float(ss[-1] - ss[0])
            if length < c.min_seg_len:
                continue
            if len(np.unique(np.floor(ss / c.cell))) / (length / c.cell + 1.0) < c.min_cover:
                continue
            if len(idx) < c.min_density * length:
                continue
            h = float(np.percentile(top[idx], 80))
            if h < c.min_top:
                continue
            # refit this run alone
            pts = xy[idx]
            cc = pts.mean(0)
            q = pts - cc
            ang = 0.5 * math.atan2(2 * (q[:, 0] * q[:, 1]).sum(), (q[:, 0] ** 2).sum() - (q[:, 1] ** 2).sum())
            uu = np.array([math.cos(ang), math.sin(ang)])
            if uu @ u < 0:
                uu = -uu
            nn = np.array([-uu[1], uu[0]])
            ss2 = q @ uu
            lo, hi = float(ss2.min()), float(ss2.max())
            out.append({"p0": cc + uu * lo, "p1": cc + uu * hi, "u": uu, "n": nn, "len": hi - lo, "h": h, "idx": idx, "w": float(len(idx)),
                        "fresh": self._fresh_span(idx, ss2)})
        return out

    def _fresh_span(self, idx, s):
        """How much of a segment's line (m) the cells hit just now cover (0 when there are fewer than fresh_min of them). idx: the segment's cells, s:
        their positions along the line."""
        f = self._fresh[idx]
        if int(f.sum()) < self.cfg.fresh_min:
            return 0.0
        return float(s[f].max() - s[f].min())

    def _merge_parallel(self, segs, xy, top):
        """(generator) A facade with depth (columns in front of a wall, a plinth, pilasters) gives two parallel lines of evidence within about a metre.
        They are one wall for the viewer: segments that are parallel (<= merge_deg), whose mean lateral offset is <= merge_off and that overlap along
        the line by half of the shorter one are refitted together over the union of their cells (the line then runs in between). Every new segment is
        tested against all kept ones in one numpy step; a stage ends after every 24 segments."""
        c = self.cfg
        segs = sorted(segs, key=lambda g: -g["len"])
        n = len(segs)
        out = []
        P0, U, N, HI = np.zeros((n, 2)), np.zeros((n, 2)), np.zeros((n, 2)), np.zeros(n)   # kept segments: start, direction, normal, length
        cosd = math.cos(math.radians(c.merge_deg))
        for gi, g in enumerate(segs):
            if gi and gi % 24 == 0:
                yield
            m = len(out)
            k = -1
            if m:
                sg0 = ((g["p0"] - P0[:m]) * U[:m]).sum(1)
                sg1 = ((g["p1"] - P0[:m]) * U[:m]).sum(1)
                lo_g, hi_g = np.minimum(sg0, sg1), np.maximum(sg0, sg1)
                ov = np.minimum(HI[:m], hi_g) - np.maximum(lo_g, 0.0)
                need = np.maximum(c.merge_overlap_min, c.merge_overlap * np.minimum(HI[:m], hi_g - lo_g))
                off = (((g["p0"] + g["p1"]) / 2 - P0[:m]) * N[:m]).sum(1)
                ok = (np.abs(U[:m] @ g["u"]) >= cosd) & (ov >= need) & (np.abs(off) <= c.merge_off)
                if ok.any():
                    k = int(np.argmax(ok))
            if k < 0:
                P0[m], U[m], N[m], HI[m] = g["p0"], g["u"], g["n"], float((g["p1"] - g["p0"]) @ g["u"])
                out.append(g)
                continue
            a = out[k]
            idx = np.union1d(a["idx"], g["idx"])
            pts = xy[idx]
            ctr = pts.mean(0)
            q = pts - ctr
            ang = 0.5 * math.atan2(2 * (q[:, 0] * q[:, 1]).sum(), (q[:, 0] ** 2).sum() - (q[:, 1] ** 2).sum())
            u = np.array([math.cos(ang), math.sin(ang)])
            if u @ a["u"] < 0:
                u = -u
            nn = np.array([-u[1], u[0]])
            sa = q @ u
            lo, hi = float(sa.min()), float(sa.max())
            a.update({"p0": ctr + u * lo, "p1": ctr + u * hi, "u": u, "n": nn, "len": hi - lo, "idx": idx, "w": float(len(idx)),
                      "h": float(np.percentile(top[idx], 80)), "fresh": self._fresh_span(idx, sa)})
            P0[k], U[k], N[k], HI[k] = a["p0"], u, nn, float((a["p1"] - a["p0"]) @ u)
        return out

    def _free_frac(self, pts, step=0.25):
        """Share of the cells along the polyline `pts` (W frame) that were seen as open ground (a few times, recently) and hold no wall evidence."""
        return self._free_fracs([pts], step)[0]

    def _free_fracs(self, polys, step=0.25):
        """_free_frac of many polylines in one numpy pass (each is a list / array of W points)."""
        c = self.cfg
        res = [0.0] * len(polys)
        A, B, own, ends, ends_own = [], [], [], [], []
        for k, pts in enumerate(polys):
            pts = np.asarray(pts, float).reshape(-1, 2)
            if len(pts) < 2:
                continue
            A.append(pts[:-1])
            B.append(pts[1:])
            own.append(np.full(len(pts) - 1, k))
            ends.append(pts[-1])
            ends_own.append(k)
        if not A:
            return res
        A, B, own = np.vstack(A), np.vstack(B), np.concatenate(own)
        d = B - A
        cnt = np.maximum((np.hypot(d[:, 0], d[:, 1]) / step).astype(np.int64), 1)
        rep = np.repeat(np.arange(len(A)), cnt)
        j = np.arange(len(rep)) - (np.cumsum(cnt) - cnt)[rep]
        smp = np.vstack([A[rep] + d[rep] * (j / cnt[rep])[:, None], np.array(ends)])
        who = np.concatenate([own[rep], np.array(ends_own)])
        n_ = self._n
        ci = np.floor(smp[:, 0] / c.cell).astype(np.int64) - self.i0
        cj = np.floor(smp[:, 1] / c.cell).astype(np.int64) - self.j0
        ok = (ci >= 0) & (ci < n_) & (cj >= 0) & (cj < n_)
        if not ok.any():
            return res
        ci, cj, who = ci[ok], cj[ok], who[ok]
        seen = self.A[9, ci, cj] * np.exp(-(self.t - self.A[10, ci, cj].astype(np.float64)) / c.free_mem)
        free = (seen >= c.free_min) & ((self.A[1, ci, cj] + self.A[2, ci, cj] + self.A[3, ci, cj]) < 0.3)
        tot = np.bincount(who, minlength=len(polys))
        fr = np.bincount(who, weights=free.astype(np.float64), minlength=len(polys))
        for k in np.flatnonzero(tot):
            res[int(k)] = float(fr[k] / tot[k])
        return res

    # ------------------------------------------------------------------------------------------ segment tracker
    def _track(self, new):
        """Match the segments of a fit (in W) with the tracked ones, update them with hysteresis, add the unmatched, drop the lost.

        A tracked segment only moves when the evidence moved it clearly. Line: kept while both its ends are within `hold` of the new line, otherwise
        pulled `line_gain` of the way. Ends: grow at once, shrink only when the new fit is more than `shrink_db` short `shrink_fits` fits in a row,
        and then by at most `shrink_step` per fit. Then (`_trim`) what lies outside the window around the car goes, and at most `max_segs` are kept."""
        c = self.cfg
        if new:
            fr = self._free_fracs([[g["p0"], g["p1"]] for g in new])
            new = [g for g, f in zip(new, fr) if f <= c.seg_free]
        T = self.segs
        nT, nN = len(T), len(new)
        used_t, used_n = set(), set()
        if nT and nN:
            q0 = np.array([s["p0"] for s in T])
            q1 = np.array([s["p1"] for s in T])
            LT = np.hypot(*(q1 - q0).T)
            uT = (q1 - q0) / np.maximum(LT, 1e-9)[:, None]
            nT_ = np.stack([-uT[:, 1], uT[:, 0]], 1)
            p0 = np.array([g["p0"] for g in new])
            p1 = np.array([g["p1"] for g in new])
            LN = np.hypot(*(p1 - p0).T)
            uN = (p1 - p0) / np.maximum(LN, 1e-9)[:, None]
            ang_ok = np.abs(uT @ uN.T) >= math.cos(math.radians(c.match_deg))
            d0, d1 = p0[None] - q0[:, None], p1[None] - q0[:, None]            # (nT, nN, 2)
            sa, sb = (d0 * uT[:, None]).sum(2), (d1 * uT[:, None]).sum(2)
            la, lb = (d0 * nT_[:, None]).sum(2), (d1 * nT_[:, None]).sum(2)
            lo, hi = np.minimum(sa, sb), np.maximum(sa, sb)
            a, b = np.maximum(lo, 0.0), np.minimum(hi, LT[:, None])
            ov = b - a
            mid = (a + b) / 2
            lat = la + (mid - sa) * (lb - la) / np.where(np.abs(sb - sa) < 1e-6, 1e-6, sb - sa)
            ok = ang_ok & (ov >= np.maximum(0.5, c.match_ov * np.minimum(LT[:, None], LN[None]))) & (np.abs(lat) <= c.match_off)
            ti, ni = np.nonzero(ok)
            for k in np.argsort(-ov[ti, ni], kind="stable"):
                a_, b_ = int(ti[k]), int(ni[k])
                if a_ in used_t or b_ in used_n:
                    continue
                used_t.add(a_)
                used_n.add(b_)
                self._update_seg(T[a_], new[b_])
                if new[b_].get("fresh", 0.0) >= c.fresh_len:
                    self._note_side(T[a_])
        for i, s in enumerate(T):
            if i not in used_t:
                s["miss"] += 1
        for j, g in enumerate(new):
            if j not in used_n:
                s = {"sid": self._next_sid, "p0": g["p0"].copy(), "p1": g["p1"].copy(), "h": g["h"], "w": g["w"],
                     "born": self.t, "seen": 1, "miss": 0, "shr": [0, 0], "vis": [False, False]}
                if g.get("fresh", 0.0) >= c.fresh_len:
                    self._note_side(s)
                T.append(s)
                self._next_sid += 1
        self.segs = [s for s in T if s["miss"] <= c.coast]
        self._trim()

    def _note_side(self, S):
        """Remember which side of the segment the car saw it from (the fit's start place): vis = [seen from the left of p0 -> p1, from the right]. A
        LiDAR sees only the face that looks at it, so this tells which side of a wall is outside (see _ring_ok). Only called for a fit whose cells
        were hit just now: evidence that stays in the map after the car has turned away says nothing about where the car was."""
        d = S["p1"] - S["p0"]
        L = float(np.hypot(*d))
        if L < 1e-6:
            return
        side = float((d[0] * (self._eye[1] - S["p0"][1]) - d[1] * (self._eye[0] - S["p0"][0])) / L)       # + = the car is on the left
        if abs(side) >= self.cfg.side_min:
            vis = S.setdefault("vis", [False, False])
            vis[0 if side > 0 else 1] = True

    def _trim(self):
        """Tracked segments are cut to the circle of `window` x max_range around the car (a wall that runs on for kilometres is not carried along
        behind the car: the end retreats with the car whatever its speed; nothing is lost that was in the evidence range), and at most `max_segs` are
        kept, the nearest to the car."""
        c = self.cfg
        R = c.window * c.max_range
        ctr = np.array(self.pose[:2])
        out = []
        for s in self.segs:
            q0, q1 = s["p0"] - ctr, s["p1"] - ctr
            if float(q0 @ q0) > R * R or float(q1 @ q1) > R * R:
                tt = _clip_edge(q0, q1, R)
                if tt is None:
                    continue
                d = s["p1"] - s["p0"]
                s["p0"], s["p1"] = s["p0"] + d * tt[0], s["p0"] + d * tt[1]
                if float(np.hypot(*(s["p1"] - s["p0"]))) < 0.5:
                    continue
            out.append(s)
        if len(out) > c.max_segs:
            a = np.array([s["p0"] for s in out]) - ctr
            b = np.array([s["p1"] for s in out]) - ctr
            ab = b - a
            t = np.clip(-(a * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0.0, 1.0)
            dist = np.hypot(*(a + ab * t[:, None]).T)
            keep = np.sort(np.argsort(dist, kind="stable")[:c.max_segs])
            out = [out[int(i)] for i in keep]
        self.segs = out

    def _update_seg(self, S, N):
        c = self.cfg
        S["seen"] += 1
        S["miss"] = 0
        S["h"] += 0.5 * (N["h"] - S["h"])
        S["w"] += 0.5 * (N["w"] - S["w"])
        q0, q1 = S["p0"].copy(), S["p1"].copy()
        n0, n1 = N["p0"], N["p1"]
        if (n1 - n0) @ (q1 - q0) < 0:
            n0, n1 = n1, n0
        uN = (n1 - n0) / max(float(np.hypot(*(n1 - n0))), 1e-9)
        nN = np.array([-uN[1], uN[0]])
        d0, d1 = float(nN @ (q0 - n0)), float(nN @ (q1 - n0))
        if max(abs(d0), abs(d1)) > c.hold:
            q0 = q0 - c.line_gain * d0 * nN
            q1 = q1 - c.line_gain * d1 * nN
        L = max(float(np.hypot(*(q1 - q0))), 1e-9)
        u = (q1 - q0) / L
        g = (-float((n0 - q0) @ u), float((n1 - q0) @ u) - L)       # how far the new fit reaches beyond the target at the start and at the end
        for end, ge in enumerate(g):
            if ge > c.grow_db:
                S["shr"][end] = 0
                if end == 0:
                    q0 = q0 - u * ge
                else:
                    q1 = q1 + u * ge
            elif ge < -c.shrink_db:
                S["shr"][end] += 1
                if S["shr"][end] >= c.shrink_fits:
                    step = min(-ge, c.shrink_step)
                    if end == 0:
                        q0 = q0 + u * step
                    else:
                        q1 = q1 - u * step
            else:
                S["shr"][end] = 0
        S["p0"], S["p1"] = q0, q1

    def _fuse(self):
        """Tracked segments that are one wall: parallel, overlapping along the line within `fuse_off` sideways, or collinear ends touching, are
        joined into the older one (the lines averaged by length, the ends the union). All pairs are tested in one numpy step; the first pair
        (lowest index) is joined, then the test is repeated."""
        c = self.cfg
        cosd = math.cos(math.radians(c.fuse_deg))
        for _ in range(len(self.segs)):
            segs = self.segs
            n = len(segs)
            if n < 2:
                return
            P0 = np.array([s["p0"] for s in segs])
            P1 = np.array([s["p1"] for s in segs])
            D = P1 - P0
            L = np.hypot(D[:, 0], D[:, 1])
            U = D / np.maximum(L, 1e-9)[:, None]
            Nn = np.stack([-U[:, 1], U[:, 0]], 1)
            rel0 = P0[None, :, :] - P0[:, None, :]                                      # b's start relative to a's start, (a, b, 2)
            rel1 = P1[None, :, :] - P0[:, None, :]
            sb0, sb1 = (rel0 * U[:, None, :]).sum(2), (rel1 * U[:, None, :]).sum(2)
            ov = np.minimum(np.maximum(sb0, sb1), L[:, None]) - np.maximum(np.minimum(sb0, sb1), 0.0)
            off = (((rel0 + rel1) / 2) * Nn[:, None, :]).sum(2)
            lmin = np.minimum(L[:, None], L[None, :])
            near = (np.abs(U @ U.T) >= cosd) & (((ov >= np.maximum(0.5, 0.3 * lmin)) & (np.abs(off) <= c.fuse_off)) |
                                                   ((np.abs(ov) <= c.fuse_gap) & (np.abs(off) <= c.fuse_lat) & (ov < 0.5)))
            hit = np.triu(near, 1)
            if not hit.any():
                return
            i, j = (int(v) for v in np.argwhere(hit)[0])
            a, b = segs[i], segs.pop(j)
            keep = a if a["sid"] < b["sid"] else b
            ua, wa, wb = U[i], float(L[i]), float(L[j])
            ub = U[j] if U[j] @ ua >= 0 else -U[j]
            u = ua * wa + ub * wb
            u = u / max(float(np.hypot(*u)), 1e-9)
            ctr = ((a["p0"] + a["p1"]) / 2 * wa + (b["p0"] + b["p1"]) / 2 * wb) / (wa + wb)
            pts = np.array([a["p0"], a["p1"], b["p0"], b["p1"]])
            s_ = (pts - ctr) @ u
            va, vb = a.get("vis", [False, False]), b.get("vis", [False, False])
            if U[j] @ ua < 0:
                vb = vb[::-1]                           # b ran the other way: its left is a's right
            keep["p0"], keep["p1"] = ctr + u * s_.min(), ctr + u * s_.max()
            keep["h"] = max(a["h"], b["h"])
            keep["w"] = a["w"] + b["w"]
            keep["seen"] = max(a["seen"], b["seen"])
            keep["miss"] = min(a["miss"], b["miss"])
            keep["born"] = min(a["born"], b["born"])
            keep["vis"] = [bool(va[0] or vb[0]), bool(va[1] or vb[1])]
            if keep is b:
                segs[i] = b

    def _confirmed(self):
        return any(self._active(s) for s in self.segs)

    def _active(self, s):
        c = self.cfg
        L = float(np.hypot(*(s["p1"] - s["p0"])))
        return s["seen"] >= (c.confirm if L >= c.confirm_short_len else c.confirm_short)

    # ------------------------------------------------------------------------------------------ chains
    def _build(self):
        """Chains from the active tracked segments, ids from the segments they are made of."""
        act = []
        for s in self.segs:
            if not self._active(s):
                continue
            d = s["p1"] - s["p0"]
            L = float(np.hypot(*d))
            if L < 1.0:
                continue
            u = d / L
            act.append({"sid": s["sid"], "p0": s["p0"], "p1": s["p1"], "u": u, "n": np.array([-u[1], u[0]]), "len": L, "h": s["h"], "w": s["w"],
                        "age": self.t - s["born"], "vis": s.get("vis")})
        if act:
            skip = self._bumps(act)
            if skip:
                act = [g for g in act if g["sid"] not in skip]
        found = self._chain(act) if act else []
        # ids: a chain keeps the id of the old chain that holds most of its segments (so a chain that closes into a ring, or two that join, keep theirs)
        want = []
        for k, ch in enumerate(found):
            tally: dict = {}
            for sid, ln in zip(ch["sids"], ch["lens"]):
                oid = self._chain_of.get(sid)
                if oid is not None:
                    tally[oid] = tally.get(oid, 0.0) + ln
            for oid, wgt in tally.items():
                want.append((-wgt, k, oid))
        want.sort()
        got_k, got_o = {}, set()
        for _, k, oid in want:
            if k in got_k or oid in got_o:
                continue
            got_k[k] = oid
            got_o.add(oid)
        chains = []
        chain_of = {}
        for k, ch in enumerate(found):
            if k not in got_k:
                got_k[k] = self._next_id
                self._next_id += 1
            cid = got_k[k]
            for sid in ch["sids"]:
                chain_of[sid] = cid
            chains.append({"id": cid, "w": ch["v"], "closed": ch["closed"], "h": ch["h"]})
        alive = {s["sid"] for s in self.segs}     # a segment keeps its chain id while it lives, also while its chain is not shown for a moment
        self.chains, self._chain_of = chains, {sid: cid for sid, cid in {**self._chain_of, **chain_of}.items() if sid in alive}
        self._out = self._poly = None

    def _bumps(self, act):
        """Segments that must not bend an outline yet: a short (< bump_len) young (< bump_age s) segment on the car's side of a longer one, joined to
        it by a step. A bus or a container parked against a wall looks exactly like that; a real projection that stays is accepted after bump_age.
        The pairs are chosen with arrays (parallel, longer, on the car's side); only pairs whose ends are within a step's reach (3.5 m: the step
        link allows at most 1.0 m along and 3.3 m across) go to the link test."""
        c = self.cfg
        S = np.array([i for i, g in enumerate(act) if g["len"] < c.bump_len and g["age"] < c.bump_age], np.int64)
        if not len(S):
            return set()
        ego = np.array(self.pose[:2])
        P0 = np.array([g["p0"] for g in act])
        P1 = np.array([g["p1"] for g in act])
        U = np.array([g["u"] for g in act])
        Nn = np.array([g["n"] for g in act])
        L = np.array([g["len"] for g in act])
        mid = (P0[S] + P1[S]) / 2
        side = ((mid[:, None, :] - P0[None, :, :]) * Nn[None, :, :]).sum(2)                    # (short, all): which side of a long segment's line
        car = ((ego[None, :] - P0) * Nn).sum(1)
        ok = (np.abs(U[S] @ U.T) >= math.cos(math.radians(c.straight_deg))) & (L[None, :] >= L[S][:, None]) & (np.abs(side) >= c.bump_off) \
            & (side * car[None, :] > 0.0)
        ok[np.arange(len(S)), S] = False
        si, ai = np.nonzero(ok)
        if not len(si):
            return set()
        sg = S[si]
        near = np.zeros(len(si), bool)
        for pa in (P0[ai], P1[ai]):                                                            # some end of the long one close to some end of the short one
            for ps in (P0[sg], P1[sg]):
                near |= np.hypot(*(pa - ps).T) <= 3.5
        out = set()
        for k in np.flatnonzero(near):
            s, a = act[int(sg[k])], act[int(ai[k])]
            if s["sid"] in out:
                continue
            for ea in (0, 1):
                pa, oa = (a["p0"], -a["u"]) if ea == 0 else (a["p1"], a["u"])
                for es in (0, 1):
                    ps, os_ = (s["p0"], -s["u"]) if es == 0 else (s["p1"], s["u"])
                    lk = self._link(a, s, pa, ps, oa, os_, 1.0)
                    if lk is not None and lk[1] == "step":
                        out.add(s["sid"])
        return out

    def _chain(self, segs):
        c = self.cfg
        S = len(segs)
        P = np.zeros((2 * S, 2))
        O = np.zeros((2 * S, 2))
        for i, sg in enumerate(segs):
            P[2 * i], P[2 * i + 1] = sg["p0"], sg["p1"]
            O[2 * i], O[2 * i + 1] = -sg["u"], sg["u"]
        D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
        reach = max(c.gap, c.step_off, c.corner_ext + c.corner_in) * c.relax + 1.0
        cand = np.argwhere(np.triu(D <= reach, 1))
        links, tests = [], []
        for ea, eb in cand:
            a, b = int(ea) // 2, int(eb) // 2
            if a == b:
                continue
            key = tuple(sorted(((segs[a]["sid"], int(ea) % 2), (segs[b]["sid"], int(eb) % 2))))
            lk = self._link(segs[a], segs[b], P[ea], P[eb], O[ea], O[eb], c.relax if key in self._links else 1.0)
            if lk is not None:
                line = np.array([P[ea]] + [np.asarray(v, float) for v in lk[2]] + [P[eb]])
                tests.append(line if _length(line) > 0.6 else None)
                links.append((lk[0] - (0.5 if key in self._links else 0.0), int(ea), int(eb), lk[1], lk[2], key))
        if links:           # a link that would run across ground that was seen to be open is not made (all links checked in one pass)
            fr = self._free_fracs([t for t in tests if t is not None])
            it = iter(fr)
            links = [lk for lk, t in zip(links, tests) if t is None or next(it) <= c.link_free]
        links.sort(key=lambda t: (t[0], t[1], t[2]))
        parent = list(range(S))

        def find(x):
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        partner = {}
        cyc = set()
        kept = set()
        closers = []             # the links that close a cycle: the last (dearest) link of the cycle
        for _, ea, eb, kind, verts, key in links:
            if ea in partner or eb in partner:
                continue
            ra, rb = find(ea // 2), find(eb // 2)
            if ra == rb:
                if ra in cyc:
                    continue
                cyc.add(ra)
                closers.append((ea, eb, key))
            else:
                parent[ra] = rb
            partner[ea] = (eb, kind, verts)
            partner[eb] = (ea, kind, verts[::-1] if kind in ("straight", "step") else verts)
            kept.add(key)
        self._links = kept
        # ---- walk the paths
        seen = set()
        chains = []

        def walk(start_end):
            """Start at the free end `start_end` of a segment; return (vertices, segment indices)."""
            verts, order = [P[start_end].copy()], []
            e = start_end
            while True:
                i = e // 2
                order.append(i)
                seen.add(i)
                eo = e ^ 1
                if eo in partner:
                    e2, _, vs = partner[eo]
                    verts.extend(np.asarray(v, float) for v in vs)
                    e = e2
                    if e // 2 in seen:
                        break
                else:
                    verts.append(P[eo].copy())
                    break
            return np.array(verts), order

        for e in range(2 * S):
            if e in partner or e // 2 in seen:
                continue
            v, order = walk(e)
            chains.append((v, order, False))
        for i in range(S):                       # what is left is cycles (every end linked)
            if i in seen:
                continue
            cur, verts, order = 2 * i, [], []
            while True:
                order.append(cur // 2)
                seen.add(cur // 2)
                e2, _, vs = partner[cur ^ 1]
                verts.extend(np.asarray(v, float) for v in vs)
                cur = e2
                if cur // 2 == i or cur // 2 in order:
                    break
            if len(order) >= 3 and cur // 2 == i and len(verts) >= 3:
                chains.append((np.array(verts), order, True))
        out = []
        work = list(chains)
        while work:
            v, order, closed = work.pop(0)
            v = _simplify(v, c.simplify, closed)
            L = _length(v, closed)
            if L < (c.ring_min_len if closed else c.min_len) or len(v) < (3 if closed else 2):
                continue
            if closed:
                if abs(_area(v)) < 4.0:
                    continue
                if _area(v) < 0:
                    v = v[::-1]
                if not self._ring_ok(v, [segs[i] for i in order]):
                    # not a footprint seen from outside (a courtyard, a car park, walls round the car): stays an open polyline, cut at the cycle's
                    # dearest link
                    cut = next((cl for cl in closers if cl[0] // 2 in order), None)
                    if cut is None:
                        continue
                    ea, eb, key = cut
                    partner.pop(ea, None)
                    partner.pop(eb, None)
                    kept.discard(key)
                    seen.difference_update(order)
                    work.append((*walk(ea), False))
                    continue
            if max(segs[i]["len"] for i in order) < c.min_main:
                continue
            lens = np.array([segs[i]["len"] for i in order])
            hs = np.array([segs[i]["h"] for i in order])
            out.append({"v": v, "closed": closed, "h": float(np.average(hs, weights=lens)), "sids": [segs[i]["sid"] for i in order], "lens": lens})
        return out

    def _ring_ok(self, ring, segs):
        """Is the cycle of segments a footprint that was seen from OUTSIDE? ring: its vertices (W), counter-clockwise; segs: its segments (with `vis`).
        A LiDAR sees only the face that looks at it, so a ring is only right when every wall was seen from the side that is outside of the ring (a
        wall seen from both sides, or never from a known side, does not qualify) and the car never was inside it (now, or on its track of the last
        trail_s seconds). A courtyard, a car park or a walled yard seen from the inside stays an open polyline: the viewer draws a roof on a ring."""
        a, b = self._edges(ring, True)
        for g in segs:
            vis = g.get("vis")
            if not vis or bool(vis[0]) == bool(vis[1]):
                return False
            mid = ((g["p0"] + g["p1"]) / 2)[None]
            k = int(np.argmin(_seg_dist(mid, a, b)[0]))
            e = b[k] - a[k]
            inward = np.array([-e[1], e[0]])                        # the inside of a counter-clockwise ring is on the left of its edges
            looked = g["n"] if vis[0] else -g["n"]                  # the side the car saw the wall from (n = the left of p0 -> p1)
            if float(looked @ inward) > 0.0:
                return False
        car = np.array([self.pose[:2]] + [(x, y) for _, x, y in self._trail], float)
        return not bool(_in_poly(car, ring).any())

    def _link(self, A, B, pa, pb, oa, ob, k):
        """Cost and vertices of linking end pa of A with end pb of B (None = no link). oa / ob point away from their segments. k >= 1 loosens the
        limits (for a link that exists already)."""
        c = self.cfg
        cosd = abs(float(A["u"] @ B["u"]))
        phi = math.degrees(math.acos(min(1.0, cosd)))
        d = pb - pa
        if phi <= c.straight_deg * k:
            g = float(d @ oa)
            off = abs(float(d @ A["n"]))
            if (pa - pb) @ ob < -0.3:       # the ends do not face each other: the segments overlap side by side
                return None
            if off <= c.straight_off * k and -0.3 <= g <= c.gap * k:
                return (g + 3 * off, "straight", [pa, pb])
            if off <= c.step_off * k and -0.3 <= g <= c.step_gap * k and off > c.straight_off * k:
                m1 = pa + oa * (g / 2)
                sgn = float(d @ A["n"])
                m2 = m1 + A["n"] * sgn
                return (g + off + 0.5, "step", [pa, m1, m2, pb])
            return None
        if phi >= c.corner_deg / k:
            M = np.array([A["u"], -B["u"]]).T
            det = float(np.linalg.det(M))
            if abs(det) < 0.2:
                return None
            ts = np.linalg.solve(M, pb - pa)       # pa + t0 u_a = pb + t1 u_b
            q = pa + ts[0] * A["u"]
            ta, tb = float((q - pa) @ oa), float((q - pb) @ ob)
            if -c.corner_in * k <= ta <= c.corner_ext * k and -c.corner_in * k <= tb <= c.corner_ext * k:
                return (abs(ta) + abs(tb) + 0.3, "corner", [q])
        return None

    @staticmethod
    def _edges(w, closed):
        q = np.vstack([w, w[:1]]) if closed else w
        return q[:-1], q[1:]

    # ------------------------------------------------------------------------------------------ output
    def _ego_chains(self):
        if self._out is not None:
            return self._out
        c = self.cfg
        X, Y, th = self.pose
        cs, sn = math.cos(th), math.sin(th)
        items = []
        R = c.window * c.max_range
        for ch in self.chains:
            w = ch["w"]
            ex = cs * (w[:, 0] - X) + sn * (w[:, 1] - Y)
            ey = -sn * (w[:, 0] - X) + cs * (w[:, 1] - Y)
            e = np.stack([ex, ey], 1)
            # the window: the part of the outline within R of the car (cut at the circle, edges not only vertices: a long wall that passes close
            # with both ends far away stays; a long wall's tail behind the car goes, and no vertex gets near the viewer's 1000 m limit)
            clipped = _clip_poly(e, ch["closed"], R)
            if clipped is None:
                continue
            e, closed = clipped
            nearest = float(_seg_dist(np.zeros((1, 2)), *self._edges(e, closed)).min())
            items.append((nearest, ch, e, closed))
        items.sort(key=lambda t: (t[0], t[1]["id"]))
        out = []
        for _, ch, e, closed in items[:c.max_structs]:
            if len(e) > c.max_verts:
                eps = c.simplify
                while len(e) > c.max_verts and eps < 5.0:
                    eps *= 1.6
                    e = _simplify(e, eps, closed)
                e = e[:c.max_verts]
            pts = [[round(float(x), 2), round(float(y), 2)] for x, y in e]
            it = {"id": int(ch["id"]), "h": round(min(max(ch["h"], 0.5), 60.0), 1), "pts": pts, "closed": bool(closed)}
            if not closed and abs(c.thickness - 0.4) > 1e-9:
                it["t"] = c.thickness
            out.append((it, e, closed))
        self._out = out
        return out

    def structures(self):
        return [it for it, _, _ in self._ego_chains()]

    def outline_distance(self, x, y):
        """Distance (m) from the ego-frame point (x, y) to the nearest published outline, or None when there is none (or on any error)."""
        try:
            ch = self._ego_chains()
            if not ch:
                return None
            if self._poly is None:
                a, b = zip(*[self._edges(e, cl) for _, e, cl in ch])
                self._poly = (np.vstack(a), np.vstack(b))
            return float(_seg_dist(np.array([[x, y]]), *self._poly).min())
        except Exception:
            return None

    def wall_distance(self, x, y, limit=6.0):
        """Distance (m) from the ego-frame point (x, y) to the nearest tall column (a cell whose returns reach up without a gap to min_top: wall, trunk, pole,
        a column of foliage) found by the last fit, or None when there is none within `limit` (or on any error). A tall box's own returns are such a column
        too: the grey gate leaves the slender ones (posts, poles, trunks) out of this rule."""
        try:
            if self._tall is None or not (math.isfinite(x) and math.isfinite(y)):
                return None
            X, Y, th = self.pose
            cs, sn = math.cos(th), math.sin(th)
            wx, wy = X + cs * x - sn * y, Y + sn * x + cs * y
            d = float(np.hypot(self._tall[0] - wx, self._tall[1] - wy).min())
            return d if d <= limit else None
        except Exception:
            return None

    def suppresses(self, det):
        c = self.cfg
        try:
            ch = self._ego_chains()
            if not ch:
                return False
            if self._poly is None:
                a, b = zip(*[self._edges(e, cl) for _, e, cl in ch])
                self._poly = (np.vstack(a), np.vstack(b))
            cls = det.cls
            if cls in STRUCT_VETO_CLASSES:
                lim = c.suppress_tree_dist if cls in ("tree", "bush") else c.suppress_dist
            elif cls in VEHICLE_CLASSES:
                lim = c.suppress_vehicle_dist
            else:
                return False
            if float(_seg_dist(np.array([[det.x, det.y]]), *self._poly).min()) <= lim:
                return True
            if cls in ("structure", "wall", "unknown") and det.axis is not None:   # a box whose edge lies on the outline is a piece of it too
                ca, sa = math.cos(det.axis), math.sin(det.axis)
                hu, hv = det.l / 2, det.w / 2
                loc = np.array([[-hu, -hv], [hu, -hv], [hu, hv], [-hu, hv], [0, -hv], [0, hv], [-hu, 0], [hu, 0]])
                pts = np.stack([det.x + ca * loc[:, 0] - sa * loc[:, 1], det.y + sa * loc[:, 0] + ca * loc[:, 1]], 1)
                return float(_seg_dist(pts, *self._poly).min()) <= c.suppress_edge
            return False
        except Exception:
            return False
