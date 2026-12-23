"""Tree crowns from foliage returns accumulated over time (numpy only, no I/O, deterministic).

    cm = CrownMap()
    cm.update(points_ego_xyz, dx, dy, dyaw, dt, dets)    # once per cloud frame (about 10 Hz); (dx, dy, dyaw, dt) = ego motion since the previous frame
    items = cm.ego_items()                               # published crowns in the ego frame of the last update: id, cls, x, y, axis, l, w, h
    keep = [d for d in dets if not cm.suppresses(d)]     # drop per-frame foliage boxes that lie on a published crown

WHAT IT DOES
  A single 10 Hz frame sees only part of a canopy, so the per-frame foliage cluster of lidar_objects changes shape and size with every view,
  merges neighbouring trees into one 7 - 12 m box, and gets a new tracker id every time its outline changes. This layer builds the picture the way
  structures.py does it for walls: from evidence collected over time in a frame fixed to the ground.

  1. EVIDENCE.  Returns 1.5 m and more above the local ground (lowest return per 2 m cell, +-0.3 m around z = 0, as lidar_objects.split_ground and
     structures.py) are accumulated in a ground-fixed 0.5 m grid as the raw 3-D moments (count, sums of x, y, z and of their products, the highest
     return). The grid is fixed to the ground (the ego motion is integrated from (dx, dy, dyaw)), follows the car in whole cells and is re-centred
     by one copy; counts decay with a time constant of 40 s (applied lazily, per cell). Returns inside the boxes of people, bicycles and cones found
     in this frame are ignored (a head is 1.5 - 1.9 m up). While the car turns faster than 0.45 rad/s frames are not added and after a turn of
     0.5 rad everything is forgotten (as structures.py: the odometry's timing errors rotate the old picture against the new one).
  2. FOLIAGE.  The moments of a cell's 3 x 3 neighbourhood (1.5 m) give the 3-D covariance of the returns there; foliage scatters in all three
     directions, a wall or a roof lies on a surface: scattering sqrt(l3 / l1) of the covariance eigenvalues (Weinmann et al., the same measure as
     lidar_objects.cluster_kind, but on returns of many frames from many views). Closed-form eigenvalues of the symmetric 3 x 3 matrices (Smith).
     Cells with enough returns and scattering >= `scatter_min` carry foliage mass = their own decayed return count.
  3. CROWNS.  The smoothed mass above `mass_min` is the canopy. Its distance transform (chamfer by repeated erosion, 4- and 8-neighbour in turn) is
     reduced to its h-maxima (a peak must stand `hmax` metres above the neck to the next one: Soille; reconstruction by geodesic dilation) = one
     marker per crown. The markers are grown over the canopy at the same speed (a watershed on a flat landscape = geodesic Voronoi): one region per
     crown. A region with an equivalent radius over `max_radius` (3.5 m), or an elongated strip (longer than 8 m, narrower than 4.5 m: a tree line
     or a hedge) is cut into pieces of about 20 m2 / `row_piece` metres (k-means on the cells, started along the long axis); a region with an
     equivalent radius under `min_radius` is not a crown (a sapling, a stray patch of foliage). The box of a crown is the extent of its cells
     along its principal axes; it is a 'tree' when its top is above `tree_top` (2.2 m, with hysteresis) and a 'bush' below.
  4. IDS AND HYSTERESIS.  Every fit's regions are matched to the crowns tracked before by the cells they share (one id grid, greedy by overlap), so
     a crown that is seen better keeps its id; a split gives the old id to the bigger part, a merge keeps the bigger old id. A crown is published
     after `confirm` fits, its centre only moves when the new centroid is more than `hold` metres away, its sides follow the new fit by half of the
     difference once that is over `size_dead` (the regions of one fit never overlap; sides that grow at once and shrink slowly did). A crown that is
     not found for more than `coast` fits is dropped.
  5. BOXES.  No side of a published box is longer than `max_side` (5 m; the centre and the area-based shrink are unchanged, so a crown is found where it
     was). The rectangles around
     two neighbouring regions overlap even though the regions share no cell (a rectangle is bigger than a round or bent region): after every fit the
     drawn boxes of overlapping neighbours are shrunk by 8 % per round until they overlap by less than `relief_frac` (12 %) of the smaller one, at most to
     55 % of their size (_relieve; the tracked sizes, which carry the hysteresis, are not changed). `scatter_min` was raised from 0.22 to 0.30 after
     boxes on a building facade were found with 0.22 (evaluation windows: see the study; the reference of the evaluation tool uses 0.3 too).
  6. STAGES.  A fit starts every `fit_every` frames and runs as a generator, one stage per frame (crop + decay + filter + scatter, mass, distance
     transform, h-maxima in batches of iterations, region growing in batches, statistics + split, tracking), so no frame pays for the whole fit.

  Published crowns go to the tracker as detections that carry their own ids (bridge_core.Det.local_id): the tracker keeps one track per crown, and
  the per-frame tree / bush boxes that lie on a published crown are removed first (suppresses()). The detections are static in the world; the tracker's
  own ground-fixed-anchor logic and the output hysteresis do the rest.

HONEST LIMITS: single-view evidence is thin beyond about 20 m, so far crowns are late and small; a foliage mass seen from one side only has a
  one-sided footprint until the car has passed it; evergreen walls of foliage on a facade can pass the scatter test where the facade is rough
  (balconies, climbing plants); a tall hedge between 1.5 and 2.2 m is a 'bush'; moving things are not accumulated well (their smear is a line
  with low scattering) but a long-standing crowd of people above 1.5 m could be. The crown split of a continuous tree line is arbitrary (a flat
  canopy has no neck): the pieces are about 4.5 m wide. Thresholds were set on the recordings of two campus runs (see docs); nothing ran on the
  vehicle, the Jetson or real ROS 2.

CREDITS (algorithms reimplemented here, no code copied; the shape of the code - ground-fixed grid, ego-motion advance and re-centring, stages
  spread over frames, hysteresis, id matching - follows this project's own bridge/structures.py):
  * scattering = s3 / s1 of the eigenvalues of the local covariance: M. Weinmann, B. Jutzi, C. Mallet, "Semantic 3D scene interpretation: a
    framework combining optimal neighborhood size selection with relevant features", ISPRS Annals II-3, 2014, 181-188 (the project's lidar_objects.py
    cites the same features); closed-form eigenvalues of a symmetric 3 x 3 matrix: O. K. Smith, "Eigenvalues of a symmetric 3 x 3 matrix",
    Communications of the ACM 4(4), 1961, p. 168.
  * h-maxima and reconstruction by dilation: L. Vincent, "Morphological grayscale reconstruction in image analysis: applications and efficient
    algorithms", IEEE Transactions on Image Processing 2(2), 1993; P. Soille, "Morphological Image Analysis: Principles and Applications",
    Springer, 1999; watershed segmentation from markers: S. Beucher, C. Lantuejoul, "Use of watersheds in contour detection", 1979 (here as a
    geodesic Voronoi of the markers, which is the watershed on a flat landscape). Chamfer distance by iterated erosion: G. Borgefors, "Distance
    transformations in digital images", Computer Vision, Graphics and Image Processing 34, 1986 (4- / 8-neighbour in turn = octagonal distance).
  * crown separation by h-maxima of a distance transform with a radius prior is also what the offline evaluation reference of this project's tree
    study uses; k-means (Lloyd 1982) for the pieces.
  * overlapping boxes are intersected by polygon clipping: I. E. Sutherland, G. W. Hodgman, "Reentrant polygon clipping", Communications of the ACM
    17(1), 1974, 32-42.
  (Citations were written from memory and not verified against the publishers' pages in this session.)

COST: see COST in the final report of the study; measured with tests/ replays, per frame (mean / p99 / worst) in the docs and the study.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

EXCLUDE_CLASSES = frozenset(("pedestrian", "bicycle", "cone"))   # their returns are not crown evidence (heads and arms are 1.5 - 1.9 m up)
VEHICLE_CLASSES = frozenset(("car", "suv", "van", "truck", "bus"))
FOLIAGE_CLASSES = frozenset(("tree", "bush"))
NCH = 13   # grid channels: 0 count, 1-3 sums of x, y, z, 4-9 sums of xx, xy, xz, yy, yz, zz, 10 time of the last update, 11 highest return, 12 unused


@dataclass
class CrownCfg:
    # ---- range and heights (heights are above the local ground)
    max_range: float = 30.0      # m: evidence from returns this near to the car; published crowns up to this far
    h_min: float = 1.5           # m: returns below this are not crown evidence (people, hedges, shrubs, cars)
    h_max: float = 9.0
    ground_cell: float = 2.0
    ground_clip: float = 0.3
    # ---- ground-fixed evidence grid
    cell: float = 0.5            # m
    grid_pad: float = 4.0        # m: the grid reaches this far beyond max_range at every moment
    grid_slack: float = 20.0     # m the car may drive (per side) before the grid is re-centred
    tau: float = 40.0            # s: time constant of the evidence
    count_cap: float = 150.0     # decayed returns per cell are capped (a long stop does not make a cell impossible to contradict)
    box_margin: float = 0.3      # m: boxes of people / bicycles / cones are grown by this before their returns are ignored
    # ---- foliage test
    nb_min: float = 10.0         # decayed returns in the 3 x 3 cell neighbourhood that the scatter test needs
    scatter_min: float = 0.30    # sqrt(l3 / l1) of the neighbourhood's covariance: at or above this = foliage
    mass_min: float = 1.6        # smoothed decayed foliage returns per cell that make canopy
    # ---- crowns
    hmax: float = 0.6            # m: depth of the h-maxima on the distance transform (a neck narrower by less than this is no neck)
    min_radius: float = 1.0      # m: equivalent radius under this = not a crown
    max_radius: float = 3.5      # m: over this = several crowns
    piece_area: float = 19.6     # m2: a region cut by area is cut into pieces of about this area (pi * 2.5^2)
    row_len: float = 8.0         # m: longer and narrower than row_width = a strip (tree line, hedge): cut along its length
    row_width: float = 4.5       # m
    row_piece: float = 5.0       # m: length of the pieces of a strip
    tree_top: tuple = (2.0, 2.4)  # m: a crown whose top is below the first is a bush, above the second a tree (between: as before)
    grow_iter: int = 28          # iterations of the region growing (cells): the farthest a cell can be from its marker
    recon_iter: int = 64         # iterations of the h-maxima reconstruction (a strip longer than this is cut into more markers)
    dist_iter: int = 14          # erosion steps of the distance transform (7 m)
    iters_per_stage: int = 16    # iterations of the two loops above run per frame
    # ---- fitting schedule and tracking
    fit_every: int = 6           # frames between two fit starts (a fit runs for several frames)
    fit_first: int = 3           # ... while no crown is published
    confirm: int = 2             # fits that must have found a crown before it is published
    coast: int = 3               # fits a published crown is kept without being found
    hold: float = 0.25           # m: a crown's centre moves only when the new centroid is farther than this away
    move_gain: float = 0.5
    size_dead: float = 0.2       # m: a side only follows the new fit when it differs by more than this ...
    size_gain: float = 0.5       # ... and then by this share of the difference
    match_frac: float = 0.25     # a region takes over a tracked crown's id when it holds this share of the smaller of the two (by cells)
    max_crowns: int = 120
    relief_frac: float = 0.12    # two neighbouring crowns' boxes overlapping by more than this share of the smaller one are both shrunk (see _relieve); 0 = off
    relief_min: float = 0.55     # ... by at most to this share of their size
    max_side: float = 5.0        # m: no crown box is longer or wider than this (its centre, hence the match with the real crown, is unchanged)
    window: float = 1.3          # tracked crowns farther than window x max_range from the car are dropped
    # ---- walls (outlines of the structures layer, when it is on)
    wall_margin: float = 3.0     # m: foliage evidence this near to a building outline is not a crown (a rough facade scatters like foliage; 1.0 left boxes on facades, 3.0 took 1.9 points of box area off the walls)
    wall_mem: float = 120.0      # s: an outline cell blocks crowns this long after it was last published
    # ---- detections
    suppress_frac: float = 0.15  # a per-frame tree / bush box with at least this share of its area on published crown cells is not tracked
    suppress_margin: float = 1.0 # m: the published crowns are grown by this for that test
    suppress_vehicles: bool = True    # also drop vehicle-class boxes that lie mostly on published crowns (a hedge or a trunk row read as a car / truck)
    suppress_vehicle_frac: float = 0.5
    max_turn_rate: float = 0.45  # rad/s
    turn_hold: float = 0.2
    turn_drop: float = 0.5
    max_step: float = 8.0


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------------------------------------- small numpy helpers


def box3(a):
    """3 x 3 sum filter over the last two axes (zero outside), as two passes of three."""
    v = a.copy()
    v[..., 1:, :] += a[..., :-1, :]
    v[..., :-1, :] += a[..., 1:, :]
    o = v.copy()
    o[..., :, 1:] += v[..., :, :-1]
    o[..., :, :-1] += v[..., :, 1:]
    return o


def smooth3(a):
    """Binomial 3 x 3 smoothing [1 2 1] x [1 2 1] / 16 (zero outside)."""
    p = np.pad(a, 1)
    h, w = a.shape
    r = p[:, 0:w] + 2 * p[:, 1:w + 1] + p[:, 2:w + 2]
    return (r[0:h] + 2 * r[1:h + 1] + r[2:h + 2]) / 16.0


def _vmax(a):
    o = a.copy()
    np.maximum(o[1:], a[:-1], out=o[1:])
    np.maximum(o[:-1], a[1:], out=o[:-1])
    return o


def _hmax(a):
    o = a.copy()
    np.maximum(o[:, 1:], a[:, :-1], out=o[:, 1:])
    np.maximum(o[:, :-1], a[:, 1:], out=o[:, :-1])
    return o


def max3(a, diag=True):
    """Maximum over the 3 x 3 (diag) or the plus-shaped neighbourhood (cells outside count as -infinity)."""
    return _hmax(_vmax(a)) if diag else np.maximum(_vmax(a), _hmax(a))


def min3(mask, diag=True):
    """Binary erosion with the 3 x 3 (diag) or the plus-shaped element (cells outside count as False)."""
    v = mask.copy()
    v[1:] &= mask[:-1]
    v[:-1] &= mask[1:]
    v[0] = False
    v[-1] = False
    hz = mask.copy()
    hz[:, 1:] &= mask[:, :-1]
    hz[:, :-1] &= mask[:, 1:]
    hz[:, 0] = False
    hz[:, -1] = False
    if not diag:
        return v & hz
    o = v.copy()
    o[:, 1:] &= v[:, :-1]
    o[:, :-1] &= v[:, 1:]
    o[:, 0] = False
    o[:, -1] = False
    return o


def sym3_eig_extremes(a11, a22, a33, a12, a13, a23):
    """Largest and smallest eigenvalue of symmetric 3 x 3 matrices (arrays), closed form (Smith 1961)."""
    p1 = a12 * a12 + a13 * a13 + a23 * a23
    q = (a11 + a22 + a33) / 3.0
    p2 = (a11 - q) ** 2 + (a22 - q) ** 2 + (a33 - q) ** 2 + 2.0 * p1
    p = np.sqrt(p2 / 6.0)
    safe = np.where(p > 1e-12, p, 1.0)
    b11, b22, b33 = (a11 - q) / safe, (a22 - q) / safe, (a33 - q) / safe
    b12, b13, b23 = a12 / safe, a13 / safe, a23 / safe
    det = b11 * (b22 * b33 - b23 * b23) - b12 * (b12 * b33 - b23 * b13) + b13 * (b12 * b23 - b22 * b13)
    r = np.clip(det / 2.0, -1.0, 1.0)
    phi = np.arccos(r) / 3.0
    e1 = q + 2.0 * p * np.cos(phi)
    e3 = q + 2.0 * p * np.cos(phi + 2.0 * math.pi / 3.0)
    iso = p <= 1e-12
    return np.where(iso, q, e1), np.where(iso, q, e3)


def _rect_corners(cx, cy, yaw, l, w):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + a * c * l / 2 - b * s * w / 2, cy + a * s * l / 2 + b * c * w / 2) for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1))]


def _clip_area(poly, clip):
    """Area of the intersection of two convex counter-clockwise polygons (Sutherland-Hodgman, 1974)."""
    out = poly
    for k in range(len(clip)):
        a, b = clip[k], clip[(k + 1) % len(clip)]
        inp, out = out, []
        if not inp:
            return 0.0
        side = lambda p: (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        for i in range(len(inp)):
            p, q = inp[i], inp[(i + 1) % len(inp)]
            sp, sq = side(p), side(q)
            if sp >= 0:
                out.append(p)
            if (sp >= 0) != (sq >= 0):
                t = sp / (sp - sq)
                out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    if len(out) < 3:
        return 0.0
    return 0.5 * abs(sum(out[i][0] * out[(i + 1) % len(out)][1] - out[(i + 1) % len(out)][0] * out[i][1] for i in range(len(out))))


def _relieve(regs, frac, floor):
    """The regions of one fit never share a cell, but the rectangles drawn around neighbouring regions overlap (a rectangle is bigger than a round or
    bent region): every pair that overlaps by more than `frac` of the smaller one is shrunk by 8 % per round, both boxes, at most to `floor` of their size."""
    n = len(regs)
    if n < 2 or frac <= 0:
        return
    base = [(r["l"], r["w"]) for r in regs]
    for _ in range(8):
        hit = set()
        cx = np.array([r["cx"] for r in regs])
        cy = np.array([r["cy"] for r in regs])
        rad = 0.5 * np.hypot([r["l"] for r in regs], [r["w"] for r in regs])
        near = np.hypot(cx[:, None] - cx[None, :], cy[:, None] - cy[None, :]) <= rad[:, None] + rad[None, :]
        for i, j in zip(*np.nonzero(np.triu(near, 1))):
            i, j = int(i), int(j)
            a, b = regs[i], regs[j]
            inter = _clip_area(_rect_corners(a["cx"], a["cy"], a["yaw"], a["l"], a["w"]), _rect_corners(b["cx"], b["cy"], b["yaw"], b["l"], b["w"]))
            if inter > frac * min(a["l"] * a["w"], b["l"] * b["w"]):
                hit.update((i, j))
        if not hit:
            return
        for i in hit:
            regs[i]["l"] = max(regs[i]["l"] * 0.92, base[i][0] * floor)
            regs[i]["w"] = max(regs[i]["w"] * 0.92, base[i][1] * floor)


def _split_cells(xy, k, axis, iters=6):
    """k-means (Lloyd) on cell centres xy (n, 2), started at k quantiles along `axis` (unit vector). -> labels 0..k-1."""
    u = xy @ axis
    order = np.argsort(u, kind="stable")
    cen = xy[order[((np.arange(k) + 0.5) / k * len(xy)).astype(int)]]
    lab = np.zeros(len(xy), np.int64)
    for _ in range(iters):
        d = ((xy[:, None, :] - cen[None]) ** 2).sum(2)
        lab = d.argmin(1)
        for j in range(k):
            m = lab == j
            if m.any():
                cen[j] = xy[m].mean(0)
    return lab


class CrownMap:
    def __init__(self, cfg: CrownCfg | None = None):
        self.cfg = cfg or CrownCfg()
        self._next_id = 0                 # crown ids are never reused, not even after a reset
        self.reset()

    # ------------------------------------------------------------------------------------------ state
    def reset(self):
        c = self.cfg
        self._m = int(math.ceil((c.max_range + c.grid_pad) / c.cell))
        n = 2 * (self._m + int(math.ceil(c.grid_slack / c.cell)))
        self._n = n
        self.A = np.zeros((NCH, n, n), np.float64)
        self.idgrid = np.zeros((n, n), np.int32)      # id of the tracked crown whose cells these are (0 = none)
        self.pubgrid = np.zeros((n, n), bool)         # cells of published crowns, grown by suppress_margin
        self.wallT = np.full((n, n), -1e9, np.float32)   # time at which a building outline last ran through the cell
        self.i0 = self.j0 = 0
        self.pose = [0.0, 0.0, 0.0]
        self.t = 0.0
        self.frame = 0
        self.started = False
        self.crowns: list[dict] = []                  # tracked crowns (W frame): see _track
        self._job = None
        self._since = 0
        self._turn_hold = 0.0
        self._turn_acc = 0.0
        self._mark = np.zeros(0, bool)
        self._ego = None                              # cached ego_items()
        self.debug = None                             # set to a list: every fit appends its arrays (diagnostics for the study's plots only)
        self._fol = None                              # (foliage returns per cell of the last fit, absolute cell index of its corner): foliage_near()

    def _forget(self):
        self.A[:] = 0.0
        self.idgrid[:] = 0
        self.pubgrid[:] = False
        self.wallT[:] = -1e9
        self.crowns = []
        self._job = None
        self._since = 0
        self._ego = None
        self._fol = None

    # ------------------------------------------------------------------------------------------ update
    def update(self, p_ego_xyz, dx, dy, dyaw, dt, dets=None, walls=None):
        """walls (optional): building outlines in the ego frame of THIS frame, a list of (m, 2) arrays (open polylines; a ring has its first vertex repeated)."""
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
        self._ego = None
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
            if walls and self.frame % 4 == 0:
                self._mark_walls(walls)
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
        os_i, os_j = max(di, 0), max(dj, 0)
        ns_i, ns_j = max(-di, 0), max(-dj, 0)
        w, h = n - abs(di), n - abs(dj)
        newA, newid, newpub = np.zeros_like(self.A), np.zeros_like(self.idgrid), np.zeros_like(self.pubgrid)
        newwall = np.full_like(self.wallT, -1e9)
        if w > 0 and h > 0:
            newA[:, ns_i:ns_i + w, ns_j:ns_j + h] = self.A[:, os_i:os_i + w, os_j:os_j + h]
            newid[ns_i:ns_i + w, ns_j:ns_j + h] = self.idgrid[os_i:os_i + w, os_j:os_j + h]
            newpub[ns_i:ns_i + w, ns_j:ns_j + h] = self.pubgrid[os_i:os_i + w, os_j:os_j + h]
            newwall[ns_i:ns_i + w, ns_j:ns_j + h] = self.wallT[os_i:os_i + w, os_j:os_j + h]
        self.A, self.idgrid, self.pubgrid, self.wallT, self.i0, self.j0 = newA, newid, newpub, newwall, ni, nj
        self._job = None     # a running fit was cropped from the old grid: start again
        self._since = 0

    # ------------------------------------------------------------------------------------------ evidence
    def _accumulate(self, p, dets):
        c = self.cfg
        n = self._n
        gc = c.ground_cell
        gh = int(math.ceil(c.max_range / gc)) + 1
        gi = np.clip(np.floor(p[:, 0] / gc).astype(np.int64) + gh, 0, 2 * gh - 1)
        gj = np.clip(np.floor(p[:, 1] / gc).astype(np.int64) + gh, 0, 2 * gh - 1)
        gk = gi * (2 * gh) + gj
        low = p[:, 2] < c.ground_clip
        minz = np.full(4 * gh * gh, c.ground_clip)
        np.minimum.at(minz, gk[low], p[low, 2])
        rel = p[:, 2] - np.maximum(minz[gk], -c.ground_clip)
        cand = (rel >= c.h_min) & (rel < c.h_max)
        if not cand.any():
            return
        pc, rc = p[cand], rel[cand]
        if dets:
            keep = ~self._in_boxes(pc, dets)
            pc, rc = pc[keep], rc[keep]
            if not len(pc):
                return
        X, Y, th = self.pose
        cs, sn = math.cos(th), math.sin(th)
        wx = X + cs * pc[:, 0] - sn * pc[:, 1]
        wy = Y + sn * pc[:, 0] + cs * pc[:, 1]
        ci = np.floor(wx / c.cell).astype(np.int64) - self.i0
        cj = np.floor(wy / c.cell).astype(np.int64) - self.j0
        inside = (ci >= 0) & (ci < n) & (cj >= 0) & (cj < n)
        if not inside.any():
            return
        wx, wy, rc, ci, cj = wx[inside], wy[inside], rc[inside], ci[inside], cj[inside]
        uk, inv = np.unique(ci * n + cj, return_inverse=True)
        m = len(uk)
        bc = np.bincount
        S = np.stack([bc(inv, minlength=m).astype(np.float64), bc(inv, wx, m), bc(inv, wy, m), bc(inv, rc, m),
                      bc(inv, wx * wx, m), bc(inv, wx * wy, m), bc(inv, wx * rc, m), bc(inv, wy * wy, m), bc(inv, wy * rc, m), bc(inv, rc * rc, m)])
        A = self.A.reshape(NCH, -1)
        G = A[:, uk]
        fac = np.exp(-(self.t - G[10]) / c.tau)
        old_n = G[0] * fac
        top = np.zeros(m)
        np.maximum.at(top, inv, rc)
        G[:10] = G[:10] * fac + S
        sc = np.minimum(1.0, c.count_cap / np.maximum(G[0], 1e-9))
        G[:10] *= sc
        G[11] = np.maximum(np.where(old_n < 0.5, 0.0, G[11]), top)
        G[10] = self.t
        A[:, uk] = G

    def _mark_walls(self, walls):
        """Write the time into the cells that the building outlines run through (sampled every quarter of a cell)."""
        c = self.cfg
        X, Y, th = self.pose
        cs, sn = math.cos(th), math.sin(th)
        n = self._n
        for e in walls:
            e = np.asarray(e, np.float64).reshape(-1, 2)
            if len(e) < 2 or not np.isfinite(e).all():
                continue
            a, b = e[:-1], e[1:]
            ln = np.hypot(*(b - a).T)
            k = np.maximum(1, np.ceil(ln / (c.cell * 0.5)).astype(int))
            seg = np.repeat(np.arange(len(a)), k)
            f = (np.arange(len(seg)) - np.repeat(np.cumsum(k) - k, k)) / np.repeat(k, k)
            q = a[seg] + (b[seg] - a[seg]) * f[:, None]
            wx = X + cs * q[:, 0] - sn * q[:, 1]
            wy = Y + sn * q[:, 0] + cs * q[:, 1]
            ci = np.floor(wx / c.cell).astype(np.int64) - self.i0
            cj = np.floor(wy / c.cell).astype(np.int64) - self.j0
            ok = (ci >= 0) & (ci < n) & (cj >= 0) & (cj < n)
            self.wallT[ci[ok], cj[ok]] = self.t

    def _in_boxes(self, p, dets):
        c = self.cfg
        hit = np.zeros(len(p), bool)
        px, py = p[:, 0], p[:, 1]
        for d in dets:
            if d.cls not in EXCLUDE_CLASSES:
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

    # ------------------------------------------------------------------------------------------ fit (in stages)
    def _advance_fit(self):
        if not self.started:
            return
        c = self.cfg
        self._since += 1
        if self._job is None and self._since >= (c.fit_every if self._any_shown() else c.fit_first):
            self._since = 0
            self._job = self._fit_job()
        if self._job is not None:
            try:
                next(self._job)
            except StopIteration:
                self._job = None

    def _any_shown(self):
        return any(k["shown"] for k in self.crowns)

    def _fit_job(self):
        c = self.cfg
        n = self._n
        X, Y, th = self.pose
        ei = int(math.floor(X / c.cell)) - self.i0
        ej = int(math.floor(Y / c.cell)) - self.j0
        R = int(c.max_range / c.cell) + 2
        i1, i2 = max(ei - R, 0), min(ei + R + 1, n)
        j1, j2 = max(ej - R, 0), min(ej + R + 1, n)
        gi0, gj0 = self.i0 + i1, self.j0 + j1           # absolute cell index of the crop's corner
        t_fit = self.t
        # ---- stage 1: decay, 3 x 3 neighbourhood moments, scatter -> foliage returns per cell
        sub = self.A[:, i1:i2, j1:j2]
        fac = np.exp(-(t_fit - sub[10]) / c.tau) * (sub[0] > 0)
        M = sub[:10] * fac
        top = np.where(M[0] >= 0.5, sub[11], 0.0)
        F = box3(M)
        Nf = F[0]
        ok = Nf >= c.nb_min
        fol = np.zeros(Nf.shape)
        scm = np.zeros(Nf.shape)
        if ok.any():
            f = F[:, ok]
            nn = f[0]
            mx, my, mz = f[1] / nn, f[2] / nn, f[3] / nn
            cxx, cxy, cxz = f[4] / nn - mx * mx, f[5] / nn - mx * my, f[6] / nn - mx * mz
            cyy, cyz, czz = f[7] / nn - my * my, f[8] / nn - my * mz, f[9] / nn - mz * mz
            l1, l3 = sym3_eig_extremes(cxx, cyy, czz, cxy, cxz, cyz)
            scat = np.sqrt(np.maximum(l3, 0.0) / np.maximum(l1, 1e-9))
            fol[ok] = M[0][ok] * (scat >= c.scatter_min)
            scm[ok] = scat
        # circle of max_range around the car (evidence beyond it is cut by the point filter: an edge effect)
        ii, jj = np.meshgrid(np.arange(i1, i2), np.arange(j1, j2), indexing="ij")
        near = ((ii - ei) ** 2 + (jj - ej) ** 2) * c.cell ** 2 <= c.max_range ** 2
        fol *= near
        wall = (t_fit - self.wallT[i1:i2, j1:j2]) < c.wall_mem
        if wall.any():
            wm = wall.astype(np.float32)
            for _ in range(int(round(c.wall_margin / c.cell))):
                wm = max3(wm)
            fol *= (wm <= 0.5)
        self._fol = (fol.astype(np.float32), gi0, gj0)
        yield
        # ---- stage 2: mass (and from here on only the bounding box of the canopy is worked on)
        sm = smooth3(fol)
        mass = sm >= c.mass_min
        mass &= box3(mass.astype(np.float32)) >= 3.5          # a cell needs at least 2 neighbours (3.5 = itself + 3 with float rounding margin)
        if mass.sum() < 3:
            yield from self._finish([], np.zeros(0, np.int64), np.zeros(0, np.int64), np.zeros(0, np.int64), gi0, gj0, t_fit)
            return
        rows, cols = np.flatnonzero(mass.any(1)), np.flatnonzero(mass.any(0))
        b0, b1 = max(int(rows[0]) - 1, 0), max(int(cols[0]) - 1, 0)
        mass = mass[b0:int(rows[-1]) + 2, b1:int(cols[-1]) + 2]
        top = top[b0:b0 + mass.shape[0], b1:b1 + mass.shape[1]]
        gi0, gj0 = gi0 + b0, gj0 + b1
        yield
        # ---- stage 3: distance transform by erosion (octagonal), smoothed, in metres
        dist = np.zeros(mass.shape, np.float32)
        cur = mass.copy()
        for k in range(c.dist_iter):
            dist += cur
            cur = min3(cur, diag=bool(k % 2))
            if not cur.any():
                break
        dist = (smooth3(dist) * c.cell).astype(np.float32)
        yield
        # ---- stage 4: h-maxima by reconstruction (geodesic dilation) in batches
        g = dist - np.float32(c.hmax)
        for it in range(c.recon_iter):
            ng = np.minimum(max3(g), dist)
            if np.array_equal(ng, g):
                break
            g = ng
            if it % c.iters_per_stage == c.iters_per_stage - 1:
                yield
        mk = mass & ((dist - g) >= c.hmax - 1e-4)
        lab = self._label_markers(mk)
        yield
        # ---- stage 5: grow the markers over the canopy (geodesic Voronoi: the larger label wins a tie)
        lab = lab.astype(np.int16) if int(lab.max()) < 32000 else lab
        free = mass & (lab == 0)
        for it in range(c.grow_iter):
            if not free.any():
                break
            nb = max3(lab, diag=bool(it % 2))
            take = free & (nb > 0)
            if not take.any():
                if it % 2:
                    break
                continue
            lab = np.where(take, nb, lab)
            free &= ~take
            if it % c.iters_per_stage == c.iters_per_stage - 1:
                yield
        yield
        # ---- stage 6: regions (statistics, the radius prior and the strip rule) in a few frames
        regs, fi, fj, fr = yield from self._regions(lab, top, gi0, gj0)
        if self.debug is not None:
            fl = np.zeros(lab.shape, np.int32)
            fl[fi, fj] = fr + 1
            self.debug.append({"t": t_fit, "gi0": gi0, "gj0": gj0, "scat": scm, "fol": fol, "mass": mass, "dist": dist, "lab": lab, "fl": fl, "top": top, "cnt": M[0],
                               "pose": list(self.pose), "regions": regs, "crop": (i1, j1)})
        yield from self._finish(regs, fi + gi0 - self.i0, fj + gj0 - self.j0, fr, gi0, gj0, t_fit)

    @staticmethod
    def _label_markers(mk):
        """Connected components of the marker cells (8-neighbour) by min-label propagation (plateaus are small)."""
        lab = np.zeros(mk.shape, np.int32)
        idx = np.flatnonzero(mk)
        if not len(idx):
            return lab
        lab.ravel()[idx] = idx + 1
        for _ in range(60):
            m = max3(np.where(mk, -lab.astype(np.float64), -1e9))        # max of -label = min of label
            new = np.where(mk, np.minimum(lab, (-m).astype(np.int64)).astype(np.int32), 0)
            if np.array_equal(new, lab):
                break
            lab = new
        u, inv = np.unique(lab[mk], return_inverse=True)
        out = np.zeros(mk.shape, np.int32)
        out[mk] = inv + 1
        return out

    def _regions(self, lab, top, gi0, gj0):
        """(generator) Statistics per region. Regions that are neither too big nor strips are measured for all regions at once (bincount / reduceat);
        the few that are cut (radius prior, strip rule) are measured one by one, a few per frame. -> (list of region dicts, cell rows, cell columns,
        region index of every cell), cells in the coordinates of `lab`."""
        c = self.cfg
        cell = c.cell
        ci, cj = np.nonzero(lab)
        none = np.zeros(0, np.int64)
        if not len(ci):
            return [], none, none, none
        rl = lab[ci, cj].astype(np.int64)
        order = np.argsort(rl, kind="stable")
        ci, cj, rl = ci[order], cj[order], rl[order]
        nlab = int(rl[-1])
        cnt = np.bincount(rl, minlength=nlab + 1).astype(np.float64)
        has = cnt > 0
        x = (ci + gi0 + 0.5) * cell
        y = (cj + gj0 + 0.5) * cell
        sx, sy = np.bincount(rl, x, nlab + 1), np.bincount(rl, y, nlab + 1)
        safe = np.maximum(cnt, 1.0)
        mx, my = sx / safe, sy / safe
        cxx = np.bincount(rl, x * x, nlab + 1) / safe - mx * mx
        cyy = np.bincount(rl, y * y, nlab + 1) / safe - my * my
        cxy = np.bincount(rl, x * y, nlab + 1) / safe - mx * my
        disc = np.sqrt(((cxx - cyy) / 2) ** 2 + cxy ** 2)
        ev1, ev0 = (cxx + cyy) / 2 + disc, np.maximum((cxx + cyy) / 2 - disc, 0.0)
        major, minor = 4 * np.sqrt(np.maximum(ev1, 1e-6)), 4 * np.sqrt(np.maximum(ev0, 1e-6))
        ang = 0.5 * np.arctan2(2 * cxy, cxx - cyy)
        area = cnt * cell * cell
        r_eq = np.sqrt(area / math.pi)
        strip = (major > c.row_len) & (minor < c.row_width)
        slow = has & (cnt >= 3) & (strip | (r_eq > c.max_radius))
        fast = has & (cnt >= 3) & ~slow & (area >= math.pi * c.min_radius ** 2)
        starts = np.r_[0, np.cumsum(cnt)[:-1]].astype(np.int64)      # start of region k's cells (region 0 has none)
        ca, sa = np.cos(ang)[rl], np.sin(ang)[rl]
        u = (x - mx[rl]) * ca + (y - my[rl]) * sa
        v = -(x - mx[rl]) * sa + (y - my[rl]) * ca
        ne = np.flatnonzero(has)
        st = starts[ne]
        umax, umin = np.maximum.reduceat(u, st), np.minimum.reduceat(u, st)
        vmax, vmin = np.maximum.reduceat(v, st), np.minimum.reduceat(v, st)
        U1, U0, V1, V0 = (np.zeros(nlab + 1) for _ in range(4))
        U1[ne], U0[ne], V1[ne], V0[ne] = umax, umin, vmax, vmin
        # 90th percentile of the cells' tops per region (cells with a top of 0 have none)
        tp = top[ci, cj].astype(np.float64)
        o2 = np.lexsort((tp, rl))
        tps = tp[o2]
        pos = starts + np.floor(0.9 * (cnt - 1)).astype(np.int64)
        p90 = tps[np.clip(pos, 0, len(tps) - 1)]
        regs, out_i, out_j, out_r = [], [], [], []
        for k in np.flatnonzero(fast):
            l, w = U1[k] - U0[k] + cell, V1[k] - V0[k] + cell
            mu, mv = (U1[k] + U0[k]) / 2, (V1[k] + V0[k]) / 2
            a_k = float(ang[k])
            ax, ay = math.cos(a_k), math.sin(a_k)
            cx, cy = mx[k] + mu * ax - mv * ay, my[k] + mu * ay + mv * ax
            if w > l:
                l, w, a_k = w, l, a_k + math.pi / 2
            sh = math.sqrt(min(1.0, area[k] / (l * w)))
            regs.append({"cx": float(cx), "cy": float(cy), "yaw": a_k % math.pi, "l": float(min(l * sh, c.max_side)), "w": float(min(w * sh, c.max_side)),
                         "h": float(p90[k]) if p90[k] > 0 else c.h_min, "ncells": int(cnt[k])})
        fast_idx = np.flatnonzero(fast)
        if len(fast_idx):
            ridx = np.full(nlab + 1, -1, np.int64)
            ridx[fast_idx] = np.arange(len(fast_idx))
            m_ = ridx[rl] >= 0
            out_i.append(ci[m_]); out_j.append(cj[m_]); out_r.append(ridx[rl][m_])
        yield
        done = 0
        for k in np.flatnonzero(slow):
            a, b = int(starts[k]), int(starts[k] + cnt[k])
            xy = np.stack([x[a:b], y[a:b]], 1)
            axis = np.array([math.cos(ang[k]), math.sin(ang[k])])
            if strip[k]:
                kk = max(2, int(math.ceil(major[k] / c.row_piece)))
            else:
                kk = max(2, int(round(area[k] / c.piece_area)))
            lb = _split_cells(xy, kk, axis)
            for j in range(kk):
                q = np.flatnonzero(lb == j)
                if len(q) * cell * cell < math.pi * c.min_radius ** 2:
                    continue
                reg = self._measure(xy[q], top[ci[a:b][q], cj[a:b][q]])
                regs.append(reg)
                out_i.append(ci[a:b][q]); out_j.append(cj[a:b][q]); out_r.append(np.full(len(q), len(regs) - 1, np.int64))
            done += 1
            if done % 2 == 0:
                yield
        if not regs:
            return [], none, none, none
        return regs, np.concatenate(out_i), np.concatenate(out_j), np.concatenate(out_r)

    def _measure(self, xy, tops):
        """One (cut) region: centre, axis, box, top. xy = its cell centres (W metres)."""
        c = self.cfg
        cen = xy.mean(0)
        cov = np.cov(xy.T) if len(xy) > 3 else np.eye(2) * 0.01
        ev, evec = np.linalg.eigh(cov)
        ax = evec[:, 1]
        yaw = math.atan2(ax[1], ax[0]) % math.pi
        u = (xy - cen) @ ax
        v = (xy - cen) @ np.array([-ax[1], ax[0]])
        l, w = float(u.max() - u.min()) + c.cell, float(v.max() - v.min()) + c.cell
        area = len(xy) * c.cell * c.cell
        sh = math.sqrt(min(1.0, area / (l * w)))
        mid_u, mid_v = float(u.max() + u.min()) / 2, float(v.max() + v.min()) / 2
        cx = cen[0] + mid_u * ax[0] - mid_v * ax[1]
        cy = cen[1] + mid_u * ax[1] + mid_v * ax[0]
        if w > l:
            l, w, yaw = w, l, (yaw + math.pi / 2) % math.pi
        hs = tops[tops > 0]
        h = float(np.percentile(hs, 90)) if len(hs) else c.h_min
        return {"cx": float(cx), "cy": float(cy), "yaw": yaw, "l": min(l * sh, c.max_side), "w": min(w * sh, c.max_side), "h": h, "ncells": len(xy)}

    # ------------------------------------------------------------------------------------------ tracking
    def _finish(self, regs, fi, fj, fr, gi0, gj0, t_fit):
        """The last stage: match the fit's regions to the tracked crowns (by shared cells), apply the hysteresis, rebuild the id / publish grids.
        fi, fj: the regions' cells in the CURRENT grid's indices; fr: region index of every cell."""
        c = self.cfg
        n = self._n
        by_id = {k["id"]: k for k in self.crowns}
        ok = (fi >= 0) & (fi < n) & (fj >= 0) & (fj < n)
        fi, fj, fr = fi[ok], fj[ok], fr[ok]
        nreg = len(regs)
        taken_r, taken_o = {}, set()
        covered = {}                                   # old crown id -> cells that this fit's regions now cover
        if nreg and len(fi):
            olds = self.idgrid[fi, fj].astype(np.int64)
            has = olds > 0
            if has.any():
                M = int(self._next_id) + 2
                oc = np.bincount(olds[has], minlength=M)
                covered = {int(i): int(oc[i]) for i in np.flatnonzero(oc)}
                keys, cnts = np.unique(fr[has] * M + olds[has], return_counts=True)
                rcount = np.bincount(fr, minlength=nreg)
                pairs = []
                for key, k_ in zip(keys.tolist(), cnts.tolist()):
                    ri, oid = divmod(key, M)
                    old = by_id.get(oid)
                    if old is not None:
                        pairs.append((k_ / max(1, min(int(rcount[ri]), old["ncells"])), k_, ri, oid))
                pairs.sort(key=lambda q: (-q[1], q[2], q[3]))
                for frac, k_, ri, oid in pairs:
                    if ri in taken_r or oid in taken_o or frac < c.match_frac:
                        continue
                    taken_r[ri] = oid
                    taken_o.add(oid)
        center = (self.pose[0], self.pose[1])
        seen_ids = set()
        crown_of = np.zeros(nreg, np.int64)
        for ri, rg in enumerate(regs):
            oid = taken_r.get(ri)
            if oid is None:
                self._next_id += 1
                crown = {"id": self._next_id, "cx": rg["cx"], "cy": rg["cy"], "yaw": rg["yaw"], "l": rg["l"], "w": rg["w"], "h": rg["h"],
                         "hits": 1, "miss": 0, "shown": c.confirm <= 1, "cls": None, "ncells": rg["ncells"]}
                self.crowns.append(crown)
            else:
                crown = by_id[oid]
                self._update_crown(crown, rg)
                crown["ncells"] = rg["ncells"]
            seen_ids.add(crown["id"])
            crown_of[ri] = crown["id"]
            lo, hi = c.tree_top
            if crown["cls"] is None:
                crown["cls"] = "tree" if rg["h"] >= (lo + hi) / 2 else "bush"
            elif crown["cls"] == "bush" and rg["h"] >= hi:
                crown["cls"] = "tree"
            elif crown["cls"] == "tree" and rg["h"] < lo:
                crown["cls"] = "bush"
            if crown["hits"] >= c.confirm:
                crown["shown"] = True
        # unmatched tracked crowns: a miss only when the car could see them (inside the crop, away from its edge)
        R = c.max_range - 2.0
        keep = []
        for k in self.crowns:
            if k["id"] in seen_ids:
                keep.append(k)
                continue
            dist = math.hypot(k["cx"] - center[0], k["cy"] - center[1])
            if dist <= R:
                k["miss"] += 1
            if (k["shown"] and k["miss"] > c.coast) or (not k["shown"] and k["miss"] > 0) or dist > c.window * c.max_range:
                continue
            if covered.get(k["id"], 0) >= 0.5 * k["ncells"]:   # its cells now belong to other crowns (a merge / a split that went to a neighbour): not a coasting crown
                continue
            keep.append(k)
        keep.sort(key=lambda k: math.hypot(k["cx"] - center[0], k["cy"] - center[1]))
        self.crowns = keep[:c.max_crowns]
        # id grid: the new regions' cells, plus the old cells of crowns that coasted
        live = {k["id"] for k in self.crowns}
        coasting = [i for i in live if i not in seen_ids]
        lut = np.zeros(self._next_id + 1, bool)       # lookup tables by id (ids only grow)
        new_id = np.zeros_like(self.idgrid)
        if coasting:
            lut[coasting] = True
            keep_old = lut[self.idgrid]
            new_id[keep_old] = self.idgrid[keep_old]
            lut[:] = False
        if len(fi):
            lut[list(live)] = True
            cid = crown_of[fr]
            m_ = lut[cid]
            new_id[fi[m_], fj[m_]] = cid[m_]
            lut[:] = False
        self.idgrid = new_id
        shown_ids = [k["id"] for k in self.crowns if k["shown"]]
        lut[shown_ids] = True
        pub = lut[new_id]
        if pub.any():
            for _ in range(int(round(c.suppress_margin / c.cell))):
                pub = max3(pub.astype(np.float32)) > 0.5
        self.pubgrid = pub
        pubs = self.published()
        view = [{"cx": k["cx"], "cy": k["cy"], "yaw": k["yaw"], "l": k["l"], "w": k["w"]} for k in pubs]
        _relieve(view, c.relief_frac, c.relief_min)      # the boxes that are DRAWN (the tracked sizes, which carry the hysteresis, are not changed)
        for k, v in zip(pubs, view):
            k["dl"], k["dw"] = v["l"], v["w"]
        self._ego = None
        yield  # (a generator: the caller treats the end of the fit as the next StopIteration)

    def _update_crown(self, k, rg):
        """A crown seen again: the centre moves only when the new centroid is farther than `hold` away; the sides follow the new fit with a gain of
        `size_gain` per fit once they differ by more than `size_dead` (a box that is sticky in one direction would overlap its neighbours: the regions
        of one fit never overlap, and a side that grows at once and shrinks slowly did)."""
        c = self.cfg
        k["hits"] += 1
        k["miss"] = 0
        d = math.hypot(rg["cx"] - k["cx"], rg["cy"] - k["cy"])
        if d > c.hold:
            k["cx"] += c.move_gain * (rg["cx"] - k["cx"])
            k["cy"] += c.move_gain * (rg["cy"] - k["cy"])
        # the box of the new fit, turned by a right angle (sides swapped) when that is nearer to the box we have: a round crown's long axis flips between fits
        yaw_new, l_new, w_new = rg["yaw"], rg["l"], rg["w"]
        d0 = abs(_wrap(2 * (yaw_new - k["yaw"]))) / 2
        d1 = abs(_wrap(2 * (yaw_new + math.pi / 2 - k["yaw"]))) / 2
        if d1 < d0:
            yaw_new, l_new, w_new = yaw_new + math.pi / 2, w_new, l_new
        dy = _wrap(2 * (yaw_new - k["yaw"])) / 2
        if abs(dy) > math.radians(8):
            k["yaw"] = (k["yaw"] + 0.5 * dy) % math.pi
        for key, new in (("l", l_new), ("w", w_new)):
            dd = new - k[key]
            if abs(dd) > c.size_dead:
                k[key] += c.size_gain * dd
        dh = rg["h"] - k["h"]
        k["h"] += dh if dh > 0.3 else 0.3 * dh if dh < -0.5 else 0.0

    # ------------------------------------------------------------------------------------------ output
    def published(self):
        """Published crowns in the ground-fixed frame: list of dicts (id, cls, cx, cy, yaw, l, w, h)."""
        return [k for k in self.crowns if k["shown"] and k["miss"] <= self.cfg.coast and k["cls"]]

    def ego_items(self):
        """Published crowns within max_range of the car, in the ego frame of the last update: list of dicts id, cls, x, y, axis (mod pi), l, w, h."""
        if self._ego is not None:
            return self._ego
        X, Y, th = self.pose
        cs, sn = math.cos(th), math.sin(th)
        out = []
        R2 = self.cfg.max_range ** 2
        for k in self.published():
            ux, uy = k["cx"] - X, k["cy"] - Y
            x, y = cs * ux + sn * uy, -sn * ux + cs * uy
            if x * x + y * y > R2:
                continue
            out.append({"id": k["id"], "cls": k["cls"], "x": x, "y": y, "axis": (k["yaw"] - th) % math.pi, "l": k.get("dl", k["l"]), "w": k.get("dw", k["w"]), "h": k["h"]})
        self._ego = out
        return out

    def foliage_near(self, x, y, r):
        """Foliage evidence (decayed returns that scatter like foliage, as of the last fit) within r m of the ego-frame point (x, y); 0.0 when there is none or on any error."""
        try:
            if self._fol is None or not (math.isfinite(x) and math.isfinite(y) and math.isfinite(r)):
                return 0.0
            fol, gi0, gj0 = self._fol
            X, Y, th = self.pose
            cs, sn = math.cos(th), math.sin(th)
            c = self.cfg.cell
            ci = int(math.floor((X + cs * x - sn * y) / c)) - gi0
            cj = int(math.floor((Y + sn * x + cs * y) / c)) - gj0
            k = int(math.ceil(max(r, 0.0) / c))
            i1, i2, j1, j2 = max(ci - k, 0), min(ci + k + 1, fol.shape[0]), max(cj - k, 0), min(cj + k + 1, fol.shape[1])
            if i1 >= i2 or j1 >= j2:
                return 0.0
            return float(fol[i1:i2, j1:j2].sum())
        except Exception:
            return 0.0

    def suppresses(self, det):
        """A per-frame tree / bush box with at least suppress_frac of its area on published crown cells (grown by suppress_margin)."""
        c = self.cfg
        try:
            if det.cls in FOLIAGE_CLASSES:
                frac = c.suppress_frac
            elif c.suppress_vehicles and det.cls in VEHICLE_CLASSES:
                frac = c.suppress_vehicle_frac
            else:
                return False
            if not self.pubgrid.any():
                return False
            X, Y, th = self.pose
            cs, sn = math.cos(th), math.sin(th)
            g = np.linspace(-0.45, 0.45, 5)
            u, v = np.meshgrid(g * det.l, g * det.w, indexing="ij")
            ca, sa = (math.cos(det.axis), math.sin(det.axis)) if det.axis is not None else (1.0, 0.0)
            ex = det.x + u.ravel() * ca - v.ravel() * sa
            ey = det.y + u.ravel() * sa + v.ravel() * ca
            wx = X + cs * ex - sn * ey
            wy = Y + sn * ex + cs * ey
            ci = np.floor(wx / c.cell).astype(np.int64) - self.i0
            cj = np.floor(wy / c.cell).astype(np.int64) - self.j0
            ok = (ci >= 0) & (ci < self._n) & (cj >= 0) & (cj < self._n)
            if not ok.any():
                return False
            hit = self.pubgrid[ci[ok], cj[ok]]
            return float(hit.sum()) / len(ex) >= frac
        except Exception:
            return False
