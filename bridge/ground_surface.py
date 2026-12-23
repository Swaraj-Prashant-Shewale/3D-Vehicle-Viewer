"""Ground-surface layer from LiDAR reflectivity: "paved" vs "grass / soil" cells around the car (EXPERIMENTAL, numpy only).

    sm = SurfaceMap()
    grid = sm.update(points_ego_xyz, dx, dy, dyaw, intensity)      # once per cloud frame (about 10 Hz)
    msg["ground"] = encode_ground(grid, seq)                         # the optional "ground" field of the world-state message

    grid = classify_ground(points_ego_xyz, intensity=intensity)      # a single frame, no accumulation

WHAT IT CLAIMS, AND WHAT IT DOES NOT
  * Livox reflectivity (the PointCloud2 `intensity`, 0..255) separates PAVED ground (asphalt, concrete, pavers) from GRASS / soil
    / vegetation floor: on the project's own two recordings the balanced accuracy was about 0.8 (not more). The precision for grass
    is low (about 0.1 to 0.4), the accuracy falls to about 0.5 (a coin flip) beyond 16 m and is about 0.75 below 6 m. The two
    recordings overlap in place, so how well this carries over to other places is NOT established.
  * A FOOTPATH cannot be told from a ROAD by LiDAR: both are "paved" (code 1). No claim about sidewalks, curbs or lanes is made.
  * It is intensity-dependent. Without usable intensity (missing, wrong length, or every value 0) every surface code is 0 =
    unknown: the classifier never guesses.
  * The result is a hint for drawing a subtle layer, not a safety signal.

WIRE FORMAT (the "ground" field; see encode_ground)
    {"seq": int, "x0": -20, "y0": -12, "cell": 0.5, "nx": 80, "ny": 48, "rows": "<nx*ny characters>"}
  Ego frame (x forward, y left, metres) at the time of the message; cell (ix, iy) covers x in [x0+ix*cell, x0+(ix+1)*cell) and y
  likewise; cell index k = ix*ny + iy (iy fastest). Each cell is one character chr(48 + b) with
      b = code | obstacle << 2 | lowscore << 3          code: 0 unknown / no data, 1 paved, 2 grass or soil
  obstacle = points 0.3-1.5 m above the cell's ground stand there (a wall, a hedge, a person): the code still says what the
  ground is, the viewer just should not paint a surface under it. lowscore = the class is uncertain (see below).

HOW IT WORKS (hand-set rule, nothing is learned online)
  1. Points are binned into 0.5 m cells (default grid x -20..20, y -12..12 = 80 x 48 cells, ego frame, ground at z about 0).
     The local ground level of a cell is the lowest point in the 5 x 5 cells (2.5 m) around it, limited to +-0.3 m around z = 0.
     Points less than 0.30 m above that level are "surface" points; points 0.30-1.5 m above it are obstacle evidence.
  2. The cue of a cell is the share of surface points in the 7 x 7 cells (3.5 m) around it that are "bright": the range-normalised
     reflectivity  intensity * range_xy  exceeds `bright_ir` (120). Vegetation floor is bright in the near infrared, asphalt is dark.
     (The evaluation found that the threshold 120 on intensity*range_xy and a threshold on the raw intensity (about 16) both work
     about equally well. The product is used here because that is what was calibrated; it is NOT claimed that returns scale as
     1/range, and the raw-intensity variant was not found to be worse.)
  3. P(grass) = a monotone calibration table of that share (CALIB_EDGES / CALIB_P, class-balanced prior: 0.5 is a coin flip,
     fitted on the pooled recordings); grass if P >= 0.5, else paved. At least `min_pts3` surface points in the 3 x 3 cells and
     `min_pts7` in the 7 x 7 cells are needed, otherwise the cell stays unknown.
  4. SurfaceMap keeps decayed votes (time constant `memory_s` = 4 s) per cell, moved into the new ego frame at every frame with
     the ego motion, so the picture fills in while driving. `obstacle` is the CURRENT frame's evidence only (objects move).
  5. lowscore is set for a classified cell when it is farther than `far_range` (14 m) from the ego origin, when the average
     number of surface points in its 7 x 7 window is below `low_pts7`, or when its calibrated score is at or below `low_score` (0.6).
     (`far_range` and `low_score` follow the measured accuracy; `low_pts7` is a conservative guess, not a measured value.) The weakest
     bin of the shipped calibration table (bright share 0.3 to 0.4, P(grass) 0.4) has a score of exactly 0.6, so the comparison is
     `<=` (with a 1e-6 tolerance for float rounding): with `<` that clause could never fire.

COST (best of 8, numpy 2.2.6, quiet Windows desktop, synthetic frames, run-to-run spread about 1 ms; a Livox MID-360 frame is about 20000 points per 100 ms):
                            9000 pts   20000 pts   50000 pts
    classify_ground          2.0 ms      3.5 ms      8.0 ms
    SurfaceMap.update        3.3 ms      5.5 ms     10.1 ms     (of which the bilinear move of the vote grid is about 1.0 ms at any size)
  Before the bilinear move, update was 2.6 / 4.2 / 8.3 ms (the nearest-cell move took about 0.25 ms). The per-cell minimum uses
  np.minimum.at, which is reported to be slow on old numpy (older than 1.25; not re-measured here: on numpy 2.2.6 it
  takes 0.04 to 0.18 ms and a lexsort-based replacement measured 1.7 to 13 ms, so it was left). NOT measured on the Jetson (expect 2 to 4 times slower). The bridge adds
  the cost to its "cloud processing" time and reports it separately in its status line.

CREDITS: the reflectivity cue was found empirically on the project's own recordings. No algorithm or code is borrowed from
elsewhere (Weinmann-style eigenfeatures were evaluated and are NOT used). The "lowest point in a window" ground level is the same
idea as the object detector's.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

UNKNOWN, PAVED, GRASS = 0, 1, 2
NAMES = ("unknown", "paved", "grass")
# P(grass | bright share), class-balanced prior, fitted on the two recordings pooled (per-recording tables differ by up to 0.17 per bin)
CALIB_EDGES = (0.0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0001)
CALIB_P = (0.06, 0.07, 0.09, 0.28, 0.31, 0.4, 0.64, 0.74, 0.82, 0.87, 0.88, 0.88)

CHAR0 = 48  # a cell character is chr(CHAR0 + b), b in 0..15


@dataclass
class SurfaceCfg:
    x0: float = -20.0
    y0: float = -12.0
    nx: int = 80
    ny: int = 48
    cell: float = 0.5
    max_range: float = 25.0     # beyond this the ground is a handful of points per m2
    ground_win: int = 2         # local ground level = lowest point in a (2*2+1)^2 = 2.5 m window, limited to +-ground_clip around z = 0
    ground_clip: float = 0.3
    hmax: float = 0.30          # points up to this far above the local ground are surface; up to hmax_obst above = obstacle evidence
    hmax_obst: float = 1.5
    obst_min: int = 2           # >= this many 'above' points in the 3x3 cells = obstacle flag
    min_pts3: int = 4           # surface points needed in the 3x3 cells to say anything about a cell
    min_pts7: int = 15          # surface points needed in the 7x7 cells for a surface class
    bright_ir: float = 120.0    # 'bright' ground return: intensity * range_xy above this
    calib_edges: tuple = CALIB_EDGES
    calib_p: tuple = CALIB_P
    # uncertainty flag (lowscore)
    far_range: float = 14.0     # classified cells farther than this (m, from the ego origin) are lowscore: accuracy is about 0.5 there
    low_pts7: float = 30.0      # average surface points in the 7x7 window below this: lowscore (heuristic, not measured)
    low_score: float = 0.6      # calibrated score at or below this: lowscore (the weakest shipped bin scores exactly 0.6)
    # accumulator
    memory_s: float = 4.0       # votes decay with this time constant
    dt: float = 0.1             # update period (s)
    min_votes: float = 0.6      # decayed votes needed in a cell for a class


# ------------------------------------------------------------------------------------------------ helpers
def usable_intensity(n_points: int, intensity):
    """The intensity as float64 (n,), or None when it cannot be used: missing, not one value per point (ValueError), or no value
    above 0 (an all-zero column means 'no data', not 'every point is black'). NaN / inf entries count as 0."""
    if intensity is None:
        return None
    i = np.asarray(intensity, np.float64).reshape(-1)
    if len(i) != n_points:
        raise ValueError(f"intensity has {len(i)} values for {n_points} points")
    i = np.where(np.isfinite(i), i, 0.0)
    return i if (len(i) and i.max() > 0) else None


def _box(a, k):
    """Sum over a (2k+1)^2 window of the last two axes (zero padded), via an integral image."""
    nx, ny = a.shape[-2:]
    ii = np.zeros(a.shape[:-2] + (nx + 2 * k + 1, ny + 2 * k + 1))
    ii[..., k + 1:k + 1 + nx, k + 1:k + 1 + ny] = a
    ii = ii.cumsum(-2).cumsum(-1)
    w = 2 * k + 1
    return ii[..., w:w + nx, w:w + ny] - ii[..., 0:nx, w:w + ny] - ii[..., w:w + nx, 0:ny] + ii[..., 0:nx, 0:ny]


def _minf(a, k):
    nx, ny = a.shape
    p = np.pad(a, k, constant_values=np.inf)
    t = p[0:nx]
    for i in range(1, 2 * k + 1):
        t = np.minimum(t, p[i:i + nx])
    u = t[:, 0:ny]
    for i in range(1, 2 * k + 1):
        u = np.minimum(u, t[:, i:i + ny])
    return u


def cell_centres(cfg):
    """(nx, ny) arrays of the cell-centre x and y (ego frame)."""
    gx = cfg.x0 + (np.arange(cfg.nx) + 0.5) * cfg.cell
    gy = cfg.y0 + (np.arange(cfg.ny) + 0.5) * cfg.cell
    return np.meshgrid(gx, gy, indexing="ij")


def cell_cues(p, cfg, intensity=None):
    """Per-cell counts and cues of one cloud: dict of (nx, ny) arrays n1 (surface points in the cell), n3 / n7 (surface points in the
    3x3 / 7x7 cells), obst3 (points 0.3-1.5 m above the ground in the 3x3 cells) and qf7 (bright share of the 7x7 surface points).
    `intensity` must already be cleaned (usable_intensity) or None. Non-finite points are ignored."""
    nx, ny, c = cfg.nx, cfg.ny, cfg.cell
    p = np.asarray(p, np.float64).reshape(-1, 3)
    keep = np.isfinite(p).all(axis=1)
    rxy = np.hypot(p[:, 0], p[:, 1])          # NaN rows give NaN here, but `keep` already excludes them
    keep &= (rxy < cfg.max_range) & (p[:, 2] < 2.0) & (p[:, 2] > -0.8)
    ix = np.floor((np.where(keep, p[:, 0], 0.0) - cfg.x0) / c).astype(np.int64)   # only finite, <= 25 m values reach floor/astype
    iy = np.floor((np.where(keep, p[:, 1], 0.0) - cfg.y0) / c).astype(np.int64)
    m = keep & (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    p, ix, iy, rxy = p[m], ix[m], iy[m], rxy[m]
    flat = ix * ny + iy
    cmin = np.full(nx * ny, np.inf)
    np.minimum.at(cmin, flat, p[:, 2])        # lowest point per cell -> local ground level (the detector's idea, 2.5 m window)
    zg = np.clip(_minf(cmin.reshape(nx, ny), cfg.ground_win), -cfg.ground_clip, cfg.ground_clip)
    h = p[:, 2] - zg[ix, iy]
    surf = h < cfg.hmax
    above = ~surf & (h < cfg.hmax_obst)
    fs = flat[surf]
    bright = np.zeros(len(fs), bool) if intensity is None else (intensity[m][surf] * rxy[surf] > cfg.bright_ir)
    bc = lambda f: np.bincount(f, minlength=nx * ny).reshape(nx, ny)  # noqa: E731
    base = np.stack([bc(fs), bc(flat[above]), bc(fs[bright])]).astype(np.float64)   # n1, n above, n bright
    s3, s7 = _box(base, 1), _box(base, 3)
    return dict(n1=base[0], n3=s3[0], n7=s7[0], obst3=s3[1], qf7=s7[2] / np.maximum(s7[0], 1))


def lowscore_mask(code, score, n7, cfg):
    """True where a classified cell (code 1 or 2) is uncertain: far from the car, thin evidence, or a weak calibrated score."""
    gx, gy = cell_centres(cfg)
    classified = (code == PAVED) | (code == GRASS)
    far = np.hypot(gx, gy) > cfg.far_range
    return classified & (far | (n7 < cfg.low_pts7) | (score <= cfg.low_score + 1e-6))


def classify_ground(points, cfg=None, intensity=None, return_cues=False):
    """One merged cloud (ego frame, metres) -> grid dict. `intensity`: optional (n,) Livox reflectivity 0..255 aligned with `points`.

    Returns x0, y0, cell, nx, ny and (nx, ny) arrays: code (uint8: 0 unknown, 1 paved, 2 grass), score (float32 calibrated P of the
    class, 0 for unknown), obstacle (uint8 0/1, independent of code), lowscore (uint8 0/1), p_grass (float32), n7 (float32 surface
    points in the 7x7 window). Without usable intensity every code is 0."""
    cfg = cfg or SurfaceCfg()
    pts = np.asarray(points, np.float64).reshape(-1, 3)
    inten = usable_intensity(len(pts), intensity)
    q = cell_cues(pts, cfg, inten)
    ok = (q["n1"] >= 1) & (q["n3"] >= cfg.min_pts3)
    surf_ok = ok & (q["n7"] >= cfg.min_pts7) & (inten is not None)
    ce, cp = np.asarray(cfg.calib_edges), np.asarray(cfg.calib_p)
    pg = np.where(surf_ok, cp[np.clip(np.searchsorted(ce, q["qf7"], side="right") - 1, 0, len(cp) - 1)], 0.5)
    code = np.zeros((cfg.nx, cfg.ny), np.uint8)
    code[surf_ok] = np.where(pg[surf_ok] >= 0.5, GRASS, PAVED)
    score = np.where(surf_ok, np.maximum(pg, 1 - pg), 0)
    obstacle = (ok & (q["obst3"] >= cfg.obst_min)).astype(np.uint8)      # a separate flag: it does not replace the surface class
    out = dict(x0=cfg.x0, y0=cfg.y0, cell=cfg.cell, nx=cfg.nx, ny=cfg.ny, code=code, score=score.astype(np.float32), obstacle=obstacle,
               lowscore=lowscore_mask(code, score, q["n7"], cfg).astype(np.uint8), p_grass=pg.astype(np.float32), n7=q["n7"].astype(np.float32))
    if return_cues:
        out["cues"], out["ok"] = q, ok
    return out


class SurfaceMap:
    """Rolling ego-compensated grid keeping decayed class votes.

    update(points, dx, dy, dyaw, intensity, dt): (dx, dy, dyaw) = ego motion since the previous call, i.e. the new ego origin sits at
    (dx, dy) in the previous ego frame (x forward, y left) and the heading has turned by dyaw (rad, left = +); equivalently
    x_prev = R(dyaw) @ x_now + (dx, dy). Driving forward by dx = 2 m therefore moves what was 10 m ahead to 8 m ahead.
    Votes are float32 (nx, ny, 3) = [P(paved), P(grass), surface points in the 7x7 window] summed over frames, each frame multiplied by
    exp(-dt/memory_s). The grid is moved into the new frame by BILINEAR resampling (4 taps per cell, zero outside the grid; a whole-cell
    shift is exact). A move below one cell therefore does not round to nothing (the nearest-cell scheme dropped every move below 0.25 m
    per frame, 2.5 m/s at 10 Hz, and rounded larger ones to whole cells, so the accumulated map smeared), but it blurs: a fractional
    shift spreads each vote over the two (or four) neighbouring cells, so an edge in the accumulated map gets softer with the number of
    fractional moves it has been through (roughly a variance of a*(1-a) cells^2 per move, a = the fractional shift, limited by the 4 s
    memory). The three vote components are blended with the same weights, so P(grass) of a cell stays a ratio of blended votes and the
    window point count stays consistent with them; weights never exceed 1 in sum, so votes never grow or go NaN from the move.
    HOW WELL THIS WORKS IS NOT MEASURED ON REAL DATA: the accumulated accuracy was checked only on synthetic worlds in the unit tests
    (flat ground, two or three grass patches, 20000-point frames; accumulated accuracy at 2.4 m/s was about 0.97, against about 0.97 for a
    single frame and 0.84 with the old nearest-cell move). On the project's recordings the accumulated map was evaluated only with the
    OLD nearest-cell code, so the real accuracy of the bilinear accumulated map there is unknown. A frame without usable intensity adds
    no votes (the old ones keep decaying)."""

    def __init__(self, cfg=None):
        self.cfg = c = cfg or SurfaceCfg()
        self.votes = np.zeros((c.nx, c.ny, 3), np.float32)
        self._gx, self._gy = cell_centres(c)

    def reset(self):
        self.votes[:] = 0

    def _move(self, dx, dy, dyaw):
        """Resample the votes into the new ego frame: bilinear (4 taps, zero outside the grid). For every new cell centre the source
        position in the old grid is x_prev = R(dyaw) @ x_now + (dx, dy); the four old cells around it are blended with the usual
        bilinear weights. A whole-cell shift has weights 0 and 1, so it stays exact. The weights sum to 1 inside the grid (less near the
        edge, where the taps outside count as no votes), so every blended entry stays within the range of its neighbours and the three
        vote components (P(paved), P(grass), window points) are blended with the same weights, which keeps their ratios meaningful."""
        c = self.cfg
        cs, sn = np.cos(dyaw), np.sin(dyaw)
        # old-grid index coordinates of the source point; the centre of old cell i is at index coordinate i
        fx = (cs * self._gx - sn * self._gy + dx - c.x0) / c.cell - 0.5
        fy = (sn * self._gx + cs * self._gy + dy - c.y0) / c.cell - 0.5
        fx, fy = np.clip(fx, -2.0, c.nx + 1.0), np.clip(fy, -2.0, c.ny + 1.0)   # a huge but finite motion: all taps fall outside -> empty map, no int overflow
        i0, j0 = np.floor(fx).astype(np.int64), np.floor(fy).astype(np.int64)
        ax, ay = (fx - i0).astype(np.float32), (fy - j0).astype(np.float32)
        out = np.zeros_like(self.votes)
        for di, wx in ((0, 1 - ax), (1, ax)):
            for dj, wy in ((0, 1 - ay), (1, ay)):
                ii, jj = i0 + di, j0 + dj
                inside = (ii >= 0) & (ii < c.nx) & (jj >= 0) & (jj < c.ny)
                w = np.where(inside, wx * wy, np.float32(0))[..., None]
                out += w * self.votes[np.clip(ii, 0, c.nx - 1), np.clip(jj, 0, c.ny - 1)]
        self.votes = out.astype(np.float32, copy=False)

    def update(self, points, dx=0.0, dy=0.0, dyaw=0.0, intensity=None, dt=None):
        c = self.cfg
        if not all(np.isfinite([dx, dy, dyaw])):   # a bad motion estimate must not poison the map: treat it as 'unknown motion'
            self.reset()
            dx = dy = dyaw = 0.0
        dt = c.dt if dt is None or not np.isfinite(dt) or dt < 0 else float(dt)
        self._move(dx, dy, dyaw)
        self.votes *= np.exp(-dt / c.memory_s)
        g = classify_ground(points, c, intensity)
        ok = (g["code"] == PAVED) | (g["code"] == GRASS)
        self.votes[..., 0] += np.where(ok, 1 - g["p_grass"], 0)
        self.votes[..., 1] += np.where(ok, g["p_grass"], 0)
        self.votes[..., 2] += np.where(ok, g["n7"], 0)
        out = self.grid()
        out["obstacle"] = g["obstacle"]
        return out

    def grid(self):
        """The accumulated grid (same keys as classify_ground; `obstacle` is all 0 here, update() fills in the current frame's)."""
        c, v = self.cfg, self.votes
        tot = v[..., 0] + v[..., 1]
        known = tot >= c.min_votes
        pg = v[..., 1] / np.maximum(tot, 1e-6)
        code = np.where(known, np.where(pg >= 0.5, GRASS, PAVED), UNKNOWN).astype(np.uint8)
        score = np.where(known, np.maximum(pg, 1 - pg), 0).astype(np.float32)
        n7 = np.where(known, v[..., 2] / np.maximum(tot, 1e-6), 0).astype(np.float32)   # average window point count per classified frame
        return dict(x0=c.x0, y0=c.y0, cell=c.cell, nx=c.nx, ny=c.ny, code=code, score=score, obstacle=np.zeros((c.nx, c.ny), np.uint8),
                    lowscore=lowscore_mask(code, score, n7, c).astype(np.uint8), p_grass=pg.astype(np.float32), n7=n7, votes=tot.astype(np.float32))


# ------------------------------------------------------------------------------------------------ wire format
def pack_cells(g):
    """Per-cell value b = code | obstacle << 2 | lowscore << 3 (0..15) as a uint8 (nx, ny) array."""
    code = np.asarray(g["code"], np.uint8)
    return code | (np.asarray(g["obstacle"], np.uint8) << 2) | (np.asarray(g["lowscore"], np.uint8) << 3)


def encode_ground(g, seq=0):
    """Grid dict -> the "ground" field of the world-state message (module doc). rows has nx*ny characters, chr(48 + b), k = ix*ny + iy."""
    b = pack_cells(g)
    return dict(seq=int(seq), x0=float(g["x0"]), y0=float(g["y0"]), cell=float(g["cell"]), nx=int(g["nx"]), ny=int(g["ny"]),
                rows=(b.ravel() + CHAR0).astype(np.uint8).tobytes().decode("ascii"))


def decode_ground(m):
    """Inverse of encode_ground -> (code, obstacle, lowscore) uint8 (nx, ny) arrays (used by the tests and the replay tool)."""
    b = np.frombuffer(m["rows"].encode("ascii"), np.uint8).astype(np.int16) - CHAR0
    if len(b) != m["nx"] * m["ny"] or b.min() < 0 or b.max() > 15:
        raise ValueError("bad ground rows")
    b = b.reshape(m["nx"], m["ny"]).astype(np.uint8)
    return b & 3, (b >> 2) & 1, (b >> 3) & 1
