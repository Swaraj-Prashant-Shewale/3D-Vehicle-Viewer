"""Earn the draw: which grey boxes the viewer is given (numpy-free rules; used by bridge_core.Tracker when `grey_gate` is on).

A "grey box" is a LiDAR box that says nothing: class 'unknown', or a small 'structure' (longest side under GreyCfg.struct_max). On two recordings that hold
no vehicle (tc_eval, 9 windows) the detector gave about 2.3 unknown boxes and 4.3 small structure boxes per message (a message shows 2-5 unknown
boxes at once), and almost all of them were pieces of things that are drawn elsewhere (facade pieces, crown and hedge edges, floating branches and
awnings, sparse specks next to bigger boxes), with a median life of 1.5 s and 145 new ids per minute. The tracker cannot make those boxes better, but
it can refuse to draw a box until it has earned it. A grey box is drawn only when ALL of these hold (reason names in brackets; the thresholds are the fields
of GreyCfg):

  evidence   enough points (smoothed over the track's detections): min_pts, fewer in the car's path, after long_s seconds or for a slender
             post (at most slim_side wide, slim_h tall, standing on the ground)                                       [sparse]
  hanging    not a thin cluster that starts high above the ground (a branch, an awning, a wire): lo >= float_lo and few points    [floating]
  size       not tiny (under min_side long and min_h high: smaller than a cone)                                   [tiny]
  age        the track has lived `age` seconds (a box with many points: age_mid / age_big, a slender post age_big; in the path of the car half of it, and
             never more than a quarter of the time the car needs to reach it)                                                         [young]
  alone      no box of another kind within `neighbour` m (a person's or a tree's split-off piece, the rest of a bigger structure; the distance is the
             true one between the two rectangles)                                                                                      [beside]
  context    (not in the path, not solid) not on a published building outline, not on foliage evidence of the crown map, and
             a tall one (>= wall_h) not beside a tall wall column of the structure map (the box's own returns are such a column too, so a slender
             post, pole or trunk is left out of this rule: it would be 'on a wall' of its own)                     [outline / crown / wall]
  merged     two grey boxes within merge_gap are one: the one with more points stays and grows to hold the other (at most struct_max long); when that
             would be too long the smaller one is not drawn, unless it is solid (solid_pts) or in the path of the car, then both stay    [merged]

A box that has been drawn is kept for `hold` seconds after it fails a rule other than its age (the rules flicker as the view changes); the viewer
fades objects in (about 0.2 s, after a 0.35 s hold) and out (about 0.25 s) on its own (app.js fadeStep), so a box that appears late or leaves
is softened, not removed from view abruptly.
What passes: a box with many points, or one that stays for seconds, in the open ground or in the car's path (a bollard-like post, a crate, a
parked trailer, a pile in the road). What does not pass: a handful of points, anything that hangs in the air, anything that exists for less than
a second or two, anything at the rim of a crown, a facade or a person.
Not measured: real obstacles on the road (the recordings hold none that this can be checked against); the simulator holds some (tests/lidar_sim.py).
All thresholds were set on the two recordings and the simulator, not on a vehicle.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

GREY_CLASSES = frozenset(("unknown", "structure"))
# classes of a box that a grey box can be a piece of (everything that is drawn as something): anything that is not grey and not a vehicle-class
# visible extent is a neighbour; the check is on the output list of the same message


@dataclass
class GreyCfg:
    struct_max: float = 3.0     # m: a 'structure' box longer than this is a building, not grey
    min_pts: float = 10.0       # smoothed points of the cluster
    min_pts_path: float = 7.0   # ... in the path of the car
    long_s: float = 4.0         # s: a box that has been seen this long ...
    min_pts_long: float = 6.0   # ... needs only this many points (a low thing at range: a bin, a planter, a kerb piece; fragments do not live that long)
    slim_side: float = 0.7      # m: a slender thing that stands on the ground (post, pole, trunk: footprint at most this, ...
    slim_h: float = 2.0         # ... at least this tall, lowest point under slim_lo) is a few points wide at any distance, so it needs only ...
    slim_lo: float = 0.5
    min_pts_slim: float = 6.0   # ... this many points (the detector's own cluster minimum); every other rule (age, neighbour, context) still holds
    float_lo: float = 0.65      # m: the lowest point at least this high above the ground = hanging
    float_pts: float = 60.0     # ... unless it has this many points (a solid thing on a pedestal / a raised sheet of a vehicle)
    min_side: float = 0.35      # m: a box shorter and lower than this is not an obstacle
    min_h: float = 0.4
    age: float = 1.5            # s: a box with few points must live this long to be drawn
    age_mid: float = 1.0
    age_big: float = 0.5
    mid_pts: float = 25.0
    big_pts: float = 50.0
    solid_pts: float = 150.0    # a box with this many points is a solid thing: no context rule applies (it still has to live age_big)
    path_age: float = 0.5       # share of the age that is asked in the path of the car
    ttc_share: float = 0.25     # ... and in the path at most this share of the time the car needs to reach the box (a fast car must not wait for the age)
    path_half: float = 1.6      # m: half width of the path of the car (plus half the box width)
    path_range: float = 30.0
    neighbour: float = 0.7      # m: the gap to a box of another kind under which a grey box is a piece of it
    merge_gap: float = 0.5      # m
    fol_mass: float = 3.0       # decayed foliage returns of the crown map around the box
    outline: float = 1.5        # m to a published building outline
    wall: float = 1.0           # m to a tall wall column of the structure map
    wall_h: float = 1.5         # a box at least this tall is the kind of box that lies on a wall
    hold: float = 0.8           # s a drawn box is kept after it fails a rule other than its age


def _support(yaw: float, l: float, w: float, dx: float, dy: float) -> float:
    """Half extent of the box (yaw, l, w) along the direction (dx, dy) (unit)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return abs(dx * c + dy * s) * l / 2 + abs(-dx * s + dy * c) * w / 2


def _corners(b):
    c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
    hl, hw = b["l"] / 2, b["w"] / 2
    return [(b["x"] + c * sl * hl - s * sw * hw, b["y"] + s * sl * hl + c * sw * hw) for sl, sw in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    n = dx * dx + dy * dy
    t = 0.0 if n < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / n))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def gap(a, b, limit=None) -> float:
    """Distance between the edges of two boxes (dicts with x, y, yaw, l, w): the true distance between the two rectangles, 0 when they touch or overlap.
    With `limit` a pair that is certainly further apart than that returns early with a lower bound (at least `limit`), so the result is exact only below it."""
    ra, rb = 0.5 * math.hypot(a["l"], a["w"]), 0.5 * math.hypot(b["l"], b["w"])
    d = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
    if limit is not None and d - ra - rb >= limit:
        return d - ra - rb
    pa, pb = _corners(a), _corners(b)
    separated = False
    for poly in (pa, pb):                    # separating axis test on the edge normals of both rectangles
        for k in (0, 1):
            ex, ey = poly[k + 1][0] - poly[k][0], poly[k + 1][1] - poly[k][1]
            nx, ny = -ey, ex
            ta = [nx * x + ny * y for x, y in pa]
            tb = [nx * x + ny * y for x, y in pb]
            if max(ta) < min(tb) or max(tb) < min(ta):
                separated = True
    if not separated:
        return 0.0
    best = float("inf")
    for p, q in ((pa, pb), (pb, pa)):
        for x, y in p:
            for k in range(4):
                best = min(best, _seg_dist(x, y, q[k][0], q[k][1], q[(k + 1) % 4][0], q[(k + 1) % 4][1]))
    return best


def is_grey(cls: str, l: float, w: float, cfg: GreyCfg) -> bool:
    return cls == "unknown" or (cls == "structure" and max(l, w) < cfg.struct_max)


def in_path(x: float, y: float, yaw: float, l: float, w: float, speed: float, yaw_rate: float, cfg: GreyCfg) -> bool:
    """The box lies on the car's predicted path (the one core.predicted_path gives the viewer: straight below 1.5 m/s, a constant-curvature arc of
    at most 0.15 1/m, at most a quarter turn) within the width of the car's path, by the box's real lateral extent. While reversing (speed < -0.3) the path
    is the one behind the car."""
    if not all(math.isfinite(v) for v in (x, y, yaw, l, w, speed, yaw_rate)):
        return False
    d = -x if speed < -0.3 else x
    if not (0.3 < d < cfg.path_range):
        return False
    k = max(-0.15, min(0.15, yaw_rate / speed)) if abs(speed) >= 1.5 else 0.0
    py = 0.0
    if abs(k) >= 1e-4:
        q = 1.0 - (k * x) ** 2
        if q <= 0.0:
            return False
        py = (1.0 - math.sqrt(q)) / k
    ext = abs(math.sin(yaw)) * l / 2 + abs(math.cos(yaw)) * w / 2
    return abs(y - py) <= cfg.path_half + ext


def time_to_contact(x: float, speed: float):
    """Seconds until the car reaches a box x metres ahead (behind while reversing) at its present speed; None when it is not closing (or crawling)."""
    if not (math.isfinite(x) and math.isfinite(speed)) or abs(speed) < 0.5 or x * speed <= 0.0:
        return None
    return abs(x) / abs(speed)


def decide(cfg: GreyCfg, o: dict, life: float, pts: float, lo: float, path: bool, others, ctx, ttc=None) -> str | None:
    """Why a grey box is not drawn yet (see the module doc), or None = it has earned the draw.
    o = the box (id, x, y, yaw, l, w, h), life = seconds since its track began, pts / lo = smoothed point count and lowest point of its detections,
    others = the non-grey boxes of the same message, ttc = seconds until the car reaches the box (time_to_contact) or None,
    ctx = a callable (x, y, r) -> (distance to the nearest outline or None, foliage evidence, distance to the nearest tall wall column or None) or None."""
    if not (math.isfinite(life) and math.isfinite(pts)):
        return "sparse"
    need_pts = cfg.min_pts_path if path else cfg.min_pts
    if life >= cfg.long_s:
        need_pts = min(need_pts, cfg.min_pts_long)
    slim = max(o["l"], o["w"]) <= cfg.slim_side and o["h"] >= cfg.slim_h and lo < cfg.slim_lo
    if slim:
        need_pts = min(need_pts, cfg.min_pts_slim)
    if pts < need_pts:
        return "sparse"
    if lo >= cfg.float_lo and pts < cfg.float_pts and not path:
        return "floating"
    if max(o["l"], o["w"]) < cfg.min_side and o["h"] < cfg.min_h:
        return "tiny"
    need = cfg.age_big if (pts >= cfg.big_pts and o["h"] >= cfg.min_h) else cfg.age_mid if pts >= cfg.mid_pts else cfg.age
    if slim:
        need = min(need, cfg.age_big)   # a post or a pole is a thing a car has to see soon (in the simulator the pole rule names it only after more points than this)
    if path:
        need *= cfg.path_age
        if ttc is not None:
            need = min(need, cfg.ttc_share * ttc)
    if life < need:
        return "young"
    for b in others:
        if abs(b["x"] - o["x"]) > 12.0 or abs(b["y"] - o["y"]) > 12.0:
            continue
        if gap(o, b, cfg.neighbour) < cfg.neighbour:
            return "beside"
    if ctx is not None and not path and pts < cfg.solid_pts:
        r = 0.5 * min(max(o["l"], o["w"]), 3.0) + 0.75
        try:
            od, fol, wd = ctx(o["x"], o["y"], r)
        except Exception:
            od, fol, wd = None, 0.0, None
        if od is not None and od <= cfg.outline:
            return "outline"
        if fol >= cfg.fol_mass:
            return "crown"
        if wd is not None and wd <= cfg.wall and o["h"] >= cfg.wall_h and not slim:   # a tall box's own returns are a tall column: a free-standing post would be 'on a wall' of its own
            return "wall"
    return None


def merge(cfg: GreyCfg, keep: list, pts: dict, paths=()) -> set:
    """Merges the grey boxes that touch (see the module doc). `keep` = list of output dicts of the grey boxes that earned the draw (changed in place: the
    one with more points grows); pts = id -> points; paths = ids of the boxes in the car's path. Returns the ids that are not to be drawn. When the union
    would be longer than struct_max the smaller box is dropped only if it is a fragment: not solid (solid_pts) and not in the path."""
    gone: set = set()
    order = sorted(keep, key=lambda q: (-pts.get(q["id"], 0.0), q["id"]))
    for i, a in enumerate(order):
        if a["id"] in gone:
            continue
        for b in order[i + 1:]:
            if b["id"] in gone or gap(a, b, cfg.merge_gap) >= cfg.merge_gap:
                continue
            u = _union(a, b)
            if u is not None and max(u[2], u[3]) <= cfg.struct_max:
                a["x"], a["y"], a["l"], a["w"] = u[0], u[1], u[2], u[3]
                a["h"] = max(a["h"], b["h"])
            elif pts.get(b["id"], 0.0) >= cfg.solid_pts or b["id"] in paths:
                continue
            gone.add(b["id"])
    return gone


def _union(a, b):
    """The rectangle (in the frame of a) around both boxes: (x, y, l, w) with a's heading, or None."""
    c, s = math.cos(a["yaw"]), math.sin(a["yaw"])
    us, vs = [], []
    for q in (a, b):
        qc, qs = math.cos(q["yaw"]), math.sin(q["yaw"])
        for sl, sw in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            px = q["x"] + qc * sl * q["l"] / 2 - qs * sw * q["w"] / 2
            py = q["y"] + qs * sl * q["l"] / 2 + qc * sw * q["w"] / 2
            us.append((px - a["x"]) * c + (py - a["y"]) * s)
            vs.append(-(px - a["x"]) * s + (py - a["y"]) * c)
    u0, u1, v0, v1 = min(us), max(us), min(vs), max(vs)
    cu, cv = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
    return (a["x"] + cu * c - cv * s, a["y"] + cu * s + cv * c, u1 - u0, v1 - v0)
