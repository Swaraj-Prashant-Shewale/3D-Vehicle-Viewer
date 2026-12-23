"""Sensor-independent core of the ROS 2 -> visualiser bridge (numpy only, no ROS imports).

Everything that can be wrong in a way you would only notice on the vehicle lives here, so it can be unit-tested on any
machine: mounting transforms, ZED box -> pose conversion, cross-camera fusion + tracking, ego-motion estimation,
point-cloud parsing/decimation and a ground-plane check for the (guessed) mounting numbers.

Ego frame (what the UI expects): x forward, y left, z up, metres, radians, origin on the ground. A Mount maps points
from a sensor frame into that frame:  p_ego = R @ p_sensor + t.
"""
from __future__ import annotations

import math
import numbers
import re
from collections import deque
from dataclasses import dataclass, field

import numpy as np

import grey_gate as grey_rules

# ---------------------------------------------------------------------------------------------- geometry


def rot_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) @ Ry(pitch) @ Rx(roll), radians (the usual ROS/REP-103 fixed-axis convention)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def euler_from_R(R: np.ndarray) -> tuple[float, float, float]:
    """Inverse of rot_rpy -> (roll, pitch, yaw) radians."""
    pitch = -math.asin(max(-1.0, min(1.0, float(R[2, 0]))))
    return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])


def quat_to_R(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Mount:
    R: np.ndarray = field(default_factory=lambda: np.eye(3))
    t: np.ndarray = field(default_factory=lambda: np.zeros(3))

    @classmethod
    def from_list(cls, v) -> "Mount":
        """[x, y, z, roll_deg, pitch_deg, yaw_deg] -> Mount. Angles in degrees because that is how you measure them."""
        v = [float(a) for a in v]
        if len(v) != 6:
            raise ValueError(f"mount needs 6 numbers [x, y, z, roll, pitch, yaw] (deg), got {v}")
        return cls(rot_rpy(*(math.radians(a) for a in v[3:])), np.array(v[:3]))

    def to_list(self) -> list[float]:
        r, p, y = euler_from_R(self.R)
        return [round(float(a), 3) for a in self.t] + [round(math.degrees(a), 2) for a in (r, p, y)]

    def pts(self, p: np.ndarray) -> np.ndarray:
        return p @ self.R.T + self.t

    def vec(self, v: np.ndarray) -> np.ndarray:
        return v @ self.R.T


# ---------------------------------------------------------------------------------------------- classes

_DROP_DEFAULT = ("bag", "electronics", "fruitvegetable", "sport")
_SUB = {"car": "car", "truck": "truck", "bus": "bus", "motorbike": "motorcycle", "motorcycle": "motorcycle", "bicycle": "bicycle"}
_IGNORED = {"trafficlight", "stopsign", "firehydrant", "parkingmeter", "bench"}


def _n(s) -> str:
    return re.sub(r"[^a-z0-9]", "", str(s or "").lower())


def map_label(label, sublabel, drop=_DROP_DEFAULT):
    """ZED label/sublabel -> UI class, or None to drop the object. Matching is case/underscore-insensitive because the
    exact strings the ZED SDK emits could not be verified from public sources (see README)."""
    l, s = _n(label), _n(sublabel)
    if l in drop or l in _IGNORED:
        return None
    if l == "person" or s in ("person", "personhead"):
        return "pedestrian"
    if l == "vehicle":
        return _SUB.get(s, "car")
    if l in _SUB:  # custom (COCO) detector labels
        return _SUB[l]
    if l == "animal":
        return "unknown"
    return "unknown"


_FAMILY = {"car": "veh", "suv": "veh", "van": "veh", "truck": "veh", "bus": "veh", "motorcycle": "two", "bicycle": "two",
           "pedestrian": "ped", "cone": "cone", "unknown": "unk",
           # what the LiDAR detector names when it is not a vehicle / person / cone, and street furniture the camera can name
           "tree": "nat", "bush": "nat", "pole": "nat", "structure": "struct", "bench": "furn", "planter": "furn", "sign": "furn"}
STATIC_KINDS = frozenset(("tree", "bush", "pole", "structure", "bench", "planter", "sign"))   # things that stand still
FOLIAGE = frozenset(("tree", "bush"))   # what the foliage tidy (Tracker.foliage_tidy) looks after
FURNITURE = frozenset(("bench", "planter", "sign"))   # COCO names the camera can give them (weak evidence: 'potted plant' is also what foliage looks like)


def _compatible(a: str, b: str) -> bool:
    fa, fb = _FAMILY.get(a, "unk"), _FAMILY.get(b, "unk")
    return fa == fb or "unk" in (fa, fb) or {fa, fb} == {"struct", "furn"}


def merge_class(lidar_cls: str, cam_cls: str | None) -> str:
    """The class to show when a camera has also labelled a LiDAR object. The camera decides the kind of thing (vehicle,
    person, two-wheeler); within a kind the LiDAR's size-based subtype is kept (car / SUV / truck), because a COCO
    detector confuses car, truck and bus a lot while the box length and height tell them apart. A motorcycle versus
    a bicycle is something the LiDAR cannot see, so the camera decides that. An 'unknown' LiDAR box takes the camera
    class as it is."""
    if not cam_cls:
        return lidar_cls
    if cam_cls in FURNITURE and lidar_cls not in ("unknown", "structure") and lidar_cls != cam_cls:
        return lidar_cls    # a bench / planter / sign label is weak: it may name a box that has no kind, never overrule a vehicle, a person, a tree ...
    fl, fc = _FAMILY.get(lidar_cls, "unk"), _FAMILY.get(cam_cls, "unk")
    if fl == "unk":
        return cam_cls
    if fl == fc:
        return cam_cls if fl == "two" else lidar_cls
    return cam_cls


# ---------------------------------------------------------------------------------------------- ZED detections


@dataclass
class Det:
    local_id: int
    cls: str
    x: float
    y: float
    axis: float | None  # box long-axis angle in the ego frame, modulo pi (None = unknown)
    l: float
    w: float
    h: float
    conf: float = 0.0
    vel: np.ndarray | None = None  # ZED velocity rotated into ego axes (semantics depend on velocity_source)
    noisy: bool = False  # LiDAR-derived box: its centre jitters as different faces become visible, so smooth harder
    aux: dict | None = None  # LiDAR boxes of a vehicle class: what the cluster looked like before the box was completed (see lidar_objects.vehicle_aux); None = no evidence given
    fixed: bool = False  # a box of the ground-fixed crown map (crowns.py): fixed to the ground, its axis is a real heading (also for tree / bush)
    npts: int = 0  # LiDAR boxes: the number of points of the cluster (0 = not given); the grey gate (grey_gate.py) wants evidence
    lo: float = 0.0  # LiDAR boxes: height of the lowest point of the cluster above the ground (m); a cluster hanging above the ground is overhead clutter


def box_from_corners(c: np.ndarray):
    """8 box corners (ego frame, any order) -> (cx, cy, l, w, h, axis_angle_mod_pi) or None if degenerate.

    The ZED message has no yaw, so the heading comes from the top face: its four corners are ordered around their
    centroid, opposite edges are averaged, and the longer pair defines the heading axis (mod pi; the direction is
    resolved later by the tracker). Does not rely on the SDK's corner numbering."""
    c = np.asarray(c, dtype=float).reshape(-1, 3)
    if c.shape[0] != 8 or not np.isfinite(c).all() or np.abs(c).max() < 1e-6:
        return None
    top = c[np.argsort(c[:, 2])[4:]]
    cen = top.mean(axis=0)
    p = top[np.argsort(np.arctan2(top[:, 1] - cen[1], top[:, 0] - cen[0]))]
    d1 = ((p[1] - p[0]) + (p[2] - p[3])) / 2
    d2 = ((p[2] - p[1]) + (p[3] - p[0])) / 2
    a, b = float(np.hypot(*d1[:2])), float(np.hypot(*d2[:2]))
    if min(a, b) < 0.05:
        return None
    long_v, l, w = (d1, a, b) if a >= b else (d2, b, a)
    mid = c.mean(axis=0)
    return float(mid[0]), float(mid[1]), l, w, float(c[:, 2].max() - c[:, 2].min()), math.atan2(long_v[1], long_v[0]) % math.pi


def _f3(v):
    return np.array([float(a) for a in v][:3])


def detections_from_zed(msg, mount: Mount, drop=_DROP_DEFAULT, min_conf: float = 0.0, velocity_source: str = "differentiate"):
    """zed_msgs/ObjectsStamped (or any object with the same attributes) -> list[Det] in the ego frame."""
    out = []
    for o in msg.objects:
        if int(getattr(o, "tracking_state", 1)) == 3:  # TERMINATE: SDK is about to delete it
            continue
        cls = map_label(o.label, getattr(o, "sublabel", ""), drop)
        if cls is None or float(o.confidence) < min_conf:
            continue
        try:
            corners = np.array([_f3(k.kp) for k in o.bounding_box_3d.corners])
        except Exception:
            corners = None
        geo = box_from_corners(mount.pts(corners)) if corners is not None and corners.shape == (8, 3) else None
        if geo is not None:
            cx, cy, l, w, h, axis = geo
        else:  # fall back to centroid + dimensions_3d (width, height, length)
            pos = _f3(o.position)
            if not np.isfinite(pos).all():
                continue
            e = mount.pts(pos)
            d = _f3(o.dimensions_3d)
            cx, cy, axis = float(e[0]), float(e[1]), None
            w, h, l = (float(abs(v)) for v in d) if np.isfinite(d).all() else (0.0, 0.0, 0.0)
        if not (math.isfinite(cx) and math.isfinite(cy)) or abs(cx) > 250 or abs(cy) > 250:
            continue
        l, w, h = (min(25.0, v) if math.isfinite(v) else 0.0 for v in (l, w, h))  # 0 = unknown, UI uses class defaults
        vel = None
        if velocity_source != "differentiate":
            v = _f3(o.velocity)
            if np.isfinite(v).all() and np.linalg.norm(v) < 100:
                vel = mount.vec(v)[:2]
        out.append(Det(int(o.label_id), cls, cx, cy, axis, l, w, h, float(o.confidence), vel))  # label_id = ZED track id
    return out


# ---------------------------------------------------------------------------------------------- fusion + tracking

VELOCITY_SOURCES = ("differentiate", "zed_absolute", "zed_relative")


def clean_miss_limit(value) -> int:
    """A camera-label miss limit must be a whole number from 1 to 1 000 000 (0 or less would make every LiDAR object
    without a camera label count as "missed" at once). Returns it as an int; raises ValueError otherwise."""
    try:
        ok = (not isinstance(value, bool) and isinstance(value, numbers.Real) and math.isfinite(value)
              and value == int(value) and 1 <= value <= 1_000_000)
    except (TypeError, ValueError, OverflowError):
        ok = False
    if not ok:
        raise ValueError(f"miss_limit must be a whole number from 1 to 1000000, got {value!r}")
    return int(value)
MAX_SPEED = 60.0  # m/s; anything faster is a measurement error, not a vehicle


def _clampv(vx: float, vy: float, lim: float = MAX_SPEED):
    s = math.hypot(vx, vy)
    if not math.isfinite(s):
        return 0.0, 0.0
    return (vx, vy) if s <= lim else (vx * lim / s, vy * lim / s)


_GRID = np.array([(i, j) for i in (-0.8, -0.4, 0.0, 0.4, 0.8) for j in (-0.8, -0.4, 0.0, 0.4, 0.8)])


def box_overlap(a, b) -> float:
    """Share of the SMALLER of two oriented ground boxes (x, y, yaw, length, width) that lies inside the other (sampled on a 5 x 5 grid)."""
    if a[3] * a[4] > b[3] * b[4]:
        a, b = b, a
    ca, sa, cb, sb = math.cos(a[2]), math.sin(a[2]), math.cos(b[2]), math.sin(b[2])
    u, v = _GRID[:, 0] * a[3] / 2, _GRID[:, 1] * a[4] / 2
    dx, dy = a[0] + u * ca - v * sa - b[0], a[1] + u * sa + v * ca - b[1]
    return float((((np.abs(dx * cb + dy * sb) <= b[3] / 2) & (np.abs(dy * cb - dx * sb) <= b[4] / 2))).mean())


def static_point_velocity(x: float, y: float, ego_speed: float, yaw_rate: float):
    """Velocity (ego axes) that a point fixed to the ground appears to have when seen from the moving, turning ego frame:
    p_dot = -v_ego - omega x p  =  (-v + omega*y, -omega*x)."""
    return -ego_speed + yaw_rate * y, -yaw_rate * x


@dataclass
class Track:
    gid: int
    cls: str
    x: float
    y: float
    l: float
    w: float
    h: float
    t: float
    yaw: float | None = None
    vx: float = 0.0  # velocity relative to the ego frame (what you would measure from the car), m/s
    vy: float = 0.0
    n: int = 1
    last: float = 0.0
    votes: dict = field(default_factory=dict)
    flip_n: int = 0
    vref: tuple | None = None  # (x, y, t) of the measurement the velocity was last differentiated from
    seen: dict = field(default_factory=dict)  # camera -> (local id, time) of its latest sighting
    noisy: bool = False
    nv: int = 0  # velocity updates so far (the first ones are averaged, later ones smoothed)
    cam_votes: dict = field(default_factory=dict)  # camera class -> decayed sum of detector confidences
    cam_t: float = -1e9  # when a camera detection last matched this track
    cam_miss: int = 0  # consecutive camera frames in which the track was in clear view but no detection matched
    ax: float = 0.0  # LiDAR tracks: a ground-fixed anchor (ego frame) that follows the centre slowly; a fixed thing stays close to it
    ay: float = 0.0
    dev: float = 0.0  # smoothed distance of the detections from the anchor
    calm: int = 0  # consecutive updates whose centre stayed near the anchor
    jump_n: int = 0  # consecutive updates whose centre was a big jump away from the prediction
    static: bool = False  # LiDAR tracks: judged fixed to the ground (shown at the anchor, velocity = the ground's own apparent velocity)
    yaw_pend: int = 0  # consecutive updates that asked for a big heading change
    shadow: bool = False  # not shown: it lies inside a bigger shown box (see Tracker._unshadow)
    pub: tuple | None = None  # LiDAR tracks: what the viewer was last given (t, x, y, yaw, l, w, h); see Tracker._hold_output
    ev: "VehicleEvidence | None" = None  # LiDAR tracks, Tracker(vehicle_evidence=True): what the track has shown over time (see VehicleEvidence)
    alt: dict | None = None  # LiDAR tracks with a vehicle-class reading: what the track is if it is not a vehicle (smoothed Det.aux['alt']; see Tracker._alt_update)
    show_alt: bool = False   # the last snapshot drew the track as that (the vehicle claim is not earned) instead of as a vehicle
    fol_shown: bool = False   # foliage tidy: a tree / bush track has passed the minimum age once (it is then shown for the rest of its life)
    nest: int = 0             # foliage tidy: consecutive updates in which this track lay inside a bigger foliage track
    fixed: bool = False       # the track is a crown of the crown map (Det.fixed): the foliage tidy leaves it to crowns.py (no age, no nest deletion)
    crown_side: float = 0.0   # the longest side of the last box the crown map gave this track (the map's own cap, crowns.max_side, already holds for it)
    born: float = 0.0         # grey gate: when the track began
    pts: float = 0.0          # grey gate: points of its detections (smoothed)
    lo: float = 0.0           # grey gate: height of the lowest point of its detections above the ground (smoothed)
    g_on: bool = False        # grey gate: the box has earned the draw (and when it last passed: g_t)
    g_t: float = -1e9


class VehicleEvidence:
    """What a LiDAR track has shown over time that makes "vehicle" a claim it has earned (one per LiDAR track; used by Tracker when
    vehicle_evidence is on). The per-frame detector names a vehicle from the footprint and height of ONE cluster, and a wall stub, a hedge or a
    tree stem passes that for a frame or two as the view changes: 1.3 vehicle boxes per message in two recordings that hold no vehicle at all
    (docs/02-bridge-lidar.md). A track earns the claim in one of two ways, and keeps it while the reason holds:

      moving   its centre travels at least MOVE_SPEED m/s over the ground (the ego motion integrated by the tracker, so a moving ego does not
               fake it) for MOVE_HITS updates in a row, and it read as a vehicle in MOVE_SHARE of the readings in that time. Sticky for the life
               of the track (a car that stops at a light stays a car).
      steady   in the last `window` seconds at least STEADY_SHARE of its readings were a vehicle that does not look like foliage (its points lie on
               flat faces, planar >= PLANAR_MIN, or do not scatter, sca <= SCATTER_MAX; a visible stretch of LONG_FLAT m or more has to be flat), did not touch the range limit (a cluster cut there can
               be any length), did not sit on a published building outline (aux['outline'] <= OUTLINE_MIN), and at least CLEAR_HITS of them had
               a clear gap (>= GAP_MIN) to every other cluster. Lost again when fewer than STEADY_KEEP of the last KEEP_S seconds pass.
      fast     the same track earns it sooner when, over the last FAST_S seconds, at least FAST_N readings in a row were vehicle readings that
               show a flat face (planar >= FAST_PLANAR), at least FAST_CLEAR of them with a clear gap: a vehicle's own flat face seen again and
               again, not a flicker of foliage. (Added when the evidence of the two earlier candidates was combined: the window alone made a
               parked simulated car wait 1.1 s; with this way the median is 5 frames. See docs.)
    Until a track has earned the claim it is drawn as what the same points are otherwise (Det.aux['alt'], Tracker._alt_update), never as a
    completed vehicle box.
    A reading without aux (a detector that gives none) counts as passing the shape tests: only the time and the class are then evidence.
    Not measured: real vehicles. The thresholds were chosen on two recordings that hold no vehicle (false alarms only) and on simulated cars,
    suvs, vans, trucks and buses, so the cost (the delay before a parked vehicle is drawn as a car) is a simulator number.
    """

    MOVE_SPEED = 3.0      # m/s over the ground
    MOVE_T = 1.0          # s: the displacement is measured over about this long (the reading it is measured from is MOVE_MIN to MOVE_T + 0.6 s old)
    MOVE_MIN = 0.8        # s
    MOVE_HITS = 2         # consecutive updates that satisfy the speed test
    MOVE_SHARE = 0.7      # share of the readings in that time that were a vehicle ...
    MOVE_OK = 0.5         # ... and share of them that passed the shape tests
    STEADY_SHARE = 0.6
    MIN_READINGS = 4      # at least this many readings in the window (fewer when the window is so short that a LiDAR frame time of NOMINAL_DT cannot give that many, see __init__)
    NOMINAL_DT = 0.1      # s: the frame time the window is sized for (a Livox MID-360 publishes at 10 Hz)
    PLANAR_MIN = 0.5
    SCATTER_MAX = 0.35
    LONG_FLAT = 6.0       # m: a stretch this long that is seen has to be flat whatever its scattering (an 11.8 m "bus" of the recordings was a building stretch)
    OUTLINE_MIN = 1.5     # m
    GAP_MIN = 0.6         # m: a clear gap around the box
    CLEAR_HITS = 2
    STEADY_KEEP = 0.5
    KEEP_S = 3.0
    NEUTRAL = 1           # 1 = a reading of class 'unknown' (the detector's own gate / evidence rules demoted that frame's cluster: a sparse or oddly cut view of a
                          # vehicle looks like this too) is not counted for or against the claim; 0 = it counts as a failed reading
    FAST_S = 0.4          # s: the fast way to the claim: this many seconds of readings ...
    FAST_N = 3            # ... at least this many of them, every one a vehicle reading with a flat face (planar >= FAST_PLANAR) ...
    FAST_PLANAR = 0.8
    FAST_CLEAR = 2        # ... and this many with a clear gap

    __slots__ = ("window", "min_n", "min_span", "hist", "votes", "long", "moved", "steady", "mover_n")

    def __init__(self, window: float = 0.7):
        self.window = float(window)
        # How many readings, spread over how long, the window route needs. For the default 0.7 s this is MIN_READINGS readings over 0.9 * window; for a
        # window of a few frame times the same numbers could never be met (the readings of a 10 Hz sensor come in steps of NOMINAL_DT: a 0.25 s window holds
        # 3 of them over 0.2 s, less than 0.9 * 0.25 s), and the setting would work for 0.3 and not for 0.35, so both follow what the sensor can deliver.
        k = int(math.floor(self.window / self.NOMINAL_DT + 1e-9))
        self.min_n = max(2, min(self.MIN_READINGS, k + 1))
        self.min_span = min(0.9 * self.window, 0.9 * k * self.NOMINAL_DT)
        self.hist: deque = deque()    # (t, world x, world y, vehicle reading, passes the shape tests)
        self.votes: deque = deque()   # (t, vehicle reading that passes, has a clear gap), one extra sample older than the window
        self.long: deque = deque()    # (t, passes) over KEEP_S
        self.moved = False
        self.steady = False
        self.mover_n = 0

    @property
    def earned(self) -> bool:
        return self.moved or self.steady

    @classmethod
    def passes(cls, aux) -> bool:
        """The shape tests of one reading (see the class doc)."""
        if not aux:
            return True
        if aux.get("planar", 1.0) < cls.PLANAR_MIN and (aux.get("sca", 0.0) > cls.SCATTER_MAX or aux.get("vl", 0.0) >= cls.LONG_FLAT):
            return False
        if aux.get("edge", 0):
            return False
        o = aux.get("outline")
        return not (o is not None and o <= cls.OUTLINE_MIN)

    def update(self, t: float, wx: float, wy: float, vehicle: bool, aux, neutral: bool = False) -> bool:
        if neutral and not self.moved and not self.steady and self.NEUTRAL:   # a reading that says nothing about a vehicle either way (see NEUTRAL): not counted
            return False
        ok = vehicle and self.passes(aux)
        clear = ok and (not aux or aux.get("gap", 3.0) >= self.GAP_MIN)
        h, v, lg = self.hist, self.votes, self.long
        h.append((t, wx, wy, vehicle, ok))
        while len(h) > 1 and h[0][0] < t - (self.MOVE_T + 0.6):
            h.popleft()
        strong = ok and (not aux or aux.get("planar", 1.0) >= self.FAST_PLANAR)
        v.append((t, ok, clear, strong))
        while len(v) > 1 and v[1][0] < t - max(self.window, self.FAST_S):
            v.popleft()
        lg.append((t, ok))
        while len(lg) > 1 and lg[0][0] < t - self.KEEP_S:
            lg.popleft()
        if not self.moved:
            self._move(t, wx, wy)
        if not self.steady:
            w = [q for q in v if q[0] >= t - self.window - 1e-9]
            n = len(w)
            if (n >= self.min_n and t - w[0][0] >= self.min_span and sum(q[1] for q in w) >= self.STEADY_SHARE * n
                    and sum(q[2] for q in w) >= self.CLEAR_HITS):
                self._earn(v, lg, t - max(self.window, self.FAST_S) - 1e-9)
            else:    # fast way: a short run of readings that all show a flat face (and a clear gap): a vehicle's own, not a flicker of foliage
                f = [q for q in v if q[0] >= t - self.FAST_S - 1e-9]
                if (len(f) >= self.FAST_N and t - f[0][0] >= 0.75 * self.FAST_S and all(q[3] for q in f) and sum(q[2] for q in f) >= self.FAST_CLEAR):
                    self._earn(v, lg, t - max(self.window, self.FAST_S) - 1e-9)
        elif len(lg) >= 8 and lg[-1][0] - lg[0][0] >= 0.9 * self.KEEP_S and sum(q[1] for q in lg) < self.STEADY_KEEP * len(lg):
            self.steady = False     # lost; the long memory is emptied when the claim is earned again (_earn)
        return self.earned

    def _earn(self, v: deque, lg: deque, since: float):
        """The steady claim is earned: from now on it is judged on the readings that earned it (the long memory holds them and nothing older). Without that
        a claim won back by the short window after a long bad spell was lost again by the next update, because the 3 s share was still under half
        (car / unknown / car for 5 to 12 frames)."""
        self.steady = True
        lg.clear()
        lg.extend((q[0], q[1]) for q in v if q[0] >= since)

    def _move(self, t: float, wx: float, wy: float):
        h = self.hist
        old = next((q for q in h if self.MOVE_MIN <= t - q[0] <= self.MOVE_T + 0.6), None)
        if old is None:
            self.mover_n = 0
            return
        win = [q for q in h if q[0] >= old[0]]
        speed = math.hypot(wx - old[1], wy - old[2]) / max(t - old[0], 1e-6)
        n = len(win)
        if speed >= self.MOVE_SPEED and sum(q[3] for q in win) >= self.MOVE_SHARE * n and sum(q[4] for q in win) >= self.MOVE_OK * n:
            self.mover_n += 1
            if self.mover_n >= self.MOVE_HITS:
                self.moved = True
        else:
            self.mover_n = 0


class Tracker:
    """Merges ZED detections from several cameras into one set of tracks with stable ids.

    ZED ids are per camera and are not stable across cameras, so each (camera, local id) is mapped to a global id.
    A mapped id is trusted only while the detection stays near its track (ids get reused). A detection without a usable
    mapping is matched to the nearest compatible track that no other live object of the same camera is using; this
    handles two cameras seeing the same car and the ZED re-issuing an id after an occlusion."""

    UNCONFIRMED = ("keep", "unknown", "drop")

    # Steadiness of LiDAR (noisy) tracks. A LiDAR box jitters (faces appear and vanish as the car moves), and the viewer draws what
    # it is given, so the tracker has to be the calm part. Measured on a replay of a recorded run (docs/02-bridge-lidar.md).
    POS_GAIN = (0.6, 0.25, 0.2)   # blend of a new centre into the track: while young (n < 4), moving, fixed to the ground
    SIZE_GAIN = 0.1               # (ZED / camera tracks keep 0.6 and 0.2)
    YAW_GAIN = 0.2
    YAW_JUMP = math.radians(45)   # a heading change bigger than this needs YAW_JUMP_N updates in a row (a box flipping between its two axes)
    YAW_JUMP_N = 4
    YAW_HOLD = math.radians(12)   # a static track keeps its heading for smaller changes
    JUMP = (0.8, 0.2)             # a centre this far (a + b * length, m) from the prediction is held back ...
    JUMP_N = 3                    # ... until it has been seen this many updates in a row (a long object's centre flips as its ends come and go)
    ANCHOR_GAIN = 0.12            # how fast the anchor follows the detections (a mover leaves it behind, a fixed thing does not)
    STATIC_DEV = (0.3, 0.04)      # static while the detections stay within a + b * length (m) of the anchor (smoothed), after STATIC_N updates
    STATIC_N = 5                  # ... and every one of the last STATIC_N centres was within 1.5 times that
    STATIC_LEAVE = 1.6            # ... and moving again beyond this multiple of that
    CLASS_MARGIN = 1.3            # a challenger class needs this much more vote than the shown one to replace it
    # Class vote of LiDAR tracks. The detector's class of one object changes with the view (tree <-> structure <-> unknown <-> a wall named
    # truck: 119-153 changes per track-minute raw), so a LiDAR track remembers longer and is stricter about the changes that are least backed by data.
    CLASS_DECAY_LIDAR = 0.97      # per update (0.92 for camera tracks)
    CLASS_MARGIN_LIDAR = 1.5      # challenger / shown votes needed, generally
    CLASS_MARGIN_KIND = 2.5       # ... between tree / bush / pole / structure, and between vehicle subtypes (the split is not what the detector measured well)
    CLASS_MARGIN_RISKY = 2.5      # ... to 'unknown' from a named class, and to van / truck / bus from something else (a wall of truck size)
    CLASS_YOUNG_N = 8             # a track with fewer hits than this uses CLASS_MARGIN_LIDAR for every change except one to van / truck / bus (little history to protect, the view is still building up)
    CLASS_WEIGHT_MIN = 0.3        # a sparse detection (conf = points / 30 below 1) votes with at least this weight
    CLASS_KINDS = frozenset(("tree", "bush", "pole", "structure"))
    CLASS_HEAVY = frozenset(("van", "truck", "bus"))
    CLASS_VEHICLES = frozenset(("car", "suv", "van", "truck", "bus"))
    GATE_PER_METRE = 0.35         # a long LiDAR object's centre moves more: its gate grows by this much per metre of its length
    COAST_NOISY = 0.8             # LiDAR tracks are kept this fraction of `timeout` without a detection (longer shows ghosts next to new ids)
    MIN_HITS_NOISY = 3
    # Lifetime and duplicates of LiDAR tracks: what is shown, and for how long
    SHADOW = (0.5, 0.05)          # a slow LiDAR box that lies this much (share of the smaller box; on, off) inside a bigger shown box is not shown: two clusters of one
                                  # thing overlap for seconds and flicker on and off separately (0 = off). It is still tracked, and shown again once the two part
    SHADOW_SPEED = 1.0            # ... unless it moves faster than this (m/s over the ground) of its own
    SHADOW_EXEMPT = frozenset(("ped", "two", "cone"))   # ... or the camera has named it one of these (families, see _FAMILY): a person at the edge of a crown is not a duplicate of it
    COAST_STATIC = 1.2            # a LiDAR box that is fixed to the ground is kept this long (s) without a detection (others: timeout * COAST_NOISY); it is carried along with the
                                  # ground meanwhile, so it comes back as the same id instead of a new one (0 = off)
    # Hysteresis on what is PUBLISHED (the tracker state above is untouched): a published value only moves when the estimate has really moved away from it.
    POS_DEAD = (0.06, 0.006)      # the published centre holds still (fixed to the ground) while the estimate is within a + b * length (m) of it ...
    POS_DEV = 0.5                 # ... plus this much of the smoothed jitter of the detections around the anchor (static kinds: a noisier box gets a wider dead zone)
    POS_FADE = 3.0                # ... and the dead zone shrinks to nothing as the track's ground speed (m/s) approaches this (a mover is not held back)
    SLEW_STATIC = 2.0             # the published centre of a track judged static glides to a new place at most this fast (m/s) ...
    SLEW_REACH = 6.0              # ... unless the place is further than this (m): that is another object, or a mislabelled mover that must not be left behind
    SIZE_DEAD = (0.05, 0.04)      # a published size holds while the estimate is within a + b * size (m) of it ...
    SIZE_SHRINK = 2.0             # ... and a fixed thing (static kind) needs this many times as much to get smaller (its visible extent only grows as more of it is seen)
    YAW_DEAD = (0.07, 0.2)        # published heading holds while within this (rad): box-axis classes, classes whose heading comes from the velocity
    YAW_SLEW = 1.0                # rad/s: the heading of those classes and of static tracks turns at most this fast
    YAW_LOOSE = ("pedestrian", "unknown", "cone", "tree", "bush", "pole")
    # Foliage tidy (foliage_tidy; settings tracker.* in bridge_params.yaml). Trees and bushes are fixed to the ground but their detections are not steady:
    # one crown comes as a box that turns, grows and shrinks, or as 2-3 fragments one frame and one lump the next, and the detector loses a whole crown for
    # seconds when its cluster merges into one longer than 12 m. Measured on the recordings (base): about 110 ids per minute for about 9 boxes on screen,
    # boxes up to 12 m. Everything here works on the boxes the tracker is given (the points are not available at this stage), so it can only regularise
    # what was detected, not look again: a box that is capped is cut around ITS centre, which need not be the densest part of the foliage.
    # No published algorithm is used; the parts (cap, minimum age, coasting, nested-box merging, sticky class) are plain track management. Parts tried and dropped: tiling
    # a long box into crown-sized pieces (more boxes, more ids, 4 times the overlaps) and dropping detections that lie inside a bigger tree box (no effect on ids).
    FOL_NEST = 0.6                # two foliage tracks: the smaller lies this much inside the bigger for FOL_NEST_N updates in a row -> the smaller is a duplicate: deleted
    FOL_NEST_N = 4
    FOL_MIN_HITS = 12             # a tree / bush is shown only after this many detections (1.2 s of a 10 Hz LiDAR; a person or a cone is not held back)
    FOL_CAP = 5.0                 # published tree / bush boxes are never longer or wider than this (m)
    MAX_OBJECTS = 150             # per message (0 = no limit); over it the least important go first: foliage, structures, unknown, ... people, cones and vehicles last
    FOL_COAST = 8.0               # an established (FOL_COAST_N detections) tree / bush that is fixed to the ground is kept this long (s) without a detection: the detector drops a whole
    FOL_COAST_FIXED = 4.0         # a crown track of the crown map (Det.fixed) is kept this long at most: the map's own coasting is shorter, and a track that lingers where the map re-cut its crowns overlaps the new ones
    FOL_COAST_N = 20              # crown for seconds when its cluster merges into a long one (over 12 m: dropped), and a new id would start when it comes back
    FOL_STICKY_N = 30             # a LiDAR track with this many detections changes between tree / bush / pole / structure only with this many times the votes of the shown class
    FOL_STICKY_MARGIN = 4.0
    FOL_TIDY_PARTS = ("nest", "age", "cap", "coast", "sticky")

    def __init__(self, gate=1.8, id_gate=4.0, timeout=0.8, min_hits=2, velocity_source="differentiate",
                 cam_min_mass=0.9, cam_ttl=120.0, unconfirmed="keep", miss_limit=8, vehicle_evidence=False, evidence_seconds=0.7,
                 foliage_tidy=True, foliage_max_size=None, foliage_min_hits=None, foliage_coast=None, max_objects=None, grey_gate=False, grey_age=None):
        if velocity_source not in VELOCITY_SOURCES:
            raise ValueError(f"velocity_source must be one of {VELOCITY_SOURCES}, got {velocity_source!r}")
        if unconfirmed not in self.UNCONFIRMED:
            raise ValueError(f"unconfirmed must be one of {self.UNCONFIRMED}, got {unconfirmed!r}")
        miss_limit = clean_miss_limit(miss_limit)
        self.gate, self.id_gate, self.timeout, self.min_hits, self.vsrc = gate, id_gate, timeout, min_hits, velocity_source
        # camera labels (see apply_camera): a label needs this much summed confidence, stays this long without a new
        # match, and a LiDAR object the camera clearly cannot see for `miss_limit` frames is handled per `unconfirmed`
        self.cam_min_mass, self.cam_ttl, self.unconfirmed, self.miss_limit = cam_min_mass, cam_ttl, unconfirmed, miss_limit
        self.foliage_tidy = bool(foliage_tidy)
        self.tidy_errors = 0   # times a part of the foliage tidy raised (a failure in the nest merge switches the whole tidy off; the node reports it in the log)
        self.tidy_parts = set(self.FOL_TIDY_PARTS)   # which parts of the tidy run (all by default; the tests and the evaluation switch single parts off)
        for name, value in (("FOL_CAP", foliage_max_size), ("FOL_MIN_HITS", foliage_min_hits), ("FOL_COAST", foliage_coast), ("MAX_OBJECTS", max_objects)):
            if value is not None:
                setattr(self, name, value)   # an instance value over the class default
        # grey gate (grey_gate.py): an unknown / small structure box is drawn only when it has earned it. grey_context = a callable (x, y, r) -> (distance to the
        # nearest building outline or None, foliage evidence, distance to the nearest tall wall column or None) the node sets; None = the context rules are off
        self.grey_gate = bool(grey_gate)
        self.grey_cfg = grey_rules.GreyCfg()
        if grey_age is not None and math.isfinite(float(grey_age)) and float(grey_age) >= 0.0:
            self.grey_cfg.age = float(grey_age)
            self.grey_cfg.age_mid = min(self.grey_cfg.age_mid, self.grey_cfg.age)
            self.grey_cfg.age_big = min(self.grey_cfg.age_big, self.grey_cfg.age)
        self.grey_context = None
        self.grey_errors = 0
        self.grey_counts: dict[str, int] = {}   # why grey boxes were held back (reason -> decisions), for the log and the evaluation
        self.tracks: dict[int, Track] = {}
        self.map: dict[tuple, int] = {}
        self._next = 1
        self._ego = 0.0
        # vehicle evidence (see VehicleEvidence): a LiDAR track is shown as a vehicle class only after it has earned it. The ego motion is integrated here
        # (speed and yaw rate of every update) so that the world position of a box can be followed without an odometry pose.
        self.vehicle_evidence = bool(vehicle_evidence)
        self.evidence_seconds = max(0.2, min(10.0, float(evidence_seconds))) if math.isfinite(float(evidence_seconds)) else 0.7
        self.evidence_errors = 0
        self._pose = [0.0, 0.0, 0.0]   # ego pose in a frame fixed to the ground: x, y, heading
        self._pose_t: float | None = None

    # ---- public
    def update(self, src, dets, t: float, ego_speed: float, yaw_rate: float = 0.0):
        self.prune(t)
        self._ego = ego_speed
        self._advance_pose(t, ego_speed, yaw_rate)
        touched: set[int] = set()
        present = {d.local_id for d in dets if d.local_id >= 0}
        tidy = self.foliage_tidy and src == "lidar"

        def mapped(d):
            return d.local_id >= 0 and self.map.get((src, d.local_id)) in self.tracks

        # detections with a known id go first, so a newly appearing object cannot take an existing object's track
        for d in sorted(dets, key=lambda q: (not mapped(q), -q.conf)):
            tr = None
            if d.local_id >= 0:
                tr = self.tracks.get(self.map.get((src, d.local_id), -1))
                if tr is not None and (tr.gid in touched or self._dist(tr, d, t) > self.id_gate):
                    tr = None  # duplicate id within one frame, or the id now belongs to something else
            if tr is None:
                tr = self._nearest(d, src, t, touched, present)
            if tr is None:
                tr = self._new(d, t, ego_speed, yaw_rate)
            else:
                self._apply(tr, d, t, ego_speed, yaw_rate)
            if d.local_id >= 0:
                self.map[(src, d.local_id)] = tr.gid
            tr.seen[src] = (d.local_id, t)
            if d.fixed:
                tr.fixed = True
                tr.crown_side = max(d.l, d.w)
            touched.add(tr.gid)
        for tr in self.tracks.values():   # a fixed box nobody saw in this scan stays on the ground: carry it along with the ego motion (it used to freeze in the ego frame)
            if tr.gid not in touched and tr.noisy and tr.static and tr.t < t:
                dtc = min(t - tr.t, 0.5)
                ca, sa = math.cos(-yaw_rate * dtc), math.sin(-yaw_rate * dtc)
                for xn, yn in (("x", "y"), ("ax", "ay")):
                    px, py = getattr(tr, xn) - ego_speed * dtc, getattr(tr, yn)
                    setattr(tr, xn, ca * px - sa * py)
                    setattr(tr, yn, sa * px + ca * py)
                if tr.yaw is not None:   # its heading is fixed to the ground too: it turns the other way when the ego turns
                    tr.yaw = wrap(tr.yaw - yaw_rate * dtc)
                tr.vx, tr.vy = static_point_velocity(tr.x, tr.y, ego_speed, yaw_rate)
                tr.t = t
        if tidy:
            try:
                self._merge_nested_foliage()
            except Exception:
                self.foliage_tidy = False
                self.tidy_errors += 1
        if len(self.map) > 4096:  # forget mappings to tracks that no longer exist
            self.map = {k: g for k, g in self.map.items() if g in self.tracks}

    # ---- camera labels (LiDAR tracks only)
    def camera_class(self, tr: Track, now: float):
        """The class the camera has settled on for this track, or None (never labelled, too weak, or too old)."""
        if not tr.cam_votes or now - tr.cam_t > self.cam_ttl:
            return None
        cls = max(tr.cam_votes, key=tr.cam_votes.get)
        return cls if tr.cam_votes[cls] >= self.cam_min_mass else None

    def shown_class(self, tr: Track, now: float):
        """Class to display: the LiDAR class merged with the camera's, or per `unconfirmed` for an object the camera
        keeps failing to see. None = do not show."""
        tr.show_alt = False   # before every return: a stale True would draw an 'unknown' (or an earned vehicle) with the visible extent of the earlier alt box
        cam = self.camera_class(tr, now)
        if cam is None and tr.noisy and tr.cam_miss >= self.miss_limit and tr.cls not in STATIC_KINDS:  # a COCO detector cannot name trees, poles or walls: not seeing them says nothing
            if self.unconfirmed == "drop":
                return None
            if self.unconfirmed == "unknown":
                return "unknown"
        cls = merge_class(tr.cls, cam)
        if self.vehicle_evidence and cls in self.CLASS_VEHICLES and tr.noisy and tr.ev is not None and not tr.ev.earned \
                and _FAMILY.get(cam or "", "") != "veh":   # a camera that names a vehicle is evidence of its own
            # the footprint looked like a vehicle, but the track has not shown over time that it is one: it is drawn as what it is otherwise (the visible
            # extent, named tree / bush / structure / pole, or unknown), or not at all (too small, on a building outline or a crown); without that
            # information (a detector that gives none) as the grey 'unknown' box of the vehicle's own size
            st = tr.alt
            if st is None or st["off"] is None and not st["votes"]:
                return "unknown"
            best = max(st["votes"], key=st["votes"].get)
            if best == "none" or st["off"] is None:
                return None
            tr.show_alt = True
            return merge_class(best, cam)
        return cls

    def states_at(self, t: float):
        """Live LiDAR-sourced tracks as they were at time `t` (the camera frame's time), by moving each back along its
        velocity relative to the ego frame. Returns [(gid, x, y, yaw, l, w, h, lidar class)]."""
        out = []
        for tr in self.tracks.values():
            if tr.n < self.min_hits or not tr.noisy:
                continue
            dt = max(-1.5, min(t - tr.t, 1.5))
            out.append((tr.gid, tr.x + tr.vx * dt, tr.y + tr.vy * dt, tr.yaw or 0.0, tr.l, tr.w, tr.h, tr.cls))
        return out

    def apply_camera(self, matches, seen_unmatched, t: float):
        """matches: [(gid, class or None, confidence)] for tracks a 2D detection was matched to; seen_unmatched: gids that were
        in clear view of the camera and had no detection. Votes decay a little at every camera frame."""
        for gid, cls, conf in matches:
            tr = self.tracks.get(gid)
            if tr is None:
                continue
            if cls is None:  # the detector found something there but not something it can name: it is a real object
                tr.cam_miss = 0
                continue
            tr.cam_votes = {k: v * 0.85 for k, v in tr.cam_votes.items() if v * 0.85 > 0.02}
            tr.cam_votes[cls] = tr.cam_votes.get(cls, 0.0) + float(conf)
            tr.cam_t, tr.cam_miss = t, 0
        for gid in seen_unmatched:
            tr = self.tracks.get(gid)
            if tr is None:
                continue
            tr.cam_miss += 1
            if tr.cam_votes:  # a label that the camera stops confirming fades out slowly
                tr.cam_votes = {k: v * 0.93 for k, v in tr.cam_votes.items() if v * 0.93 > 0.02}

    def prune(self, now: float):
        for gid in [g for g, k in self.tracks.items() if now - k.last > self._coast(k)]:
            del self.tracks[gid]

    def _coast(self, k: Track) -> float:
        """How long a track survives without a detection."""
        if not k.noisy:
            return self.timeout
        if self.foliage_tidy and "coast" in self.tidy_parts and k.static and k.cls in FOLIAGE and k.n >= self.FOL_COAST_N:
            return max(min(self.FOL_COAST, self.FOL_COAST_FIXED) if k.fixed else self.FOL_COAST, self.COAST_STATIC)
        return max(self.timeout * self.COAST_NOISY, self.COAST_STATIC) if k.static else self.timeout * self.COAST_NOISY

    def snapshot(self, now: float, ego_speed: float, yaw_rate: float = 0.0):
        """Live tracks as world-state objects, extrapolated to `now`; vx/vy are over-ground velocity in ego axes."""
        self.prune(now)
        out = []
        for tr in sorted(self.tracks.values(), key=lambda k: k.gid):
            if tr.n < max(self.min_hits, self.MIN_HITS_NOISY if tr.noisy else 0):
                continue
            age = max(0.0, min(now - tr.t, 0.3))
            vx, vy = _clampv(*self._abs(tr, ego_speed, yaw_rate))
            cls = self.shown_class(tr, now)
            if cls is None:
                continue
            tidy = self.foliage_tidy and tr.noisy and cls in FOLIAGE
            if tidy and not tr.fol_shown and not tr.fixed:
                if "age" in self.tidy_parts and tr.n < self.FOL_MIN_HITS:
                    continue
                tr.fol_shown = True
            x, y, yaw, l, w, h = tr.x + tr.vx * age, tr.y + tr.vy * age, tr.yaw or 0.0, tr.l, tr.w, tr.h
            if tr.show_alt:   # not (yet) a vehicle: the box of what was seen, not the completed vehicle
                st = tr.alt
                x, y, yaw, l, w = x + st["off"][0], y + st["off"][1], math.atan2(st["s2"], st["c2"]) / 2, st["l"], st["w"]
            if tr.noisy and self.vsrc == "differentiate" and not tr.fixed:
                x, y, vx, vy, yaw, l, w, h = self._hold_output(tr, cls, now, x, y, vx, vy, yaw, l, w, h, ego_speed, yaw_rate)
            if tidy and "cap" in self.tidy_parts:
                cap = max(self.FOL_CAP, tr.crown_side) if tr.fixed else self.FOL_CAP   # a crown of the crown map has its own cap (crowns.max_side): at most that, never cut to less here
                l, w = min(l, cap), min(w, cap)
            out.append({"id": tr.gid, "cls": cls, "x": round(x, 2), "y": round(y, 2),
                        "yaw": round(yaw, 3), "l": round(l, 2), "w": round(w, 2), "h": round(h, 2),
                        "vx": round(vx, 2), "vy": round(vy, 2)})
        out = self._unshadow(out, now) if self.SHADOW[0] else out
        if self.grey_gate and out:
            try:
                out = self._grey_gate(out, now, ego_speed, yaw_rate)
            except Exception:
                self.grey_errors += 1   # the message goes out whole this time
        if self.MAX_OBJECTS and len(out) > self.MAX_OBJECTS:   # a setting of its own (tracker.max_objects): it holds with the foliage tidy off too
            try:
                out = self._limit(out)
            except Exception:
                self.tidy_errors += 1   # the message goes out whole this time
        return out

    def _grey_gate(self, out, now: float, ego_speed: float, yaw_rate: float):
        """Earn the draw (grey_gate.py): leaves out of a snapshot the grey boxes (unknown, small structure) that have not earned it. They are still tracked."""
        cfg, gg = self.grey_cfg, grey_rules
        cand, others = [], []
        for o in out:
            tr = self.tracks.get(o["id"])
            if tr is not None and tr.noisy and not tr.fixed and gg.is_grey(o["cls"], o["l"], o["w"], cfg):
                cand.append((o, tr))
            else:
                others.append(o)
        if not cand:
            return out
        hide, keep, pts, paths = set(), [], {}, set()
        cnt = self.grey_counts
        for o, tr in cand:
            path = gg.in_path(o["x"], o["y"], o["yaw"], o["l"], o["w"], ego_speed, yaw_rate, cfg)
            if path:
                paths.add(o["id"])
            ttc = gg.time_to_contact(o["x"], ego_speed) if path else None
            why = gg.decide(cfg, o, tr.last - tr.born, tr.pts, tr.lo, path, others, self.grey_context, ttc)
            if why is None or (why != "young" and tr.g_on and now - tr.g_t <= cfg.hold):
                if why is None:
                    tr.g_on, tr.g_t = True, now
                keep.append(o)
                pts[o["id"]] = tr.pts
            else:
                tr.g_on = False
                hide.add(o["id"])
            cnt[why or "drawn"] = cnt.get(why or "drawn", 0) + 1
        hide |= gg.merge(cfg, keep, pts, paths)
        return [o for o in out if o["id"] not in hide] if hide else out

    _KEEP_RANK = {"tree": 4, "bush": 4, "structure": 3, "pole": 3, "bench": 3, "planter": 3, "sign": 3, "unknown": 2}

    def _limit(self, out):
        """Per-message limit: keeps MAX_OBJECTS objects, dropping the least important first (foliage, then structures and poles, then unknown; people, cones,
        two-wheelers and vehicles last), the furthest first inside a rank. The result keeps the order of `out`."""
        rank = sorted(range(len(out)), key=lambda i: (self._KEEP_RANK.get(out[i]["cls"], 0), math.hypot(out[i]["x"], out[i]["y"])))
        keep = set(rank[:self.MAX_OBJECTS])
        return [o for i, o in enumerate(out) if i in keep]

    def _unshadow(self, out, now: float | None = None):
        """Leaves out of a snapshot the slow LiDAR boxes that lie inside a bigger shown one (see SHADOW); they are still tracked, nothing else changes.
        Hysteresis per track (`shadow`), so a box does not flicker when the overlap hovers around the limit. A box the camera has named a person, a
        two-wheeler or a cone is never left out (someone standing at the edge of a tree crown is not a duplicate of the crown)."""
        on, off = self.SHADOW
        keep = []
        for o in sorted(out, key=lambda q: -q["l"] * q["w"]):
            tr = self.tracks.get(o["id"])
            hide = False
            if tr is not None and tr.noisy:
                if now is not None and _FAMILY.get(self.camera_class(tr, now) or "", "") in self.SHADOW_EXEMPT:
                    tr.shadow = False
                    keep.append(o)
                    continue
                if math.hypot(o["vx"], o["vy"]) < self.SHADOW_SPEED:
                    lim = off if tr.shadow else on
                    hide = any(math.hypot(b["x"] - o["x"], b["y"] - o["y"]) <= 0.5 * (math.hypot(b["l"], b["w"]) + math.hypot(o["l"], o["w"])) and
                               box_overlap((o["x"], o["y"], o["yaw"], o["l"], o["w"]), (b["x"], b["y"], b["yaw"], b["l"], b["w"])) >= lim for b in keep)
                tr.shadow = hide
            if not hide:
                keep.append(o)
        shown = {o["id"] for o in keep}
        return [o for o in out if o["id"] in shown]

    def _hold_output(self, tr: Track, cls: str, now: float, x, y, vx, vy, yaw, l, w, h, ego_speed: float, yaw_rate: float):
        """Output hysteresis (a LiDAR track only): what goes to the viewer follows the tracker's estimate only when it has really moved.
        Position: the published centre is fixed to the ground (carried along with the ego motion) and is pulled along only when the estimate gets
        further from it than POS_DEAD (wider for a noisy track, none for a fast mover), then it keeps that distance (backlash: a mover is followed,
        a fixed thing does not creep). A track judged static glides to a new place at most SLEW_STATIC fast. Size and heading are held the same way.
        Returns the values to publish; the tracker's own state is not touched."""
        p, tr.pub = tr.pub, None
        if p is not None and not 0.0 <= now - p[0] <= 0.5:
            p = None
        if p is not None:
            dt = now - p[0]
            sx, sy = static_point_velocity(p[1], p[2], ego_speed, yaw_rate)
            px, py = p[1] + sx * dt, p[2] + sy * dt   # the published centre, carried along with the ground
            ex, ey = x - px, y - py
            e = math.hypot(ex, ey)
            fade = max(0.0, 1.0 - math.hypot(vx, vy) / self.POS_FADE)   # a fast mover needs no dead zone (it would only lag)
            r = (self.POS_DEAD[0] + self.POS_DEAD[1] * min(max(tr.l, tr.w), 12.0) + (self.POS_DEV * tr.dev if tr.static and cls in STATIC_KINDS else 0.0)) * fade
            if e <= r:
                x, y, vx, vy = px, py, 0.0, 0.0
            else:
                step = e - r
                if tr.static and e <= self.SLEW_REACH:
                    step = min(step, self.SLEW_STATIC * dt)
                x, y = px + ex / e * step, py + ey / e * step
            pyaw = wrap(p[3] - yaw_rate * dt)   # a heading fixed to the ground turns the other way when the ego turns
            dyaw = wrap(yaw - pyaw)
            ry = self.YAW_DEAD[1] if cls in self.YAW_LOOSE else self.YAW_DEAD[0]
            yaw = pyaw if abs(dyaw) <= ry * fade else wrap(yaw - math.copysign(ry * fade, dyaw))
            if cls in self.YAW_LOOSE or tr.static:
                lim = self.YAW_SLEW * dt
                yaw = wrap(pyaw + max(-lim, min(lim, wrap(yaw - pyaw))))
            sized = []
            for old, new in zip(p[4:7], (l, w, h)):
                up = self.SIZE_DEAD[0] + self.SIZE_DEAD[1] * old
                down = up * (self.SIZE_SHRINK if cls in STATIC_KINDS else 1.0)
                d = new - old
                sized.append(old if -down <= d <= up else (new - up if d > 0 else new + down))
            l, w, h = sized
        tr.pub = (now, x, y, yaw, l, w, h)
        return x, y, vx, vy, yaw, l, w, h

    # ---- vehicle evidence
    def _advance_pose(self, t: float, ego_speed: float, yaw_rate: float):
        """Dead-reckoned ego pose in a ground-fixed frame (only differences over a second or two are used, so drift does not matter)."""
        if not self.vehicle_evidence:
            return
        p, last = self._pose, self._pose_t
        self._pose_t = t
        if last is None or not 0.0 < t - last <= 1.0 or not (math.isfinite(ego_speed) and math.isfinite(yaw_rate)):
            return
        dt = t - last
        mid = p[2] + 0.5 * yaw_rate * dt
        p[0] += ego_speed * math.cos(mid) * dt
        p[1] += ego_speed * math.sin(mid) * dt
        p[2] += yaw_rate * dt

    def _evidence(self, tr: Track, d: Det, t: float):
        """Feed one LiDAR detection of a track to its VehicleEvidence. Never raises: when it fails the track goes back to the old behaviour
        (its class is published as it is) and the failure is counted in evidence_errors."""
        if not self.vehicle_evidence or not d.noisy or self.vsrc != "differentiate":
            return
        try:
            if tr.ev is None:
                tr.ev = VehicleEvidence(self.evidence_seconds)
            x, y, th = self._pose
            c, s = math.cos(th), math.sin(th)
            tr.ev.update(t, x + c * d.x - s * d.y, y + s * d.x + c * d.y, d.cls in self.CLASS_VEHICLES, d.aux, d.cls == "unknown")
            if d.aux is not None and "alt" in d.aux:
                self._alt_update(tr, d.aux["alt"], d)
        except Exception:
            tr.ev = None
            tr.alt = None
            self.evidence_errors += 1

    ALT_DECAY = 0.9     # per reading: the votes for what an unearned vehicle box is
    ALT_GAIN = 0.25     # smoothing of its offset from the vehicle box, size and heading

    def _alt_update(self, tr: Track, alt, d: Det):
        """One reading of what a vehicle-class track is if it is not a vehicle (Det.aux['alt'] = (class, cx, cy, heading, l, w) or None): votes for the class
        ('none' = not worth showing), and the centre offset from the vehicle box (ego axes), size and heading of the visible extent, smoothed."""
        st = tr.alt
        if st is None:
            st = tr.alt = {"votes": {}, "off": None, "l": 0.0, "w": 0.0, "c2": 1.0, "s2": 0.0}
        v = {k: q * self.ALT_DECAY for k, q in st["votes"].items() if q * self.ALT_DECAY > 0.05}
        v[alt[0] if alt else "none"] = v.get(alt[0] if alt else "none", 0.0) + 1.0
        st["votes"] = v
        if not alt:
            return
        _, cx, cy, a, l, w = alt
        if st["off"] is None:
            st["off"], st["l"], st["w"], st["c2"], st["s2"] = [cx - d.x, cy - d.y], l, w, math.cos(2 * a), math.sin(2 * a)
            return
        g = self.ALT_GAIN
        st["off"][0] += g * (cx - d.x - st["off"][0])
        st["off"][1] += g * (cy - d.y - st["off"][1])
        st["l"] += g * (l - st["l"])
        st["w"] += g * (w - st["w"])
        st["c2"] += g * (math.cos(2 * a) - st["c2"])      # a heading is mod pi: smooth the doubled angle
        st["s2"] += g * (math.sin(2 * a) - st["s2"])

    # ---- internals
    @staticmethod
    def _abs(tr: Track, ego_speed: float, yaw_rate: float):
        sx, sy = static_point_velocity(tr.x, tr.y, ego_speed, yaw_rate)
        return tr.vx - sx, tr.vy - sy

    def _rel_from_zed(self, d: Det, ego_speed: float, yaw_rate: float):
        if d.vel is None:
            return None
        vx, vy = float(d.vel[0]), float(d.vel[1])
        if self.vsrc == "zed_absolute":
            sx, sy = static_point_velocity(d.x, d.y, ego_speed, yaw_rate)
            vx, vy = vx + sx, vy + sy
        return _clampv(vx, vy)

    def _dist(self, tr: Track, d: Det, t: float):
        age = max(0.0, min(t - tr.t, 0.5))
        best = math.hypot(tr.x + tr.vx * age - d.x, tr.y + tr.vy * age - d.y)
        if tr.n < 4:  # velocity not known yet: also try 'it is stationary' (drifts back at our speed) and 'it moves with us'
            best = min(best, math.hypot(tr.x - self._ego * age - d.x, tr.y - d.y), math.hypot(tr.x - d.x, tr.y - d.y))
        return best

    def _nearest(self, d: Det, src, t: float, touched, present):
        best, best_d = None, float("inf")
        for tr in self.tracks.values():
            # LiDAR-only classes flip between families (car / bicycle / unknown) as the view changes, so for those only
            # the position decides; camera classes are reliable enough to keep different kinds apart
            if tr.gid in touched or not (d.noisy or tr.noisy or _compatible(tr.cls, d.cls)):
                continue
            if tr.fixed and not d.fixed:
                continue   # a crown of the crown map is only updated by its own detections: a per-frame box that lies near it is another thing (or is suppressed)
            if d.fixed and not tr.fixed and tr.cls not in FOLIAGE:
                continue   # and a crown takes over only a per-frame TREE / BUSH track (the hand-over: the crown keeps the id the viewer already knows)
            own = tr.seen.get(src)
            if own and own[0] != d.local_id and own[0] in present and t - own[1] < 0.3:
                continue  # this camera is still reporting that track under another id in this very frame
            dist = self._dist(tr, d, t)
            gate = self.gate * 1.4 if tr.n < 4 else self.gate  # young tracks have no velocity yet: wider gate
            if d.noisy and tr.noisy:
                gate += self.GATE_PER_METRE * min(max(tr.l, d.l), 12.0)
            if dist < gate and dist < best_d:
                best, best_d = tr, dist
        return best

    # ---- foliage tidy
    def _merge_nested_foliage(self):
        """Two foliage tracks whose boxes lie on each other for FOL_NEST_N updates in a row are one crown: the smaller one (the younger one when they are
        about as big) is deleted. The bigger one is not touched."""
        if "nest" not in self.tidy_parts:
            return
        fol = [tr for tr in self.tracks.values() if tr.noisy and tr.cls in FOLIAGE and tr.n >= 3]
        nested = set()
        for i, a in enumerate(fol):
            for b in fol[i + 1:]:
                if a.fixed and b.fixed:   # two crowns of the crown map are never one (their own split decides)
                    continue
                if math.hypot(a.x - b.x, a.y - b.y) > 0.5 * (math.hypot(a.l, a.w) + math.hypot(b.l, b.w)):
                    continue
                if box_overlap((a.x, a.y, a.yaw or 0.0, a.l, a.w), (b.x, b.y, b.yaw or 0.0, b.l, b.w)) < self.FOL_NEST:
                    continue
                aa, ab = a.l * a.w, b.l * b.w
                small = (a if (a.n, -a.gid) < (b.n, -b.gid) else b) if min(aa, ab) > 0.7 * max(aa, ab) else (a if aa < ab else b)
                if a.fixed != b.fixed:   # a leftover per-frame box that lies on a crown is the one to go, however big it is
                    small = a if b.fixed else b
                nested.add(small.gid)
        for tr in fol:
            tr.nest = tr.nest + 1 if tr.gid in nested else 0
        for tr in fol:
            if tr.nest >= self.FOL_NEST_N and not tr.fixed:
                del self.tracks[tr.gid]

    def _new(self, d: Det, t: float, ego_speed: float, yaw_rate: float):
        tr = Track(self._next, d.cls, d.x, d.y, d.l or 1.0, d.w or 1.0, d.h or 1.0, t, last=t)
        self._next += 1
        self.tracks[tr.gid] = tr
        tr.vref = (d.x, d.y, t)
        tr.noisy = d.noisy
        tr.fixed = bool(d.fixed)
        tr.born, tr.pts, tr.lo = t, self._pts_of(d), max(0.0, d.lo)
        tr.ax, tr.ay = d.x, d.y
        if d.noisy and self.vsrc == "differentiate":
            # LiDAR boxes jump around while the view of an object builds up, so a first sample means little. Start from
            # "it is stationary" (most of what a road scene contains) with the weight of two samples
            tr.vx, tr.vy = static_point_velocity(d.x, d.y, ego_speed, yaw_rate)
            tr.nv = 2
        if self.vsrc != "differentiate":
            rel = self._rel_from_zed(d, ego_speed, yaw_rate)
            if rel is not None:
                tr.vx, tr.vy = rel
        self._vote(tr, d.cls, d.conf)
        self._set_yaw(tr, d, ego_speed, yaw_rate)
        self._evidence(tr, d, t)
        return tr

    @staticmethod
    def _pts_of(d: Det) -> float:
        """Points behind a detection (a detector that does not count them: its confidence, which is points / 30 up to 1)."""
        n = d.npts if d.npts > 0 else 30.0 * d.conf
        return float(n) if math.isfinite(n) else 0.0

    @staticmethod
    def _margin(shown: str, cand: str) -> float:
        """Votes a challenger needs, as a multiple of the shown class's votes, on a LiDAR track."""
        m = Tracker.CLASS_MARGIN_LIDAR
        if shown == "unknown":
            m = Tracker.CLASS_MARGIN   # nothing to protect: any reading that says more than 'cannot tell' replaces it as fast as before
        elif shown in Tracker.CLASS_KINDS and cand in Tracker.CLASS_KINDS:
            m = max(m, Tracker.CLASS_MARGIN_KIND)
        elif shown in Tracker.CLASS_VEHICLES and cand in Tracker.CLASS_VEHICLES:
            m = max(m, Tracker.CLASS_MARGIN_KIND)
        if (cand == "unknown" and shown != "unknown") or (cand in Tracker.CLASS_HEAVY and shown not in Tracker.CLASS_HEAVY):
            m = max(m, Tracker.CLASS_MARGIN_RISKY)
        return m

    def _vote(self, tr: Track, cls: str, conf: float = 1.0):
        lidar = tr.noisy
        decay = Tracker.CLASS_DECAY_LIDAR if lidar else 0.92
        w = Tracker.CLASS_WEIGHT_MIN + (1.0 - Tracker.CLASS_WEIGHT_MIN) * max(0.0, min(1.0, conf)) if lidar else 1.0
        tr.votes = {k: v * decay for k, v in tr.votes.items()}
        tr.votes[cls] = tr.votes.get(cls, 0.0) + w
        best = max(tr.votes, key=tr.votes.get)
        # the shown class changes only when another one is clearly ahead: two classes with equal votes would otherwise swap every frame
        margin = Tracker._margin(tr.cls, best) if lidar else Tracker.CLASS_MARGIN
        if (lidar and self.foliage_tidy and "sticky" in self.tidy_parts and tr.n >= self.FOL_STICKY_N
                and tr.cls in Tracker.CLASS_KINDS and best in Tracker.CLASS_KINDS):
            margin = max(margin, self.FOL_STICKY_MARGIN)   # an old track's tree / structure call is hard to overturn
        if lidar and tr.n < Tracker.CLASS_YOUNG_N and not (best in Tracker.CLASS_HEAVY and tr.cls not in Tracker.CLASS_HEAVY):
            margin = min(margin, Tracker.CLASS_MARGIN_LIDAR)
        if not tr.cls or tr.cls not in tr.votes or tr.votes[best] > margin * tr.votes[tr.cls]:
            tr.cls = best

    def _apply(self, tr: Track, d: Det, t: float, ego_speed: float, yaw_rate: float):
        tr.n += 1
        steady = d.noisy and self.vsrc == "differentiate"   # LiDAR box: calm, ground-fixed objects stay put (see the constants above)
        dt = max(0.0, min(t - tr.t, 0.5))
        if steady and tr.n >= 4:
            hold_x, hold_y = (tr.ax, tr.ay) if tr.static else (tr.x + tr.vx * dt, tr.y + tr.vy * dt)
            if tr.static:
                sx, sy = static_point_velocity(tr.ax, tr.ay, ego_speed, yaw_rate)
                hold_x, hold_y = tr.ax + sx * dt, tr.ay + sy * dt
            if math.hypot(d.x - hold_x, d.y - hold_y) > self.JUMP[0] + self.JUMP[1] * min(max(tr.l, d.l), 12.0):
                tr.jump_n += 1
                if tr.jump_n < self.JUMP_N:   # keep the prediction, ignore this detection
                    tr.x, tr.y = hold_x, hold_y
                    if tr.static:
                        tr.ax, tr.ay = hold_x, hold_y
                    tr.last = tr.t = t
                    return
                tr.jump_n, tr.static = 0, tr.cls in STATIC_KINDS   # it stayed there: it moved after all
                tr.ax, tr.ay, tr.dev = d.x, d.y, 0.0
            else:
                tr.jump_n = 0
        if steady:
            # ground-fixed anchor: where a thing fixed to the ground, last seen at the anchor, is now
            sx, sy = static_point_velocity(tr.ax, tr.ay, ego_speed, yaw_rate)
            pax, pay = tr.ax + sx * dt, tr.ay + sy * dt
            dev = math.hypot(d.x - pax, d.y - pay)
            if dev > 2.5:   # far away: a new object took over this track, or it jumped: start again
                tr.ax, tr.ay, tr.dev, tr.static, tr.calm = d.x, d.y, 0.0, False, 0
            else:
                tr.ax, tr.ay = pax + self.ANCHOR_GAIN * (d.x - pax), pay + self.ANCHOR_GAIN * (d.y - pay)
                tr.dev += 0.25 * (dev - tr.dev)
            lim = self.STATIC_DEV[0] + self.STATIC_DEV[1] * min(max(tr.l, d.l), 12.0)
            tr.calm = tr.calm + 1 if dev < 1.5 * lim else 0
            if tr.cls in STATIC_KINDS or tr.cls == "cone":   # things that stand still: held to the ground whatever the jitter says (no velocity to invent)
                tr.static = tr.n >= 3
            elif tr.static:
                tr.static = tr.dev < lim * self.STATIC_LEAVE
            else:
                tr.static = tr.calm >= self.STATIC_N and tr.dev < lim
            if tr.static:
                tr.x, tr.y = tr.ax, tr.ay
            else:
                px, py = tr.x + tr.vx * dt, tr.y + tr.vy * dt
                a = self.POS_GAIN[0] if tr.n < 4 else self.POS_GAIN[1]
                tr.x, tr.y = px + a * (d.x - px), py + a * (d.y - py)
            size_gain = self.SIZE_GAIN if tr.n >= 4 else 0.3
        else:
            tr.x += 0.6 * (d.x - tr.x)
            tr.y += 0.6 * (d.y - tr.y)
            size_gain = 0.2
        tr.last = t
        if d.noisy:
            tr.pts += 0.3 * (self._pts_of(d) - tr.pts)
            tr.lo += 0.3 * (max(0.0, d.lo) - tr.lo)
        for attr, new in (("l", d.l), ("w", d.w), ("h", d.h)):
            if new > 0.05:
                setattr(tr, attr, getattr(tr, attr) + size_gain * (new - getattr(tr, attr)))
        self._vote(tr, d.cls, d.conf)
        if steady and tr.static:
            tr.vx, tr.vy = static_point_velocity(tr.x, tr.y, ego_speed, yaw_rate)   # held: a fixed thing has no velocity of its own to estimate
            tr.vref = (d.x, d.y, t)
            tr.nv = max(tr.nv, 4)
        elif self.vsrc == "differentiate":
            rx, ry, rt = tr.vref
            if t - rt >= 0.04:  # two cameras a few ms apart would amplify noise, so wait until enough time has passed
                if t - rt < 0.5:
                    raw = _clampv((d.x - rx) / (t - rt), (d.y - ry) / (t - rt))
                    tr.nv += 1
                    k = max(0.15 if d.noisy else 0.3, 1.0 / tr.nv)  # first sample replaces the guess, then a running average, then smoothing
                    tr.vx += k * (raw[0] - tr.vx)
                    tr.vy += k * (raw[1] - tr.vy)
                tr.vref = (d.x, d.y, t)
        else:
            rel = self._rel_from_zed(d, ego_speed, yaw_rate)
            if rel is not None:
                tr.vx += 0.5 * (rel[0] - tr.vx)
                tr.vy += 0.5 * (rel[1] - tr.vy)
        tr.t = t
        tr.noisy = d.noisy
        self._set_yaw(tr, d, ego_speed, yaw_rate)
        if d.fixed and steady:   # a crown of the crown map: its box already comes with the map's own hysteresis and is exact in every frame (the ground-fixed crown seen from the
            tr.x, tr.y, tr.ax, tr.ay = d.x, d.y, d.x, d.y   # current pose): the tracker's smoothing would only make neighbouring crowns overlap and the box lag behind
            tr.l, tr.w, tr.h = d.l or tr.l, d.w or tr.w, d.h or tr.h
            tr.static, tr.dev, tr.jump_n = True, 0.0, 0
            tr.vx, tr.vy = static_point_velocity(tr.x, tr.y, ego_speed, yaw_rate)
        self._evidence(tr, d, t)

    def _set_yaw(self, tr: Track, d: Det, ego_speed: float, yaw_rate: float):
        if d.fixed and d.axis is not None:   # a crown of the crown map: the axis of its footprint is the heading (the sign is free: the nearer one is taken)
            if tr.yaw is None:
                tr.yaw = wrap(min((d.axis, d.axis + math.pi), key=lambda c: abs(wrap(c))))
            else:
                tr.yaw = wrap(tr.yaw + 0.5 * wrap(min((d.axis, d.axis + math.pi), key=lambda c: abs(wrap(c - tr.yaw))) - tr.yaw))
            return
        vabs = self._abs(tr, ego_speed, yaw_rate)
        speed = math.hypot(*vabs)
        warm = tr.n >= 4
        if tr.cls in ("pedestrian", "unknown", "cone", "tree", "bush", "pole") or d.axis is None:  # the LiDAR's class: its box axis is only meaningful for vehicle shapes
            if tr.yaw is None:
                tr.yaw = 0.0
            elif tr.cls in ("tree", "bush", "pole"):
                pass   # round things have no heading to show: it stays as it was
            elif warm and speed > 0.5 and not tr.static:
                heading = math.atan2(vabs[1], vabs[0])
                tr.yaw = heading if not (d.noisy and self.vsrc == "differentiate") else wrap(tr.yaw + 0.3 * wrap(heading - tr.yaw))
            return
        cands = (d.axis, d.axis + math.pi)
        if tr.yaw is None:
            tr.yaw = wrap(min(cands, key=lambda c: abs(wrap(c))))  # prior: facing the same way as the ego car
            return
        yaw = min(cands, key=lambda c: abs(wrap(c - tr.yaw)))
        if warm and speed > (1.5 if tr.noisy else 0.7):
            # the object travels backwards relative to its drawn heading: flip after a few consistent updates
            # (more of them when it is slow, because the velocity is less certain)
            tr.flip_n = tr.flip_n + 1 if abs(wrap(yaw - math.atan2(vabs[1], vabs[0]))) > math.radians(110) else 0
            if tr.flip_n >= (3 if speed > 1.5 else 6):
                tr.yaw, tr.flip_n = wrap(yaw + math.pi), 0  # snap, do not sweep through 90 degrees
                return
        diff = wrap(yaw - tr.yaw)
        if d.noisy and self.vsrc == "differentiate":
            if abs(diff) > self.YAW_JUMP:   # a box flipping between its two axes: believe it only if it keeps asking
                tr.yaw_pend += 1
                if tr.yaw_pend < self.YAW_JUMP_N:
                    return
            tr.yaw_pend = 0
            if tr.static and abs(diff) < self.YAW_HOLD:
                return
            tr.yaw = wrap(tr.yaw + (0.5 if tr.n < 4 else self.YAW_GAIN) * diff)
            return
        tr.yaw = wrap(tr.yaw + 0.5 * diff)


# ---------------------------------------------------------------------------------------------- ego motion


class EgoEstimator:
    """Signed forward speed and yaw rate from successive odometry poses (position differences, so it does not depend on
    the wrapper filling in twist). `cam_to_ego` rotates the odometry child frame (the camera) into the ego axes.
    Pass the message's own timestamp as `t_meas` (callback timing is jittery) and the receive time as `now`."""

    MAX_YAW_RATE = 3.0  # rad/s

    def __init__(self, cam_to_ego: np.ndarray | None = None, alpha=0.35, timeout=1.0, fixed_speed: float | None = None):
        self.Rc = np.eye(3) if cam_to_ego is None else cam_to_ego
        self.alpha, self.timeout, self.fixed = alpha, timeout, fixed_speed
        self.speed_raw = 0.0
        self.yaw_rate_raw = 0.0
        self.rejected = 0
        self._prev = None
        self._t = -1e9
        self.pose = None        # (p, R) of the last accepted odometry sample (pose of the odometry child frame), for ego_motion()
        self.pose_count = 0     # number of accepted samples (tests only: the ground layer compares the pose at two clouds)
        self.pose_jumps = 0     # accepted samples whose speed / yaw rate was rejected as a jump or reset: poses before and after do not connect
        self.pose_t = -1e9      # measurement time (the sample's own stamp) of `pose`: lets a consumer extrapolate the pose to a later cloud stamp

    def update_odom(self, t_meas: float, pos, quat_xyzw, now: float | None = None) -> bool:
        p, q = np.asarray(pos, dtype=float), np.asarray(quat_xyzw, dtype=float)
        if not (np.isfinite(p).all() and np.isfinite(q).all() and math.isfinite(t_meas)) or np.linalg.norm(q) < 1e-6:
            self.rejected += 1
            return False
        return self.update_pose(t_meas, p, quat_to_R(*q), now)

    def update_pose(self, t_meas: float, p: np.ndarray, R: np.ndarray, now: float | None = None) -> bool:
        """Same as update_odom with the orientation given as a rotation matrix (pose of the odometry child frame)."""
        if not (np.isfinite(p).all() and np.isfinite(R).all() and math.isfinite(t_meas)):
            self.rejected += 1
            return False
        yaw = math.atan2(R[1, 0], R[0, 0])
        ok = True
        if self._prev is not None:
            dt = t_meas - self._prev[0]
            if 0.005 < dt < 1.0:
                v = float((self.Rc @ (R.T @ ((p - self._prev[1]) / dt)))[0])
                w = wrap(yaw - self._prev[2]) / dt
                if abs(v) > MAX_SPEED or abs(w) > self.MAX_YAW_RATE:  # relocalisation / tracking reset: skip the jump
                    self.rejected += 1
                    ok = False
                else:
                    self.speed_raw += self.alpha * (v - self.speed_raw)
                    self.yaw_rate_raw += self.alpha * (w - self.yaw_rate_raw)
            elif dt < -1.0:  # the clock stepped back (bag loop, restart, time sync): start again from this sample, poses do not connect
                self.rejected += 1
                ok = False
            elif dt <= 0.005:
                return False  # duplicate / out-of-order stamp: keep the older reference
        self._prev, self._t = (t_meas, p, yaw), (t_meas if now is None else now)
        self.pose_t = t_meas
        self.pose = (np.array(p, dtype=float), np.array(R, dtype=float))
        self.pose_count += 1
        self.pose_jumps += 0 if ok else 1
        return ok

    def speed(self, now: float) -> float:
        if self.fixed is not None:
            return self.fixed
        return self.speed_raw if now - self._t < self.timeout and math.isfinite(self.speed_raw) else 0.0

    def yaw_rate(self, now: float) -> float:
        return self.yaw_rate_raw if now - self._t < self.timeout and math.isfinite(self.yaw_rate_raw) else 0.0

    def has_data(self, now: float) -> bool:
        return self.fixed is not None or now - self._t < self.timeout


def ego_motion(prev, now, Rc=None, child_t=None):
    """(dx, dy, dyaw) of the ego frame between two odometry poses `prev` and `now` (each (p, R) of the odometry child frame, as in
    EgoEstimator.pose): the new ego origin sits at (dx, dy) in the previous ego frame (x forward, y left, metres) and its heading has turned
    by dyaw (rad, left +), i.e. x_prev = R(dyaw) @ x_now + (dx, dy). `Rc` rotates the child frame's axes into the ego axes (EgoEstimator.Rc)
    and `child_t` is the child frame's origin in the ego frame (the sensor mount's translation): both default to 'same as ego'."""
    Rc = np.eye(3) if Rc is None else np.asarray(Rc, dtype=float)
    t = np.zeros(3) if child_t is None else np.asarray(child_t, dtype=float)
    (p0, R0), (p1, R1) = prev, now
    Re0, Re1 = R0 @ Rc.T, R1 @ Rc.T                  # ego axes in the odometry frame
    d = Re0.T @ ((p1 - Re1 @ t) - (p0 - Re0 @ t))    # ego origin = child origin - Re @ t
    rel = Re0.T @ Re1
    return float(d[0]), float(d[1]), float(math.atan2(rel[1, 0], rel[0, 0]))


def predicted_path(speed: float, yaw_rate: float, length=60.0, step=3.0):
    """Constant-curvature arc from the current yaw rate: straight when nearly stopped, at most a quarter turn, and
    nothing while reversing (the UI draws the path ahead of the car)."""
    if speed < -0.3:
        return []
    k = 0.0 if abs(speed) < 1.5 else max(-0.15, min(0.15, yaw_rate / speed))
    if abs(k) >= 1e-4:
        length = min(length, (math.pi / 2) / abs(k))
    pts = []
    s = 0.0
    while s <= length + 1e-6:
        pts.append([round(s, 2), 0.0] if abs(k) < 1e-4 else [round(math.sin(k * s) / k, 2), round((1 - math.cos(k * s)) / k, 2)])
        s += step
    return pts


# ---------------------------------------------------------------------------------------------- point clouds


def cloud_xyz(data: bytes, fields, point_step: int, n: int, big_endian=False) -> np.ndarray:
    """PointCloud2 buffer -> (n, 3) float32 using the offsets the message itself declares (works for the Livox 26-byte
    layout x,y,z,intensity,tag,line,timestamp and for any other float32-xyz cloud)."""
    if big_endian:
        raise ValueError("big-endian point clouds are not supported")
    xyz = {f.name: f for f in fields if f.name in ("x", "y", "z")}
    if len(xyz) != 3:
        raise ValueError("point cloud has no x/y/z fields")
    if any(getattr(f, "datatype", 7) != 7 for f in xyz.values()):  # 7 = PointField.FLOAT32
        raise ValueError("x/y/z must be FLOAT32 (set the Livox driver's xfer_format=0)")
    if point_step < 12 or any(f.offset + 4 > point_step for f in xyz.values()):
        raise ValueError(f"bad point_step {point_step} for the x/y/z offsets")
    if n * point_step > len(data):
        raise ValueError("point cloud buffer shorter than width*height*point_step")
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3, "offsets": [xyz[k].offset for k in "xyz"], "itemsize": point_step})
    a = np.frombuffer(data, dtype=dt, count=n)
    return np.stack([a["x"], a["y"], a["z"]], axis=1)


def cloud_timestamps(data: bytes, fields, point_step: int, n: int):
    """Per-point float64 'timestamp' field (the Livox PointCloud2 has one) or None."""
    f = next((f for f in fields if f.name == "timestamp" and getattr(f, "datatype", 8) == 8), None)
    if f is None or f.offset + 8 > point_step or n * point_step > len(data):
        return None
    dt = np.dtype({"names": ["t"], "formats": ["<f8"], "offsets": [f.offset], "itemsize": point_step})
    t = np.frombuffer(data, dtype=dt, count=n)["t"]
    return t if np.isfinite(t).all() and t.max() > t.min() else None


def cloud_intensity(data: bytes, fields, point_step: int, n: int, big_endian=False):
    """Per-point 'intensity' (the Livox reflectivity, 0..255) of a PointCloud2 as float32 (n,), or None if the cloud has no usable
    intensity field. The Livox driver writes it as FLOAT32; UINT8 / UINT16 / FLOAT64 are accepted too."""
    f = next((f for f in fields if f.name == "intensity"), None)
    kind = {7: "<f4", 2: "u1", 4: "<u2", 8: "<f8"}.get(getattr(f, "datatype", 7)) if f is not None else None
    if kind is None or big_endian:
        return None
    size = np.dtype(kind).itemsize
    if f.offset + size > point_step or n * point_step > len(data):
        return None
    dt = np.dtype({"names": ["i"], "formats": [kind], "offsets": [f.offset], "itemsize": point_step})
    return np.frombuffer(data, dtype=dt, count=n)["i"].astype(np.float32)


def to_ego(xyz: np.ndarray, mount: Mount, max_range=40.0, min_range=0.15, max_height=6.0, ego_box=None) -> np.ndarray:
    """Sensor-frame points -> ego-frame points: drop no-return zeros / NaN / far / very high points, transform, and drop
    returns from the ego vehicle itself (ego_box = (length, width) centred on the origin, like the UI draws it)."""
    return to_ego_with(xyz, None, mount, max_range, min_range, max_height, ego_box)[0]


def to_ego_with(xyz: np.ndarray, extra, mount: Mount, max_range=40.0, min_range=0.15, max_height=6.0, ego_box=None):
    """to_ego that carries one value per point (the intensity) along: -> (ego points (m, 3) float64, extra (m,) float32 or None).
    Exactly the same points are kept as by to_ego; `extra` must have one value per input point."""
    p = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    e = None if extra is None else np.asarray(extra, dtype=np.float32).reshape(-1)
    if e is not None and len(e) != len(p):
        raise ValueError(f"{len(e)} values for {len(p)} points")

    def keep(mask):
        nonlocal p, e
        p, e = p[mask], (None if e is None else e[mask])

    keep(np.isfinite(p).all(axis=1))
    r = np.linalg.norm(p, axis=1)
    keep((r > min_range) & (r < max_range))
    p = mount.pts(p)
    keep(np.isfinite(p).all(axis=1) & (p[:, 2] < max_height) & (p[:, 2] > -1.0))
    if ego_box:
        L, W = ego_box
        keep(~((np.abs(p[:, 0]) < L / 2 + 0.15) & (np.abs(p[:, 1]) < W / 2 + 0.15) & (p[:, 2] < 2.0)))
    return p, e


def thin(p: np.ndarray, max_points=8000, voxel=0.25, rng=None) -> np.ndarray:
    """Voxel-thin (keeps far coverage; the MID-360 is very dense near the car) and cap the point count."""
    rng = rng or np.random.default_rng(0)
    if len(p) and voxel > 0:
        q = np.clip(np.floor(p / voxel).astype(np.int64), -1_000_000, 1_000_000) + 1_048_576
        _, idx = np.unique((q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2], return_index=True)
        p = p[np.sort(idx)]
    if len(p) > max_points:
        p = p[np.sort(rng.choice(len(p), max_points, replace=False))]
    return p


def process_cloud(xyz, mount: Mount, max_points=8000, max_range=40.0, min_range=0.15, max_height=6.0, voxel=0.25,
                  ego_box=None, rng=None):
    """to_ego + thin in one call."""
    return thin(to_ego(xyz, mount, max_range, min_range, max_height, ego_box), max_points, voxel, rng)


def flatten_points(p: np.ndarray) -> list[float]:
    return np.round(np.asarray(p, dtype=np.float64), 2).ravel().tolist()


# ---------------------------------------------------------------------------------------------- mounting check


def fit_ground(p_ego: np.ndarray, x_range=(2.0, 25.0), y_max=8.0, z_lo=-2.0, z_hi=1.0, tol=0.05, iters=200, seed=0):
    """RANSAC the ground plane out of ego-frame points. Returns dict(normal, d, inliers, frac) or None.
    Only finds the ground if the current mount is within roughly 10-15 degrees and ~1 m of the truth."""
    if p_ego is None or len(p_ego) == 0:
        return None
    m = (p_ego[:, 0] > x_range[0]) & (p_ego[:, 0] < x_range[1]) & (np.abs(p_ego[:, 1]) < y_max) & (p_ego[:, 2] > z_lo) & (p_ego[:, 2] < z_hi)
    P = p_ego[m]
    if len(P) < 200:
        return None
    rng = np.random.default_rng(seed)
    best_n, best_d, best_c = None, 0.0, 0
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-6:
            continue
        n /= nn
        if n[2] < 0:
            n = -n
        if n[2] < 0.9:  # only near-horizontal planes can be the ground
            continue
        cnt = int((np.abs(P @ n - n @ a) < tol).sum())
        # prefer the lowest of similar-sized planes, so a car roof or bonnet cannot win over the road
        if cnt > best_c * 1.15 or (cnt > best_c * 0.85 and best_n is not None and n @ a < best_d - 0.3):
            best_n, best_d, best_c = n, float(n @ a), cnt
    if best_n is None or best_c < 100:
        return None
    for _ in range(2):  # least-squares refinement on the inliers
        inl = P[np.abs(P @ best_n - best_d) < tol]
        cen = inl.mean(axis=0)
        n = np.linalg.svd(inl - cen, full_matrices=False)[2][-1]
        best_n = n if n[2] > 0 else -n
        best_d = float(best_n @ cen)
    inl = int((np.abs(P @ best_n - best_d) < tol).sum())
    return {"normal": best_n, "d": best_d, "inliers": inl, "frac": inl / len(P)}


def suggest_mount(mount: Mount, fit: dict) -> Mount:
    """The mount that would make the fitted ground plane level and exactly z = 0. Only roll, pitch and height can be
    measured from the ground; x, y and yaw are kept as they were."""
    n = fit["normal"]
    axis = np.cross(n, [0.0, 0.0, 1.0])
    s = float(np.linalg.norm(axis))
    if s < 1e-9:
        Rc = np.eye(3)
    else:
        k = axis / s
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        Rc = np.eye(3) + s * K + (1 - float(n[2])) * (K @ K)  # Rodrigues: rotates n onto +z
    roll, pitch, _ = euler_from_R(Rc @ mount.R)
    yaw = euler_from_R(mount.R)[2]
    height = float(n @ mount.t) - fit["d"]  # sensor origin's distance above the fitted ground
    return Mount(rot_rpy(roll, pitch, yaw), np.array([mount.t[0], mount.t[1], height]))


# ---------------------------------------------------------------------------------------------- message


def build_world_state(t: float, ego_speed: float, objects, points=None, path=None, ego_dims=None, yaw_rate=None):
    ego = {"speed": round(ego_speed, 3), "steer": 0.0}
    if ego_dims:
        ego["length"], ego["width"] = ego_dims
    if yaw_rate is not None and math.isfinite(yaw_rate):
        ego["yaw_rate"] = round(yaw_rate, 4)  # rad/s, left positive: the viewer extrapolates fixed objects through a bend with it
    msg = {"t": round(t, 3), "ego": ego, "objects": objects, "lanes": [], "path": path or []}
    if points is not None:
        msg["points"] = points
    return msg
