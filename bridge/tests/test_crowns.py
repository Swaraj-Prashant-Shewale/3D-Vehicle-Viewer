"""Tests of crowns.py (tree crowns from accumulated foliage returns) and of its wiring into the bridge node, on synthetic LiDAR scenes:
lidar_sim shoots rays at boxes, the frames go through core.process_cloud and lidar_objects.detect exactly as in the bridge, and the car
drives past in the ground (world) frame at 3 m/s.

Run:  python -B -m unittest discover -s tests -p "test_crowns.py"        (about two minutes: a scene is 100 - 150 frames of 12000 points)

A crown is built from 40 - 120 small boxes in an ellipsoid ("foliage blob"), a hedge row from many of them in a strip. What these tests do NOT
show: real foliage (leaves move, the returns are noisier and sparser than ray-cast cubes), real odometry errors, real vehicles in the
bridge, or anything on the Jetson / real ROS 2 (nothing ran there). The recordings are used by the evaluation tool, not here.
"""
import copy
import math
import os
import sys
import types
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
import bridge_core as core  # noqa: E402
import crowns as cr  # noqa: E402
import lidar_objects as lo  # noqa: E402
from lidar_sim import mid360_frame  # noqa: E402

MOUNT = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
LCFG = lo.LidarCfg(origin=(-0.2, 0.0))


# ------------------------------------------------------------------------------------------------ scene helpers
def blob(cx, cy, seed, radius=2.0, n=60, z_lo=1.6, z_hi=5.0):
    """A tree: a trunk and `n` boxes (0.4 - 0.8 m, random yaw) in an ellipsoid of the given radius, z from z_lo to z_hi. World coordinates."""
    rng = np.random.default_rng(1000 + seed)
    boxes = [(cx, cy, 0.0, 0.3, 0.3, 2.0)]
    while len(boxes) < n + 1:
        p = rng.uniform(-1, 1, 3)
        if (p ** 2).sum() > 1:
            continue
        s = rng.uniform(0.4, 0.8)
        zc = (z_lo + z_hi) / 2 + p[2] * (z_hi - z_lo) / 2
        boxes.append((cx + p[0] * radius, cy + p[1] * radius, float(rng.uniform(0, math.pi)), s, s, s, zc - s / 2))
    return boxes


def strip(x0, x1, y, width, seed, z_lo=1.6, z_hi=4.0, density=3.2):
    """A foliage strip (tree line without necks, hedge row): boxes of 0.5 - 0.9 m in x0..x1, y +- width / 2."""
    rng = np.random.default_rng(2000 + seed)
    n = int((x1 - x0) * width * density / 2)
    out = []
    for _ in range(n):
        s = rng.uniform(0.5, 0.9)
        out.append((float(rng.uniform(x0, x1)), float(y + rng.uniform(-0.5, 0.5) * width), float(rng.uniform(0, math.pi)), s, s, s,
                    float(rng.uniform(z_lo, z_hi))))
    return out


def to_ego(box, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    dx, dy = box[0] - x, box[1] - y
    return (c * dx + s * dy, -s * dx + c * dy, box[2] - th) + tuple(box[3:])


def drive(static, n_frames, cm=None, v=3.0, n=10000, seed=0, dt=0.1, dets_on=True, per_frame=None):
    """The car drives along +x from x = 0 at v m/s. Every frame goes through the map. -> (map, [world poses])."""
    cm = cm or cr.CrownMap()
    poses = []
    for k in range(n_frames):
        pose = (v * dt * k, 0.0, 0.0)
        xyz = mid360_frame([to_ego(b, pose) for b in static], MOUNT, n=n, seed=seed + k)
        p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
        dets = lo.detect(p, LCFG) if dets_on else None
        cm.update(p, 0.0 if k == 0 else v * dt, 0.0, 0.0, dt, dets)
        poses.append(pose)
        if per_frame:
            per_frame(k, cm, pose)
    return cm, poses


def world_items(cm, pose):
    """Published crowns as (id, class, world x, world y, l, w, h)."""
    X, Y, th = cm.pose
    return [(k["id"], k["cls"], k["cx"], k["cy"], k["l"], k["w"], k["h"]) for k in cm.published()]


class Scenes:
    """The scenes are driven once and shared by the tests (a drive is a minute of simulation)."""
    cache = {}

    @classmethod
    def tree_line(cls):
        if "line" not in cls.cache:
            boxes = []
            centres = [(14.0 + 7.0 * i, -8.0 + (1.0 if i % 2 else -1.0)) for i in range(4)]
            for i, (x, y) in enumerate(centres):
                boxes += blob(x, y, i)
            hist = []
            cm, _ = drive(boxes, 110, per_frame=lambda k, cm, pose: hist.append((k, [(c[0], c[2], c[3]) for c in world_items(cm, pose)])))
            cls.cache["line"] = (cm, centres, hist)
        return cls.cache["line"]

    @classmethod
    def flat_things(cls):
        if "flat" not in cls.cache:
            boxes = [(20.0, 8.0, 0.0, 120.0, 0.5, 6.0),                # a building facade (the ends are out of range: the end of a wall is a corner)
                     (20.0, -9.0, 0.0, 120.0, 0.4, 3.0),               # a 3 m wall
                     (18.0, -6.0, 0.0, 4.6, 1.9, 1.5),                 # a car
                     (26.0, -5.5, 0.0, 8.0, 1.0, 1.4),                 # a hedge, below 1.5 m
                     (24.0, 4.0, 0.0, 0.25, 0.25, 5.0)]                # a lamp post
            cm, _ = drive(boxes, 100, n=10000)
            cls.cache["flat"] = cm
        return cls.cache["flat"]

    @classmethod
    def big_tree_and_fence(cls):
        """One broad tree (radius 3.3 m: a box of about 6.6 m before the cap) and, 17 m to its side, a thin foliage-like strip."""
        if "bigfence" not in cls.cache:
            boxes = blob(16.0, -8.0, 7, radius=3.3, n=140) + strip(14.0, 40.0, 9.0, 0.3, 3, z_lo=1.6, z_hi=4.5, density=8.0)
            cls.cache["bigfence"] = drive(boxes, 100, n=10000)[0]
        return cls.cache["bigfence"]

    @classmethod
    def hedge_row(cls):
        if "row" not in cls.cache:
            boxes = strip(8.0, 40.0, -7.0, 2.4, 1)
            cm, _ = drive(boxes, 110, n=10000)
            cls.cache["row"] = cm
        return cls.cache["row"]


# ------------------------------------------------------------------------------------------------ numeric helpers
class HelperTests(unittest.TestCase):
    def test_closed_form_eigenvalues_match_numpy(self):
        rng = np.random.default_rng(5)
        a = rng.normal(size=(500, 3, 3))
        m = np.einsum("nij,nkj->nik", a, a) + np.eye(3)[None] * rng.uniform(0, 2, (500, 1, 1))
        m[:20] = np.eye(3)[None] * rng.uniform(0.1, 3, (20, 1, 1))     # isotropic
        m[20:40] = np.diag([3.0, 3.0, 0.01])[None]                      # a flat disc
        l1, l3 = cr.sym3_eig_extremes(m[:, 0, 0], m[:, 1, 1], m[:, 2, 2], m[:, 0, 1], m[:, 0, 2], m[:, 1, 2])
        ev = np.linalg.eigvalsh(m)
        self.assertLess(np.abs(l1 - ev[:, 2]).max(), 1e-8)
        self.assertLess(np.abs(l3 - ev[:, 0]).max(), 1e-8)

    def test_filters_match_naive(self):
        rng = np.random.default_rng(1)
        a = rng.random((3, 9, 11))
        pad = np.pad(a, [(0, 0), (1, 1), (1, 1)])
        naive = sum(pad[:, i:i + 9, j:j + 11] for i in range(3) for j in range(3))
        self.assertTrue(np.allclose(cr.box3(a), naive))
        b = a[0]
        pad = np.pad(b, 1, constant_values=-1e9)
        sq = np.max([pad[i:i + 9, j:j + 11] for i in range(3) for j in range(3)], axis=0)
        plus = np.max([pad[i:i + 9, j:j + 11] for i, j in ((0, 1), (1, 0), (1, 1), (1, 2), (2, 1))], axis=0)
        self.assertTrue(np.allclose(cr.max3(b, True), sq))
        self.assertTrue(np.allclose(cr.max3(b, False), plus))
        m = b > 0.3
        pad = np.pad(m, 1)
        sqe = np.all([pad[i:i + 9, j:j + 11] for i in range(3) for j in range(3)], axis=0)
        pluse = np.all([pad[i:i + 9, j:j + 11] for i, j in ((0, 1), (1, 0), (1, 1), (1, 2), (2, 1))], axis=0)
        self.assertTrue(np.array_equal(cr.min3(m, True), sqe))
        self.assertTrue(np.array_equal(cr.min3(m, False), pluse))

    def test_empty_and_bad_input_never_raises(self):
        cm = cr.CrownMap()
        for p in (np.zeros((0, 3)), np.full((50, 3), np.nan), np.random.default_rng(0).normal(size=(40, 3)) * 100.0):
            cm.update(p, 0.3, 0.0, 0.0, 0.1, None)
        cm.update(np.zeros((30, 3)), float("nan"), 0.0, 0.0, 0.1, None)     # a non-finite motion resets the map
        cm.update(np.zeros((30, 3)), 50.0, 0.0, 0.0, 0.1, None)             # an odometry jump resets it too
        self.assertEqual(cm.ego_items(), [])


# ------------------------------------------------------------------------------------------------ the map on synthetic scenes
class CrownTests(unittest.TestCase):
    def test_each_tree_of_a_line_becomes_one_crown(self):
        cm, centres, _ = Scenes.tree_line()
        items = world_items(cm, None)
        self.assertGreaterEqual(len(items), 3, items)
        self.assertLessEqual(len(items), 6, items)
        for cx, cy in centres[:3]:           # the last tree of the line may still be beyond the range of the car at the end of the drive
            near = [it for it in items if math.hypot(it[2] - cx, it[3] - cy) < 2.0]
            self.assertEqual(len(near), 1, (cx, cy, items))
            _, cls, _, _, l, w, h = near[0]
            self.assertEqual(cls, "tree")
            self.assertTrue(2.5 <= l <= 6.5 and 2.0 <= w <= 6.0, (l, w))
            self.assertGreater(h, 3.0)

    def test_ids_are_stable_while_the_car_passes(self):
        cm, centres, hist = Scenes.tree_line()
        ids = {}
        for k, items in hist:
            if k < 60:
                continue
            for i, x, y in items:
                for j, (cx, cy) in enumerate(centres):
                    if math.hypot(x - cx, y - cy) < 2.0:
                        ids.setdefault(j, set()).add(i)
        self.assertGreaterEqual(len(ids), 3)
        for j, s in ids.items():
            if j < 3:    # the last tree of the line is 17 m away when the check starts: its first view is one-sided and may be re-cut once
                self.assertEqual(len(s), 1, (j, s))
            else:
                self.assertLessEqual(len(s), 2, (j, s))

    def test_crowns_are_fixed_to_the_ground(self):
        cm, centres, hist = Scenes.tree_line()
        pos = {}
        for k, items in hist:
            if k < 70:
                continue
            for i, x, y in items:
                pos.setdefault(i, []).append((x, y))
        self.assertTrue(pos)
        for i, p in pos.items():
            p = np.array(p)
            self.assertLess(np.ptp(p, axis=0).max(), 1.2, (i, np.ptp(p, axis=0)))

    def test_flat_things_are_not_crowns(self):
        cm = Scenes.flat_things()
        self.assertEqual(cm.published(), [], [(k["cls"], round(k["cx"], 1), round(k["cy"], 1), round(k["l"], 1)) for k in cm.published()])

    def test_a_long_strip_is_cut_into_pieces(self):
        cm = Scenes.hedge_row()
        items = world_items(cm, None)
        self.assertGreaterEqual(len(items), 2, items)
        for _, _, _, _, l, w, _ in items:
            self.assertLessEqual(l, 8.0, items)
        self.assertLessEqual(sum(1 for it in items if it[4] > 6.5), 2, items)

    def test_no_crown_box_is_longer_or_wider_than_max_side(self):
        cm = Scenes.big_tree_and_fence()
        big = [k for k in cm.published() if math.hypot(k["cx"] - 16.0, k["cy"] + 8.0) < 3.0]
        self.assertTrue(big, [(k["cx"], k["cy"], k["l"], k["w"]) for k in cm.published()])
        for k in cm.published():
            self.assertLessEqual(max(k["l"], k["w"]), cm.cfg.max_side + 1e-9, k)
        for it in cm.ego_items():
            self.assertLessEqual(max(it["l"], it["w"]), cm.cfg.max_side + 1e-9, it)

    def test_the_cap_is_what_limits_the_box_of_a_broad_tree(self):
        # control: without the cap the same tree's box is bigger than 5 m (the test above would otherwise show nothing)
        cm, _ = drive(blob(16.0, -8.0, 7, radius=3.3, n=140), 100, cm=cr.CrownMap(cr.CrownCfg(max_side=12.0)), n=10000)
        sizes = [max(k["l"], k["w"]) for k in cm.published() if math.hypot(k["cx"] - 16.0, k["cy"] + 8.0) < 3.0]
        self.assertTrue(sizes and max(sizes) > 5.0, sizes)

    def test_a_big_tree_next_to_a_thin_strip_is_found_and_the_id_grid_is_consistent(self):
        # consistency: every cell of the id grid belongs to a tracked crown, and a broad tree next to a thin strip is still found
        cm = Scenes.big_tree_and_fence()
        ids = {int(i) for i in np.unique(cm.idgrid) if i > 0}
        self.assertTrue(ids <= {k["id"] for k in cm.crowns}, ids)
        self.assertTrue([k for k in cm.published() if math.hypot(k["cx"] - 16.0, k["cy"] + 8.0) < 3.0])

    def test_published_items_are_in_the_ego_frame_and_inside_the_range(self):
        cm, centres, _ = Scenes.tree_line()
        X = cm.pose[0]
        eg = cm.ego_items()
        self.assertTrue(eg)
        for it in eg:
            self.assertLessEqual(math.hypot(it["x"], it["y"]), cm.cfg.max_range + 1e-6)
            self.assertTrue(0.0 <= it["axis"] < math.pi)
        # the nearest crown of the line is where the geometry says it is: world (cx, cy) -> ego (cx - X, cy)
        cx, cy = min(centres, key=lambda c: abs(c[0] - X - 6))
        near = [it for it in eg if math.hypot(it["x"] - (cx - X), it["y"] - cy) < 2.0]
        self.assertEqual(len(near), 1)

    def test_suppresses_only_what_lies_on_a_crown(self):
        cm, centres, _ = Scenes.tree_line()
        eg = cm.ego_items()
        k = eg[0]
        on = core.Det(-1, "tree", k["x"], k["y"], 0.0, 6.0, 6.0, 4.0, 1.0, None, noisy=True)
        off = core.Det(-1, "tree", k["x"], k["y"] + 14.0, 0.0, 4.0, 4.0, 4.0, 1.0, None, noisy=True)
        car = core.Det(-1, "car", k["x"], k["y"], 0.0, 4.0, 2.0, 1.5, 1.0, None, noisy=True)
        ped = core.Det(-1, "pedestrian", k["x"], k["y"], 0.0, 0.6, 0.6, 1.7, 1.0, None, noisy=True)
        self.assertTrue(cm.suppresses(on))
        self.assertFalse(cm.suppresses(off))
        self.assertTrue(cm.suppresses(car))       # a vehicle-class box on a crown (suppress_vehicles is on by default)
        self.assertFalse(cm.suppresses(ped))
        cm.cfg.suppress_vehicles = False
        try:
            self.assertFalse(cm.suppresses(car))
            self.assertFalse(cm.suppresses(ped))
        finally:
            cm.cfg.suppress_vehicles = True

    def test_a_reset_keeps_ids_unique(self):
        cm = copy.copy(Scenes.tree_line()[0])      # (the scene is shared by the other tests; reset() replaces every attribute it touches)
        last = cm._next_id
        self.assertGreater(last, 0)
        cm.reset()
        self.assertEqual(cm.published(), [])
        self.assertEqual(cm._next_id, last)


    def test_foliage_near_finds_the_crowns_the_fit_saw_and_nothing_else_and_a_forgotten_map_has_none(self):
        cm, centres, _ = Scenes.tree_line()
        X, Y, th = cm.pose
        for cx, cy in centres:                                  # the grey gate asks (ego frame x, y, radius): the crown is at its place, the other side of the road is open
            ex, ey = cx - X, cy - Y
            self.assertGreater(cm.foliage_near(ex, ey, 2.0), 3.0, (cx, cy))
            self.assertEqual(cm.foliage_near(ex, -ey, 2.0), 0.0, (cx, cy))
        self.assertEqual(cm.foliage_near(0.0, 0.0, 1.0), 0.0)
        self.assertEqual(cr.CrownMap().foliage_near(5.0, -9.0, 2.0), 0.0, "no fit yet")
        m = cr.CrownMap()
        m._fol = (np.full((10, 10), 5.0, np.float32), 0, 0)
        self.assertGreater(m.foliage_near(1.0, 1.0, 1.0), 0.0)
        m._forget()
        self.assertEqual(m.foliage_near(1.0, 1.0, 1.0), 0.0, "what the old fit saw is not kept")


class ReliefTests(unittest.TestCase):
    def reg(self, cx, cy, yaw=0.0, l=4.0, w=4.0):
        return {"cx": cx, "cy": cy, "yaw": yaw, "l": l, "w": w}

    def test_polygon_clipping_area(self):
        a, b = cr._rect_corners(0, 0, 0.0, 2, 2), cr._rect_corners(1, 0, 0.0, 2, 2)
        self.assertAlmostEqual(cr._clip_area(a, b), 2.0)
        self.assertAlmostEqual(cr._clip_area(a, cr._rect_corners(5, 0, 0.0, 2, 2)), 0.0)
        self.assertAlmostEqual(cr._clip_area(a, cr._rect_corners(0, 0, math.pi / 4, 2, 2)), 2 * (math.sqrt(2) - 1) * 4.0, places=6)   # a square and the same one turned by 45 deg: a regular octagon

    def test_overlapping_neighbours_are_shrunk_the_far_ones_are_not(self):
        regs = [self.reg(0, 0), self.reg(3, 0, 0.5), self.reg(30, 0)]
        cr._relieve(regs, 0.12, 0.55)
        self.assertLess(regs[0]["l"], 4.0)
        self.assertLess(regs[1]["l"], 4.0)
        self.assertEqual((regs[2]["l"], regs[2]["w"]), (4.0, 4.0))
        a, b = regs[0], regs[1]
        inter = cr._clip_area(cr._rect_corners(a["cx"], a["cy"], a["yaw"], a["l"], a["w"]), cr._rect_corners(b["cx"], b["cy"], b["yaw"], b["l"], b["w"]))
        self.assertLessEqual(inter, 0.12 * min(a["l"] * a["w"], b["l"] * b["w"]) + 1e-9)

    def test_the_shrink_stops_at_the_floor_and_off_does_nothing(self):
        regs = [self.reg(0, 0), self.reg(0.5, 0)]
        cr._relieve(regs, 0.12, 0.55)
        self.assertAlmostEqual(regs[0]["l"], 4.0 * 0.55)
        regs = [self.reg(0, 0), self.reg(0.5, 0)]
        cr._relieve(regs, 0.0, 0.55)
        self.assertEqual(regs[0]["l"], 4.0)

    def test_published_boxes_of_a_fit_are_relieved_but_the_tracked_sizes_are_not(self):
        cm = Scenes.tree_line()[0]
        for k in cm.published():
            self.assertLessEqual(k["dl"], k["l"] + 1e-9)
            self.assertLessEqual(k["dw"], k["w"] + 1e-9)


class TrackerCrownTests(unittest.TestCase):
    def crown(self, i=7, x=10.0, y=-6.0, l=4.0, w=3.5):
        return core.Det(i, "tree", x, y, 0.4, l, w, 4.0, 1.0, None, noisy=True, fixed=True)

    def frame(self, i=-1, x=10.0, y=-6.0, l=3.0, w=3.0, cls="tree"):
        return core.Det(i, cls, x, y, 0.0, l, w, 4.0, 1.0, None, noisy=True)

    def test_a_per_frame_box_next_to_a_crown_never_updates_the_crown_track(self):
        tr = core.Tracker()
        for k in range(12):   # the crown is missing in two frames out of three: the per-frame box must not be taken for it
            tr.update("lidar", ([self.crown()] if k % 3 == 0 else []) + [self.frame(x=10.4, y=-5.8, l=2.0, w=2.0)], 100.0 + 0.1 * k, 0.0)
        fixed = [t for t in tr.tracks.values() if t.fixed]
        self.assertEqual(len(fixed), 1)
        self.assertEqual(len(tr.tracks), 2)                                   # the per-frame box has a track of its own
        self.assertAlmostEqual(fixed[0].l, 4.0, delta=0.3)                    # ... and did not pull the crown's size or place
        self.assertAlmostEqual(fixed[0].x, 10.0, delta=0.15)

    def test_a_crown_takes_over_the_per_frame_tree_track_it_lies_on_but_not_a_vehicle_track(self):
        tr = core.Tracker()
        for k in range(10):
            tr.update("lidar", [self.frame(), self.frame(i=-1, x=25.0, y=3.0, cls="car")], 100.0 + 0.1 * k, 0.0)
        gids = {t.cls: t.gid for t in tr.tracks.values()}
        tr.update("lidar", [self.crown(), self.crown(i=8, x=25.0, y=3.0)], 101.0, 0.0)
        tree = [t for t in tr.tracks.values() if t.gid == gids["tree"]][0]
        self.assertTrue(tree.fixed)                                          # the viewer keeps the id it knows
        self.assertEqual(len(tr.tracks), 3)                                  # the car's track is left alone: the crown there is a new track

    def test_a_per_frame_box_inside_a_crown_is_merged_away_the_crown_is_never_deleted(self):
        tr = core.Tracker()
        for k in range(30):
            tr.update("lidar", [self.crown(), self.frame(x=10.1, y=-6.0, l=5.0, w=4.6)], 100.0 + 0.1 * k, 0.0)   # a leftover box bigger than the crown
        kept = list(tr.tracks.values())
        self.assertEqual([t.fixed for t in kept], [True])

    def test_a_crown_is_shown_at_once_a_per_frame_tree_only_after_the_minimum_age(self):
        tr = core.Tracker()
        for k in range(5):
            tr.update("lidar", [self.crown(), self.frame(x=20.0, y=5.0)], 100.0 + 0.1 * k, 0.0)
        out = tr.snapshot(100.4, 0.0)
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0]["x"], 10.0, delta=0.3)


    def test_a_crown_track_without_detections_is_kept_longer_than_a_second_but_shorter_than_a_per_frame_tree_track(self):
        def alive_after(make, gap):
            tr = core.Tracker()
            for k in range(30):
                tr.update("lidar", [make()], 100.0 + 0.1 * k, 0.0)
            tr.update("lidar", [], 102.9 + gap, 0.0)
            return len(tr.snapshot(102.9 + gap, 0.0))
        self.assertEqual(alive_after(self.crown, 1.0), 1)
        self.assertEqual(alive_after(self.crown, 4.5), 0)
        self.assertEqual(alive_after(self.frame, 4.5), 1)       # the per-frame tree track coasts for the foliage tidy's 8 s

    def test_the_published_box_of_a_crown_is_the_crown_maps_box_not_a_smoothed_one(self):
        tr = core.Tracker()
        for k in range(12):
            tr.update("lidar", [self.crown(l=4.0, w=3.5)], 100.0 + 0.1 * k, 0.0)
        tr.update("lidar", [self.crown(l=3.0, w=2.5)], 101.2, 0.0)
        out = tr.snapshot(101.2, 0.0)
        self.assertEqual((out[0]["l"], out[0]["w"]), (3.0, 2.5))


class TrackerHeadingTest(unittest.TestCase):
    def test_a_crown_detection_carries_its_own_heading(self):
        tr = core.Tracker()
        for k in range(8):
            tr.update("lidar", [core.Det(7, "tree", 10.0, -6.0, 1.0, 5.0, 2.5, 4.0, 1.0, None, noisy=True, fixed=True)], 100.0 + 0.1 * k, 0.0)
        out = tr.snapshot(100.8, 0.0)
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0]["yaw"], 1.0, delta=0.25)

    def test_other_trees_keep_their_old_behaviour(self):
        tr = core.Tracker()
        for k in range(20):   # a per-frame tree box is shown only after the foliage tidy's minimum number of detections (a crown is not held back, see above)
            tr.update("lidar", [core.Det(-1, "tree", 10.0, -6.0, 1.0, 5.0, 2.5, 4.0, 1.0, None, noisy=True)], 100.0 + 0.1 * k, 0.0)
        out = tr.snapshot(101.9, 0.0)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0]["yaw"], 0.0)


# ------------------------------------------------------------------------------------------------ the node
_SAVED = {}


def fake_node(over, port_off=0):
    """The real Bridge class on stub ROS modules with a fake clock and a recording stand-in for the WebSocket server (no socket is opened)."""
    import ros_stubs
    ros_stubs.install()
    ov = {"ws_host": "127.0.0.1", "ws_port": 40800 + port_off, "ui_port": 0, "lidar.ground_check_period": 0.0, "ego.fixed_speed": 3.0,
          "lidar.mount": [-0.2, 0.0, 0.6, 0.0, 0.0, 0.0]}
    ov.update(over)
    ros_stubs.FakeNode.overrides = ov
    import ros2_bridge
    clock = [1000.0]

    class Recorder:
        has_clients = True

        def __init__(self, *a, **k):
            self.clients, self.texts = [object()], []

        def start(self):
            pass

        def stop(self):
            pass

        def broadcast(self, text):
            self.texts.append(text)

    _SAVED.setdefault("time", ros2_bridge.time)           # put back by tearDownModule: the node tests in other files need the real ones
    _SAVED.setdefault("FeedServer", ros2_bridge.FeedServer)
    ros2_bridge.time = types.SimpleNamespace(time=lambda: clock[0], monotonic=lambda: clock[0], perf_counter=__import__("time").perf_counter, sleep=lambda s: None)
    ros2_bridge.FeedServer = Recorder
    node = ros2_bridge.Bridge()
    node._now = lambda: clock[0]
    cb = {t: c for _, t, c, _ in node.subs}
    tick = [c for p, c in node.timers if abs(p - 1 / node.rate) < 1e-9][0]
    return node, cb["/livox/lidar"], tick, clock


def lidar_msg(xyz, now):
    LIVOX = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("tag", "u1"), ("line", "u1"), ("timestamp", "<f8")])
    a = np.zeros(len(xyz), LIVOX)
    a["x"], a["y"], a["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    a["tag"] = 1
    a["timestamp"] = now * 1e9
    names = (("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7), ("timestamp", 18, 8))
    fields = [types.SimpleNamespace(name=n, offset=o, datatype=d, count=1) for n, o, d in names]
    st = types.SimpleNamespace(sec=int(now), nanosec=int(round((now % 1) * 1e9)))
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp=st), data=a.tobytes(), fields=fields, point_step=26, width=len(a), height=1, is_bigendian=False)


def run_node(node, send, tick, clock, boxes, frames, v=3.0):
    import json
    for k in range(frames):
        clock[0] = 1000.0 + 0.1 * k
        pose = (v * 0.1 * k, 0.0, 0.0)
        send(lidar_msg(mid360_frame([to_ego(b, pose) for b in boxes], MOUNT, n=10000, seed=k), clock[0]))
        clock[0] += 0.05
        tick()
    return [json.loads(t) for t in node.server.texts]


# ------------------------------------------------------------------------------------------------ the map's own rules, on synthetic points
def blob_points(rng, cx, cy, r=2.0, n=500, z0=1.8, z1=4.5):
    """Foliage returns of one crown (an ellipsoid of the given radius) in the ego frame."""
    out = []
    while len(out) < n:
        q = rng.uniform(-1, 1, 3)
        if (q ** 2).sum() <= 1:
            out.append((cx + q[0] * r, cy + q[1] * r, z0 + (q[2] + 1) / 2 * (z1 - z0)))
    return np.array(out)


def ground_points(rng, n=600):
    g = rng.uniform([-25, -25], [25, 25], (n, 2))
    return np.c_[g, rng.normal(0, 0.02, n)]


def feed(frames, cm=None, walls=None, dets=None, blobs=((15.0, -5.0),), dyaw=0.0, dx=0.0, seed=0, r=2.0):
    """`frames` frames of a car that stands still (or moves dx / turns dyaw per frame) with crowns at `blobs` (ego frame of the first frame)."""
    rng = np.random.default_rng(seed)
    cm = cm or cr.CrownMap()
    for _ in range(frames):
        p = np.vstack([ground_points(rng)] + [blob_points(rng, bx, by, r) for bx, by in blobs])
        cm.update(p, dx, 0.0, dyaw, 0.1, dets, walls)
    return cm


def summary(cm):
    return [(k["id"], round(k["cx"], 1), round(k["cy"], 1)) for k in cm.published()]


class MapRules(unittest.TestCase):
    """The rules that keep crowns off facades and off people, and that start the picture again after a turn or a jump: each is shown to matter
    by the same scene without it."""

    def test_a_crown_is_found_and_published_with_a_stable_id(self):
        cm = feed(40)
        self.assertEqual([(i, round(x), round(y)) for i, x, y in summary(cm)], [(1, 15, -5)])

    def test_foliage_evidence_on_a_building_outline_is_no_crown(self):
        wall = [np.array([[15.0, -9.0], [15.0, -1.0]])]          # a facade through the middle of the blob
        self.assertEqual(summary(feed(40, walls=wall)), [])
        self.assertEqual(len(summary(feed(40))), 1)
        self.assertEqual(len(summary(feed(40, walls=[np.array([[15.0, 14.0], [15.0, 24.0]])]))), 1, "a facade far from it changes nothing")
        cm = feed(40, walls=wall)
        self.assertTrue((cm.wallT > -1e8).any())
        self.assertFalse((feed(8).wallT > -1e8).any())

    def test_the_returns_inside_the_box_of_a_person_a_bicycle_or_a_cone_are_not_accumulated(self):
        rng = np.random.default_rng(0)
        pts = np.vstack([ground_points(rng), blob_points(rng, 15.0, -5.0, r=0.4, n=200)])
        for cls, skipped in (("pedestrian", True), ("bicycle", True), ("cone", True), ("tree", False), ("car", False)):
            cm = cr.CrownMap()
            d = core.Det(-1, cls, 15.0, -5.0, 0.0, 0.6, 0.6, 1.8, 1.0, None, True)
            for _ in range(5):
                cm.update(pts, 0.0, 0.0, 0.0, 0.1, [d])
            n = float(cm.A[0].sum())
            if skipped:
                self.assertLess(n, 1.0, cls)
            else:
                self.assertGreater(n, 500.0, cls)

    def test_nothing_is_accumulated_while_the_car_turns_and_the_picture_goes_after_a_turn_of_half_a_radian(self):
        cm = feed(30)
        self.assertEqual(len(summary(cm)), 1)
        before = float(cm.A[0].sum())
        cm = feed(10, cm=cm, dyaw=0.07)                           # 0.7 rad/s for a second: a turn of 0.7 rad
        self.assertEqual(float(cm.A[0].sum()), before, "no evidence is taken while the car turns")
        cm = feed(5, cm=cm)
        self.assertEqual(summary(cm), [], "the picture before the turn does not fit any more: forgotten")
        self.assertLess(float(cm.A[0].sum()), before)
        # a small turn (0.2 rad) is no reason to forget
        cm = feed(30)
        cm = feed(10, cm=cm, dyaw=0.02)
        cm = feed(5, cm=cm)
        self.assertEqual(len(summary(cm)), 1)

    def test_a_jump_of_the_odometry_starts_again_and_ids_are_not_reused(self):
        cm = feed(40)
        first = {i for i, _, _ in summary(cm)}
        rng = np.random.default_rng(1)
        cm.update(ground_points(rng), 100.0, 0.0, 0.0, 0.1)         # a step of 100 m in 0.1 s
        self.assertEqual(summary(cm), [])
        cm = feed(40, cm=cm, seed=3)
        again = {i for i, _, _ in summary(cm)}
        self.assertEqual(len(again), 1)
        self.assertFalse(first & again, (first, again))
        cm.update(ground_points(rng), float("nan"), 0.0, 0.0, 0.1)
        self.assertEqual(summary(cm), [])

    def test_the_grid_follows_a_long_drive(self):
        trees = [(20.0 + 14.0 * i, -6.0 if i % 2 else 6.0) for i in range(9)]
        rng = np.random.default_rng(0)
        cm, step = cr.CrownMap(), 0.8
        for k in range(140):                                         # 111 m at 8 m/s: more than the grid holds
            ex = step * k
            parts = [ground_points(rng)] + [blob_points(rng, tx - ex, ty, n=300) for tx, ty in trees if abs(tx - ex) < 28]
            cm.update(np.vstack(parts), 0.0 if k == 0 else step, 0.0, 0.0, 0.1)
        ex = step * 139
        got = {round(k["x"] + ex): round(k["y"]) for k in cm.ego_items()}
        self.assertTrue(any(abs(x - (20 + 14 * 7)) <= 2 and y == -6 for x, y in got.items()), got)       # the 8th tree (behind the car now) was found
        self.assertTrue(any(abs(x - (20 + 14 * 6)) <= 2 and y == 6 for x, y in got.items()), got)
        self.assertGreaterEqual(len({k["id"] for k in cm.published()}), 2)


class NodeMotionReset(unittest.TestCase):
    """ros2_bridge.Bridge._crown_motion starts the map again when the odometry reports a jump."""

    def stub(self, jumps):
        from types import SimpleNamespace as NS
        resets = []
        ego = NS(fixed=None, pose=(np.zeros(3), np.eye(3)), pose_t=100.0, pose_jumps=jumps, Rc=None, has_data=lambda now: True)
        return NS(_crown_prev=(99.9, 99.9), _crowns=NS(reset=lambda: resets.append(1)), ego=ego, _crown_jumps=0, _crown_pose=ego.pose,
                  _crown_age=0.0, _crown_pt=99.9, _crown_rate=(0.0, 0.0), odom_child_t=None, _throttle=lambda *a: False, get_logger=lambda: None), resets

    def test_a_pose_jump_resets_the_crown_map(self):
        import ros_stubs
        ros_stubs.install()
        import ros2_bridge
        node, resets = self.stub(jumps=1)
        ros2_bridge.Bridge._crown_motion(node, 100.0, 100.0)
        self.assertEqual(len(resets), 1)
        self.assertEqual(node._crown_jumps, 1)
        ros2_bridge.Bridge._crown_motion(node, 100.1, 100.1)      # the same count: no second reset
        self.assertEqual(len(resets), 1)


class NodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.boxes = []
        for i in range(4):
            cls.boxes += blob(14.0 + 7.0 * i, -8.0, i)

    def test_node_publishes_stable_tree_objects_for_the_crowns(self):
        node, send, tick, clock = fake_node({}, 0)
        self.assertTrue(node.crowns_on)
        msgs = run_node(node, send, tick, clock, self.boxes, 110)
        trees = [[o for o in m["objects"] if o["cls"] == "tree" and o["y"] < -5.0] for m in msgs[70:]]
        self.assertTrue(all(len(t) >= 2 for t in trees))
        ids = {o["id"] for t in trees for o in t}
        self.assertLessEqual(len(ids), 6, ids)        # four trees: a handful of ids over 40 frames, not a new one per view
        for m in msgs[70:]:
            for o in m["objects"]:
                if o["cls"] == "tree":
                    self.assertLessEqual(max(o["l"], o["w"]), 8.0)

    def test_off_switch_gives_the_old_behaviour(self):
        node, send, tick, clock = fake_node({"crowns.enabled": False}, 1)
        self.assertFalse(node.crowns_on)
        msgs = run_node(node, send, tick, clock, self.boxes[:120], 8)
        self.assertEqual(len(msgs), 8)

    def test_bad_values_never_stop_the_node(self):
        for key, bad in (("crowns.enabled", "maybe"), ("crowns.max_range", "far"), ("crowns.max_range", float("nan")), ("crowns.min_radius", -3),
                         ("crowns.max_radius", 0.5), ("crowns.suppress", "x"), ("crowns.mass_min", None), ("crowns.suppress_vehicles", []),
                         ("crowns.max_side", 0.1), ("crowns.max_side", "wide"), ("crowns.relief_overlap", 5), ("crowns.relief_overlap", float("nan")),
                         ("crowns.scatter_min", 0.0), ("crowns.scatter_min", "x"), ("crowns.wall_margin", -1), ("crowns.wall_margin", "wide")):
            node, send, tick, clock = fake_node({key: bad}, 2)
            msgs = run_node(node, send, tick, clock, self.boxes[:60], 3)
            self.assertEqual(len(msgs), 3, (key, bad))
            if key == "crowns.enabled":
                self.assertFalse(node.crowns_on)
            else:
                self.assertTrue(node.crowns_on, (key, bad))
                cfg = node._crowns.cfg
                self.assertTrue(math.isfinite(cfg.max_range) and 5.0 <= cfg.max_range <= 60.0)
                self.assertLess(cfg.min_radius, cfg.max_radius)
                self.assertTrue(2.0 <= cfg.max_side <= 12.0 and 0.0 <= cfg.relief_frac <= 0.6 and 0.05 <= cfg.scatter_min <= 0.6 and 0.0 <= cfg.wall_margin <= 5.0, (key, bad))

    def test_a_failure_in_the_layer_changes_nothing_else(self):
        node, send, tick, clock = fake_node({}, 3)

        def boom(*a, **k):
            raise RuntimeError("synthetic failure")

        node._crowns.update = boom
        msgs = run_node(node, send, tick, clock, self.boxes[:140], 12)
        self.assertEqual(len(msgs), 12)
        self.assertTrue(any(m["objects"] for m in msgs), "the other detections must still be published")
        self.assertTrue(any("crowns layer skipped a frame" in m for lvl, m in node.get_logger().lines))

    def test_settings_are_listed_and_documented(self):
        import ros2_bridge
        with open(os.path.join(HERE, "..", "bridge_params.yaml"), encoding="utf-8") as f:
            text = f.read()
        for name in ("enabled", "max_range", "suppress", "suppress_vehicles", "min_radius", "max_radius", "mass_min"):
            self.assertIn("crowns." + name, ros2_bridge.KNOWN_SETTINGS)
        for name in ("enabled", "max_range", "suppress", "min_radius", "max_radius", "mass_min"):
            self.assertRegex(text, r"(?m)^    crowns:\s*$[\s\S]*?^      " + name + r":")


def tearDownModule():
    if _SAVED:
        import ros2_bridge
        ros2_bridge.time = _SAVED["time"]
        ros2_bridge.FeedServer = _SAVED["FeedServer"]


if __name__ == "__main__":
    unittest.main()
