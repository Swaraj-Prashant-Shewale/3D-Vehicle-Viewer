"""Tests of the vehicle evidence rules (vehicle_evidence.py): a footprint that fits a vehicle is only called one when the 3-D points agree.

Scenes come from the ray-cast MID-360 simulator (lidar_sim.py). Every 'not a vehicle' scene is first shown to be vehicle-shaped for the plain rules
(evidence=False), so a test cannot pass because the scene was never a candidate. The simulator knows no real vehicle: the positive controls are
boxes at the nominal sizes."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
import bridge_core as core  # noqa: E402
import lidar_objects as lo  # noqa: E402
import vehicle_evidence as ve  # noqa: E402
from lidar_sim import mid360_frame  # noqa: E402

MOUNT = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
VEHICLES = {"car", "suv", "van", "truck", "bus"}


def frames(boxes, seeds=range(4), stats=None, **cfg_kw):
    """-> one list of detections per simulated frame (default configuration unless cfg_kw says otherwise)."""
    cfg = lo.LidarCfg(origin=(-0.2, 0.0), **cfg_kw)
    out = []
    for seed in seeds:
        xyz = mid360_frame(boxes, MOUNT, seed=seed)
        out.append(lo.detect(core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0), cfg, stats))
    return out


def near(dets, x, y, r=3.0):
    return [d for d in dets if math.hypot(d.x - x, d.y - y) <= r]


def vehicle_frames(boxes, x, y, r=3.0, **kw):
    """number of frames (of 4) that hold a vehicle-class detection within r of (x, y)"""
    return sum(any(d.cls in VEHICLES for d in near(f, x, y, r)) for f in frames(boxes, **kw))


def blob(cx, cy, seed, rx, ry, z1, n):
    """a foliage column: n small boxes of random yaw filling an ellipse from the ground to z1 (a shrub or a tree with low branches)"""
    rng = np.random.default_rng(seed)
    boxes = []
    while len(boxes) < n:
        p = rng.uniform(-1, 1, 3)
        if (p ** 2).sum() > 1:
            continue
        s = rng.uniform(0.3, 0.5)
        zc = (p[2] + 1) / 2 * z1
        boxes.append((cx + p[0] * rx, cy + p[1] * ry, float(rng.uniform(0, math.pi)), s, s, s, max(0.0, zc - s / 2)))
    return boxes


def arc(cx, cy, radius, a0, a1, n, h, thick=0.2):
    """a curved wall (silo, round tower, curved facade): n short boards along a circle arc"""
    out = []
    for i in range(n):
        a = a0 + (a1 - a0) * (i + 0.5) / n
        out.append((cx + radius * math.cos(a), cy + radius * math.sin(a), a + math.pi / 2, radius * (a1 - a0) / n * 1.15, thick, h))
    return out


CAR = (15.0, 3.6, 0.0, 4.6, 1.9, 1.5)


class Scenes(unittest.TestCase):
    def assert_not_vehicle(self, boxes, x, y, r=3.0):
        # first the behaviour under test (default configuration), then the proof that the plain rules would call it a vehicle
        self.assertEqual(vehicle_frames(boxes, x, y, r), 0, [[(d.cls, round(d.x, 1), round(d.y, 1)) for d in near(f, x, y, r)] for f in frames(boxes)])
        self.assertGreaterEqual(vehicle_frames(boxes, x, y, r, evidence=False), 3, "scene is not vehicle-shaped for the plain rules: the test proves nothing")

    def test_dense_foliage_column_is_not_a_truck_but_a_tree(self):
        boxes = blob(14.0, 5.0, 1, 1.5, 1.2, 2.8, 70)
        self.assert_not_vehicle(boxes, 14.0, 5.0)
        names = {d.cls for f in frames(boxes) for d in near(f, 14.0, 5.0)}
        self.assertTrue(names <= {"tree", "bush", "unknown", "structure"} and names & {"tree", "bush"}, names)   # it is named for what it is

    def test_a_box_of_suv_footprint_taller_than_any_suv_is_not_an_suv(self):
        self.assert_not_vehicle([(14.0, 5.0, 0.0, 3.5, 1.5, 2.4)], 14.0, 5.0)     # a kiosk, a doorway, a hedge end

    def test_a_curved_wall_of_truck_size_is_not_a_truck(self):
        # van / truck / bus are slab-sided: a curved facade has its points on neither of two face lines
        self.assert_not_vehicle(arc(19.0, 6.0, 5.0, math.radians(140), math.radians(220), 10, 3.2), 15.0, 6.0)

    def test_a_post_of_truck_height_and_a_wall_edge_is_not_a_truck(self):
        # the footprint rules call anything over 2.5 m high and 1.3 m long a truck; a truck shows at least its 2.5 m wide rear face
        self.assert_not_vehicle([(14.0, 5.0, 0.0, 2.2, 0.4, 3.3)], 14.0, 5.0, r=4.5)    # the plain rules also inflate it to a 8.5 m truck box

    def test_a_lamp_post_touching_a_parked_car_does_not_make_it_tall(self):
        # the highest point is the post (3.5 m), the body of the cluster is the car: tests/drive_sim.py parks cars 0.65 m from such posts
        boxes = [CAR, (15.0, 5.3, 0.0, 0.3, 0.3, 3.5)]
        plain = vehicle_frames(boxes, 15.0, 3.6, evidence=False)
        self.assertGreaterEqual(plain, 3)
        self.assertGreaterEqual(vehicle_frames(boxes, 15.0, 3.6), plain - 1)

    def test_cars_parked_in_a_street_canyon_keep_their_label(self):
        # tests/drive_sim.py's street: cars 5 m from the axis, building walls 2.6 m high only 1.75 m behind their far side. A first version of the
        # evidence rules (a tall neighbour within 2 m, 'embedded') removed these cars in every frame with few points; that sign was dropped
        street = [(12.0, 7.8, 0.0, 40.0, 0.6, 2.6), (12.0, -7.8, 0.0, 40.0, 0.6, 2.6)] + \
                 [(x, 5.1, 0.0, 4.3, 1.9, 1.5) for x in (6.0, 14.0, 22.0)] + [(x, -5.1, 0.0, 4.3, 1.9, 1.5) for x in (10.0, 18.0)]
        count = lambda **kw: sum(sum(d.cls in VEHICLES and abs(abs(d.y) - 5.1) < 1.5 for d in f) for f in frames(street, seeds=range(6), **kw))
        plain = count(evidence=False)
        self.assertGreaterEqual(plain, 18)
        self.assertGreaterEqual(count(), plain - 2)

    def test_vehicles_that_stand_alone_or_next_to_low_things_keep_their_label(self):
        nominal = {"car": CAR, "suv": (16.0, 3.6, 0.0, 4.9, 2.0, 1.8), "van": (18.0, -3.6, 0.0, 5.2, 2.0, 2.0),
                   "truck": (24.0, -3.6, 0.0, 8.5, 2.5, 3.3), "bus": (22.0, 3.6, 0.0, 11.5, 2.55, 3.3)}
        for name, b in nominal.items():
            self.assertGreaterEqual(vehicle_frames([b], b[0], b[1]), 3, f"{name} alone")
        hedge = (15.0, 6.6, 0.0, 14.0, 0.8, 1.2)                                   # a low hedge beside the car: not taller than a car
        self.assertGreaterEqual(vehicle_frames([CAR, hedge], 15.0, 3.6), 3, "car beside a hedge")
        other = (21.8, 3.6, 0.0, 4.6, 1.9, 1.5)                                    # a row of parked cars (1.2 m between them) keeps its labels
        for x in (15.0, 21.8):
            plain = vehicle_frames([CAR, other], x, 3.6, evidence=False)
            self.assertGreaterEqual(plain, 1)
            self.assertGreaterEqual(vehicle_frames([CAR, other], x, 3.6), plain - 1, f"car at x={x} in a row")

    def test_the_switch_restores_the_plain_rules_and_the_counters_name_the_reasons(self):
        boxes = blob(14.0, 5.0, 1, 1.5, 1.2, 2.8, 70)
        on, off = {}, {}
        frames(boxes, stats=on)
        frames(boxes, stats=off, evidence=False)
        self.assertGreater(sum(v for k, v in on.items() if k.startswith("evidence_")), 0, on)      # the whole column reads as a truck: 'slab' or 'foliage' fires
        self.assertFalse([k for k in off if k.startswith("evidence_")], off)
        kiosk, stats = [(14.0, 5.0, 0.0, 3.5, 1.5, 2.4)], {}
        frames(kiosk, stats=stats)
        self.assertGreater(stats.get("evidence_tall", 0), 0, stats)
        stats = {}
        frames(arc(19.0, 6.0, 5.0, math.radians(140), math.radians(220), 10, 3.2), stats=stats)
        self.assertGreater(stats.get("evidence_slab", 0), 0, stats)
        stats = {}
        frames([(14.0, 5.0, 0.0, 2.2, 0.4, 3.3)], stats=stats)
        self.assertGreater(stats.get("evidence_narrow", 0), 0, stats)

    def test_a_failure_inside_the_evidence_code_never_stops_detection(self):
        saved, n0 = ve.assess, ve.errors

        def broken(*a, **k):
            raise RuntimeError("boom")
        ve.assess = broken
        try:
            stats = {}
            got = frames([CAR], stats=stats)
        finally:
            ve.assess = saved
        self.assertGreaterEqual(sum(any(d.cls in VEHICLES for d in near(f, 15.0, 3.6)) for f in got), 3)   # the footprint label is kept
        self.assertGreater(ve.errors, n0)
        self.assertIn("boom", ve.last_error)
        self.assertGreater(stats.get("evidence_error", 0), 0)


class Rules(unittest.TestCase):
    """assess() on hand-made clusters"""

    def wall_points(self, n=60, length=4.0, h=1.5, y=5.0):
        rng = np.random.default_rng(0)
        x = rng.uniform(10.0, 10.0 + length, n)
        z = rng.uniform(0.3, h, n)
        p = np.stack([x, np.full(n, y) + rng.normal(0, 0.01, n), z], axis=1)
        return p, z

    def assess(self, cls, p, rel, cfg=None, range_m=0.0):
        th, (u0, u1), (v0, v1) = lo.min_area_rect(p[:, :2])
        return ve.assess(cls, p, rel, th, max(u1 - u0, v1 - v0), cfg, range_m)

    def test_a_flat_low_face_earns_the_label(self):
        p, rel = self.wall_points()
        self.assertEqual(self.assess("car", p, rel)[1], [])

    def test_height_limit_for_car_and_suv_only(self):
        p, rel = self.wall_points(h=2.4)
        self.assertEqual(self.assess("suv", p, rel), (1.0, ["tall"]))
        self.assertNotIn("tall", self.assess("van", p, rel)[1])

    def test_scattered_points_are_foliage(self):
        rng = np.random.default_rng(1)
        p = rng.uniform([10.0, 5.0, 0.3], [13.0, 7.5, 1.75], (80, 3))
        score, why = self.assess("suv", p, p[:, 2])
        self.assertEqual(why, ["foliage"])
        self.assertGreaterEqual(score, 1.0)
        score, why = self.assess("suv", p[:15], p[:15, 2])     # too few points to judge the shape (but not 'few' either)
        self.assertEqual(why, [])

    def test_few_points_in_range_reject_and_far_clusters_are_not_judged_by_count(self):
        p, rel = self.wall_points(n=10)
        self.assertEqual(self.assess("car", p, rel, range_m=15.0)[1], ["few"])
        self.assertGreaterEqual(self.assess("car", p, rel, range_m=15.0)[0], 1.0)
        self.assertEqual(self.assess("car", p, rel, range_m=30.0)[1], [])      # beyond few_range every cluster is sparse: no verdict from the count

    def test_a_truck_must_show_its_rear_face_or_a_flank(self):
        p, rel = self.wall_points(length=2.0, h=3.3)
        self.assertEqual(self.assess("truck", p, rel)[1], ["narrow"])
        p, rel = self.wall_points(length=2.6, h=3.3)
        self.assertNotIn("narrow", self.assess("truck", p, rel)[1])

    def test_the_body_height_decides_not_the_highest_point(self):
        p, rel = self.wall_points(h=1.5)
        p, rel = np.vstack([p, [[10.5, 5.0, 3.5]] * 3]), np.r_[rel, [3.5] * 3]      # a lamp post touching the car: 3 points up to 3.5 m
        self.assertEqual(self.assess("car", p, rel)[1], [])

    def test_the_shape_signs_need_enough_points(self):
        rng = np.random.default_rng(3)
        p = rng.uniform([10, 4, 0.2], [12, 6, 1.6], (60, 3))          # scattered in three directions
        self.assertIn("foliage", self.assess("car", p, p[:, 2])[1])
        p = p[:19]                                                    # the same with one point fewer than min_points (20): no judgement of the shape
        self.assertNotIn("foliage", self.assess("car", p, p[:, 2], range_m=30.0)[1])


class AuxAndAlt(unittest.TestCase):
    """lidar_objects.vehicle_aux (what the completed box no longer shows) and alt_view (what the cluster is if it is not a vehicle)."""

    CFG = lo.LidarCfg(origin=(-0.2, 0.0))

    def aux(self, others, box=(12.0, 3.5, 0.0, 4.6, 1.9)):
        rng = np.random.default_rng(1)
        pts = np.stack([rng.uniform(10.0, 14.0, 80), rng.uniform(3.0, 4.0, 80)], 1)
        p3 = np.c_[pts, rng.uniform(0.3, 1.2, 80)]
        return lo.vehicle_aux(pts, p3, p3[:, 2], box, np.asarray(others, float).reshape(-1, 2), self.CFG)

    def test_the_gap_is_to_the_third_nearest_point_of_another_cluster(self):
        # the car box spans y 2.55 .. 4.45. Two stray points touching it and a third one metre away: one or two points are not a neighbour
        near = [[12.0, 4.5], [12.5, 4.5], [12.0, 5.45]]
        self.assertAlmostEqual(self.aux(near)["gap"], 1.0, delta=0.05)
        self.assertEqual(self.aux([[12.0, 4.5], [12.5, 4.5]])["gap"], 3.0)          # fewer than three points around: nothing is there
        self.assertEqual(self.aux([])["gap"], 3.0)
        self.assertAlmostEqual(self.aux(near + [[12.0, 4.5]] * 3)["gap"], 0.05, delta=0.01)    # three points at the box edge points: it touches something

    def test_stray_points_that_are_no_cluster_are_not_a_neighbour(self):
        extra = np.array([[11.8, 5.6, 0.8], [12.0, 5.6, 0.8], [12.2, 5.6, 0.8], [12.0, 5.7, 0.9]])      # four points: below min_points, no cluster
        xyz = mid360_frame([(12.0, 3.5, 0.0, 4.6, 1.9, 1.5)], MOUNT, seed=0)
        p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
        cars = [d for d in lo.detect(np.vstack([p, extra]), self.CFG) if d.cls in VEHICLES and d.aux]
        self.assertTrue(cars)
        self.assertEqual(cars[0].aux["gap"], 3.0)

    def alt(self, pts, e_long=None, cfg=None):
        pts = np.asarray(pts, float)
        cfg = cfg or lo.LidarCfg(origin=(-0.2, 0.0), kinds=False)          # no kind: the visible box of an 'unknown'
        e_long = e_long if e_long is not None else float(np.ptp(pts[:, 0]))
        return lo.alt_view(pts, None, None, 0.0, e_long, 0.5, False, cfg)

    def line(self, length, width=0.5, n=40):
        return np.stack([np.linspace(10.0, 10.0 + length, n), np.linspace(3.0, 3.0 + width, n)], 1)

    def test_a_visible_extent_is_given_for_a_stretch_of_a_few_metres(self):
        a = self.alt(self.line(3.0))
        self.assertEqual(a[0], "unknown")
        self.assertAlmostEqual(a[4], 3.0, delta=0.05)

    def test_a_stretch_longer_than_six_metres_that_is_no_kind_is_not_shown(self):
        self.assertIsNone(self.alt(self.line(7.0)))
        self.assertIsNone(self.alt(self.line(3.0), cfg=lo.LidarCfg(origin=(-0.2, 0.0), kinds=False, keep_unknown=False)))

    def test_a_visible_extent_under_the_minimum_size_is_not_shown(self):
        self.assertIsNone(self.alt(self.line(0.5, 0.3)))
        self.assertIsNotNone(self.alt(self.line(0.5, 0.3), cfg=lo.LidarCfg(origin=(-0.2, 0.0), kinds=False, alt_min_size=0.3)))


if __name__ == "__main__":
    unittest.main()
