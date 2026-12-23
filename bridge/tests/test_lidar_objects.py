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
from lidar_sim import mid360_frame  # noqa: E402

MOUNT = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
CFG = lo.LidarCfg(origin=(-0.2, 0.0))


def run(boxes, seed=0, **kw):
    xyz = mid360_frame(boxes, MOUNT, seed=seed, **kw)
    p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
    return lo.detect(p, CFG)


def nearest(dets, x, y):
    return min(dets, key=lambda d: math.hypot(d.x - x, d.y - y)) if dets else None


def axis_err(a, truth):  # heading is modulo pi
    return abs(core.wrap(2 * (a - truth))) / 2


class Detector(unittest.TestCase):
    def test_empty_road_finds_nothing(self):
        for seed in range(3):
            self.assertEqual(run([], seed=seed), [])

    def test_sloped_ground_is_not_an_object(self):
        self.assertEqual(run([], ground_slope=(0.02, 0.01)), [])

    def test_scene_objects_found_with_sane_pose_class_and_size(self):
        # (cx, cy, yaw, l, w, h)
        car_ahead = (15.0, 0.0, 0.0, 4.6, 1.9, 1.5)     # seen from behind (+ a bit of one side)
        car_side = (22.0, 7.0, math.pi / 2, 4.6, 1.9, 1.5)  # crossing: a long flank faces us
        truck = (30.0, -3.6, 0.0, 8.5, 2.5, 3.3)
        ped = (9.0, -4.0, 0.0, 0.5, 0.5, 1.75)
        boxes = [car_ahead, car_side, truck, ped]
        found = {i: 0 for i in range(4)}
        err = {i: [] for i in range(4)}
        for seed in range(5):
            dets = run(boxes, seed=seed)
            for i, b in enumerate(boxes):
                d = nearest(dets, b[0], b[1])
                if d is None or math.hypot(d.x - b[0], d.y - b[1]) > 2.0:
                    continue
                found[i] += 1
                err[i].append((math.hypot(d.x - b[0], d.y - b[1]), axis_err(d.axis, b[2]) if d.cls != "pedestrian" else 0, d.cls, d.l, d.w))
        for i, name in enumerate(["car ahead", "car crossing", "truck", "pedestrian"]):
            self.assertGreaterEqual(found[i], 4, f"{name} found in only {found[i]}/5 frames")
        mean = lambda i, k: float(np.mean([e[k] for e in err[i]]))
        self.assertLess(mean(0, 0), 1.2); self.assertLess(mean(0, 1), math.radians(25))
        self.assertLess(mean(1, 0), 1.2); self.assertLess(mean(1, 1), math.radians(25))
        self.assertLess(mean(2, 0), 2.0); self.assertLess(mean(3, 0), 0.6)
        classes = lambda i: {e[2] for e in err[i]}
        self.assertTrue(classes(0) <= {"car", "suv"}, classes(0))
        self.assertTrue(classes(1) <= {"car", "suv"}, classes(1))
        self.assertTrue(classes(2) <= {"truck", "van"}, classes(2))
        self.assertEqual(classes(3), {"pedestrian"})
        # completed vehicle boxes have plausible length (a car seen from behind is still ~4.6 m long)
        self.assertGreater(mean(0, 3), 3.8)

    def test_no_duplicate_detections_per_object(self):
        dets = run([(15.0, 0.0, 0.0, 4.6, 1.9, 1.5)], seed=1)
        self.assertEqual(len(dets), 1, [(d.cls, round(d.x, 1), round(d.y, 1)) for d in dets])

    def test_two_cars_in_adjacent_lanes_stay_separate(self):
        dets = run([(18.0, 0.0, 0.0, 4.6, 1.9, 1.5), (18.0, 3.6, 0.0, 4.6, 1.9, 1.5)], seed=2)
        self.assertEqual(len(dets), 2, [(d.cls, round(d.x, 1), round(d.y, 1)) for d in dets])

    def test_long_wall_is_dropped(self):
        self.assertEqual([d for d in run([(15.0, 9.0, 0.0, 30.0, 0.3, 3.0)]) if d.l > 12], [])

    def test_cyclist_is_found_in_the_right_place(self):
        # The class is NOT asserted: a cyclist and a car's rear face have overlapping footprints (see module docstring).
        for yaw in (0.6, 0.9, 1.57, 2.2, -0.7):
            d = nearest(run([(12.0, -3.0, yaw, 1.8, 0.6, 1.7)], seed=1), 12.0, -3.0)
            self.assertIsNotNone(d, yaw)
            self.assertLess(math.hypot(d.x - 12.0, d.y + 3.0), 2.5, (yaw, d.x, d.y))  # a car-sized completion can shift the centre

    def test_car_from_directly_behind_is_a_car_not_a_bicycle(self):
        for seed in range(3):
            d = nearest(run([(15.0, 0.0, 0.0, 4.6, 1.9, 1.5)], seed=seed), 15.0, 0.0)
            self.assertIn(d.cls, ("car", "suv"))
            self.assertLess(math.hypot(d.x - 15, d.y), 1.0)

    def test_scipy_and_fallback_clusterings_agree(self):
        if lo._cc is None:
            self.skipTest("scipy not installed")
        xyz = mid360_frame([(15.0, 0.0, 0.0, 4.6, 1.9, 1.5), (9.0, -4.0, 0.0, 0.5, 0.5, 1.75), (30.0, 5.0, 0.0, 8.5, 2.5, 3.3)], MOUNT, seed=3)
        p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
        with_scipy = [(d.cls, round(d.x, 2), round(d.y, 2)) for d in lo.detect(p, CFG)]
        saved, lo._cc = lo._cc, None
        try:
            without = [(d.cls, round(d.x, 2), round(d.y, 2)) for d in lo.detect(p, CFG)]
        finally:
            lo._cc = saved
        self.assertEqual(sorted(with_scipy), sorted(without))

    # ---- the vehicle gate: things that are not road vehicles must not be reported as one
    VEHICLES = {"car", "suv", "van", "truck", "bus"}

    def vehicle_dets(self, boxes, veto=True, seeds=range(4)):
        cfg = lo.LidarCfg(origin=(-0.2, 0.0), veto=veto, evidence=veto)    # veto=False = the plain footprint rules only (the evidence rules are tested in test_vehicle_evidence.py)
        out = []
        for seed in seeds:
            xyz = mid360_frame(boxes, MOUNT, seed=seed)
            out += [d for d in lo.detect(core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0), cfg) if d.cls in self.VEHICLES]
        return out

    def assert_vetoed(self, boxes):
        # every scene here is called a vehicle by the plain footprint/height rules, so the gate is what removes it
        self.assertTrue(self.vehicle_dets(boxes, veto=False), "scene is not vehicle-shaped, so this test proves nothing")
        self.assertEqual(self.vehicle_dets(boxes), [])

    def test_building_column_is_not_a_truck(self):
        self.assert_vetoed([(14.0, 6.0, 0.0, 2.5, 1.0, 6.0)])      # a column 6 m tall (the scan stops at 4.2 m)
        self.assert_vetoed([(16.0, -7.0, 0.0, 1.2, 9.0, 6.0)])     # a portico wall

    def test_tree_with_canopy_is_not_a_vehicle(self):
        self.assert_vetoed([(12.0, 5.0, 0.0, 0.4, 0.4, 2.5), (12.0, 5.0, 0.0, 4.0, 4.0, 3.0, 2.5)])   # trunk + canopy from 2.5 m up

    def test_hedge_is_not_a_vehicle(self):
        self.assert_vetoed([(12.0, 5.0, 0.0, 4.6, 1.0, 1.0)])

    def test_a_short_stub_is_not_inflated_to_a_truck(self):
        dets = [d for seed in range(4) for d in run([(15.0, 6.0, 0.0, 1.0, 0.8, 3.0)], seed=seed)]
        self.assertTrue(dets and all(d.l < 3.0 and d.cls not in self.VEHICLES for d in dets), [(d.cls, d.l) for d in dets])

    def test_real_vehicle_sizes_still_pass_the_gate(self):
        for box in ((15.0, 0.0, 0.0, 4.6, 1.9, 1.5), (16.0, 3.6, 0.0, 4.9, 2.0, 1.8), (18.0, -3.6, 0.0, 5.2, 2.0, 2.0),
                    (24.0, -3.6, 0.0, 8.5, 2.5, 3.3), (22.0, 3.6, 0.0, 11.5, 2.55, 3.3)):
            n = len(self.vehicle_dets([box], seeds=range(5)))
            self.assertGreaterEqual(n, 4, f"{box}: only {n}/5 frames kept as a vehicle")

    def test_vehicles_pass_the_gate_with_a_high_mount(self):
        # a roof-height sensor cannot see the lower part of a nearby car (lowest beam -7 deg), so nothing 'touches the ground'
        mount = core.Mount.from_list([-0.2, 0.0, 1.5, 0.0, 0.0, 0.0])
        for sensor_z, expect_ok in ((1.5, True), (0.6, False)):    # the second proves the scene needs the mount-aware rule
            cfg = lo.LidarCfg(origin=(-0.2, 0.0), sensor_z=sensor_z)
            ok = 0
            for seed in range(4):
                xyz = mid360_frame([(5.0, 0.0, 0.0, 4.6, 1.9, 1.5)], mount, seed=seed)
                p = core.process_cloud(xyz, mount, max_points=100000, voxel=0.0)
                ok += any(d.cls in self.VEHICLES for d in lo.detect(p, cfg))
            self.assertTrue(ok >= 3 if expect_ok else ok <= 1, (sensor_z, ok))

    def test_a_car_under_an_overpass_is_still_a_car(self):
        slab = (15.0, 0.0, 0.0, 12.0, 30.0, 0.5, 4.6)   # an overpass, z0 4.6
        self.assertGreaterEqual(len(self.vehicle_dets([(15.0, 0.0, 0.0, 4.6, 1.9, 1.5), slab], seeds=range(4))), 3)

    def test_far_cars_are_not_called_low(self):
        # the gate must not cost a far car anything (the plain rules lose some at this range anyway: sparse returns)
        boxes = [(31.0, 0.0, 0.0, 4.6, 1.9, 1.5)]
        self.assertGreaterEqual(len(self.vehicle_dets(boxes, seeds=range(8))), len(self.vehicle_dets(boxes, veto=False, seeds=range(8))))

    def test_veto_counts_reasons_and_can_be_switched_off(self):
        xyz = mid360_frame([(14.0, 6.0, 0.0, 2.5, 1.0, 6.0)], MOUNT, seed=0)
        p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
        stats = {}
        lo.detect(p, CFG, stats)
        self.assertEqual(stats.get("veto_tall"), 1, stats)
        self.assertTrue(any(d.cls in self.VEHICLES for d in lo.detect(p, lo.LidarCfg(origin=(-0.2, 0.0), veto=False))))

    # ---- naming things that are not vehicles (foliage vs solid, pole): sim scenes only; see docs/02 for the evidence on real data
    def kinds_at(self, boxes, rng=(7.0, 11.0, 15.0), brg=(-0.5, 0.0, 0.5), yaws=(0.0, 1.0)):
        out = []
        for r in rng:
            for b in brg:
                for yaw in yaws:
                    cx, cy = r * math.cos(b), r * math.sin(b)
                    scene = [(cx, cy, yaw, *bx) for bx in boxes]
                    xyz = mid360_frame(scene, MOUNT, seed=int(r) + int(b * 10))
                    p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
                    d = nearest(lo.detect(p, CFG), cx, cy)
                    if d is not None and math.hypot(d.x - cx, d.y - cy) < 3.0:
                        out.append(d.cls)
        return out

    def test_solid_things_are_structure_not_trucks(self):
        # (a 3 m high, 4.5 m long wall still reads as a truck: same shape and size as one, known limit, see docs/02)
        for boxes in ([(6.0, 0.4, 4.5)], [(0.8, 0.8, 4.5)]):
            got = self.kinds_at(boxes)
            self.assertGreaterEqual(len(got), 8, (boxes, got))
            self.assertGreaterEqual(got.count("structure"), 0.8 * len(got), (boxes, got))
            self.assertFalse(set(got) & self.VEHICLES, (boxes, got))

    def test_solid_corner_views_are_not_trees(self):
        # a pillar or a building seen at a corner (two faces) scatters like foliage; the planarity check must keep it 'structure'
        for boxes in ([(1.0, 1.0, 3.0)], [(8.0, 8.0, 4.0)], [(0.6, 0.6, 4.0)]):
            got = self.kinds_at(boxes, yaws=(0.4, 0.8, 1.2))
            self.assertGreaterEqual(len(got), 6, (boxes, got))
            self.assertFalse({"tree", "bush"} & set(got), (boxes, got))
            stats = {}
            for yaw in (0.4, 0.8, 1.2):
                xyz = mid360_frame([(11.0, 3.0, yaw, *boxes[0])], MOUNT, seed=1)
                lo.detect(core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0), CFG, stats)
            self.assertFalse(stats.get("kind_tree") or stats.get("kind_bush"), stats)

    def test_planarity_separates_faces_from_scattered_points(self):
        rng = np.random.default_rng(3)
        th = 0.7
        c, s = math.cos(th), math.sin(th)
        t = rng.uniform(0, 5, 200)
        face = np.stack([t * c, t * s], 1) + rng.normal(0, 0.02, (200, 2))                    # one flat face
        corner = np.concatenate([face[:100], np.stack([-t[:100] * s, t[:100] * c], 1) + rng.normal(0, 0.02, (100, 2))])
        blob = rng.normal(0, 0.8, (200, 2))                                                   # a canopy seen from above
        self.assertGreater(lo.rect_planarity(face, th), 0.9)
        self.assertGreater(lo.rect_planarity(corner, th), 0.8)
        self.assertLess(lo.rect_planarity(blob, th), 0.5)

    def test_scattered_canopy_stays_a_tree(self):
        rng = np.random.default_rng(5)
        for n in (40, 150):
            q = rng.normal(0, 1, (n, 3))
            q /= np.linalg.norm(q, axis=1)[:, None] * 1.0 / rng.uniform(0.4, 1.0, n)[:, None]   # filled ellipsoid
            p3 = np.stack([10.0 + 1.0 * q[:, 0], 3.0 + 1.0 * q[:, 1], 3.5 + 0.8 * q[:, 2]], 1)
            rel = p3[:, 2]
            self.assertEqual(lo.cluster_kind(p3, rel, 2.0, 2.0, False, CFG, 0.3), "tree")

    def test_tree_and_lamp_post(self):
        got = self.kinds_at([(0.4, 0.4, 2.5), (4.0, 4.0, 3.0, 2.5)])
        self.assertGreaterEqual(got.count("tree"), 0.5 * len(got), got)   # trunk and canopy cluster together; sim canopy is a solid box, so only weak evidence
        got = self.kinds_at([(0.2, 0.2, 4.5)])
        self.assertGreaterEqual(got.count("pole"), 0.7 * len(got), got)

    def test_kinds_can_be_switched_off(self):
        xyz = mid360_frame([(14.0, 6.0, 0.0, 0.8, 0.8, 4.5)], MOUNT, seed=0)
        p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
        self.assertTrue(any(d.cls == "structure" for d in lo.detect(p, CFG)))
        self.assertFalse(any(d.cls == "structure" for d in lo.detect(p, lo.LidarCfg(origin=(-0.2, 0.0), kinds=False))))

    def test_speed(self):
        import time
        xyz = mid360_frame([(15.0, 0.0, 0.0, 4.6, 1.9, 1.5), (22.0, 7.0, 1.57, 4.6, 1.9, 1.5), (30.0, -3.6, 0.0, 8.5, 2.5, 3.3)] +
                           [(10.0 + 4 * i, -6.0, 0.0, 4.6, 1.9, 1.5) for i in range(6)], MOUNT, seed=4)
        p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
        t0 = time.perf_counter()
        for _ in range(10):
            lo.detect(p, CFG)
        ms = (time.perf_counter() - t0) * 100
        print(f"\n  detect(): {ms:.1f} ms per frame, {len(p)} points", end=" ")
        self.assertLess(ms, 120)


if __name__ == "__main__":
    unittest.main()
