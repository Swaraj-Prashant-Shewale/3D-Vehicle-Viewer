"""Tests of structures.py (building / facade outlines) on synthetic LiDAR scenes: lidar_sim shoots rays at boxes, the frames go through
core.process_cloud and lidar_objects.detect exactly as in the bridge, and the car drives past in the ground (world) frame.

Run:  python -B tests/test_structures.py        (about a minute: every scene is 40 - 240 frames of 9000 points)

Coordinates: ego frame x forward, y left. A box is (cx, cy, yaw, length, width, height[, z0]) in the world. The car drives along +x
at 3 m/s with the building on its left. What these tests do NOT show: behaviour on the real vehicle or with real ROS 2 (nothing ran there),
and real foliage / glass / clutter (the boxes are opaque and perfectly flat). The recordings are used by the evaluation tool, not here.
"""
import json
import math
import os
import sys
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
import bridge_core as core  # noqa: E402
import lidar_objects as lo  # noqa: E402
import structures as st  # noqa: E402
from lidar_sim import mid360_frame  # noqa: E402

MOUNT = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
LCFG = lo.LidarCfg(origin=(-0.2, 0.0))
WALL_Y = 7.7          # the facade of a wall box centred at y = 8 with 0.6 m thickness (the side facing the car)


# ------------------------------------------------------------------------------------------------ the scene driver
def to_ego(box, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    dx, dy = box[0] - x, box[1] - y
    return (c * dx + s * dy, -s * dx + c * dy, box[2] - th) + tuple(box[3:])


def drive(static, path, sm=None, n=9000, seed=0, moving=None, dt=0.1, glitch=None, dets_on=True):
    """Drive the poses of `path` (world x, y, yaw per frame). moving(k) -> extra boxes of frame k. glitch {k: (dx, dy, dyaw)} adds a false
    odometry step to the motion given to the map at frame k. Returns (map, [(k, structures, dets)])."""
    sm = sm or st.StructureMap()
    hist, prev = [], None
    for k, pose in enumerate(path):
        boxes = list(static) + (moving(k) if moving else [])
        xyz = mid360_frame([to_ego(b, pose) for b in boxes], MOUNT, n=n, seed=seed + k)
        p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
        dets = lo.detect(p, LCFG) if dets_on else None
        if prev is None:
            dx = dy = dyaw = 0.0
        else:
            c, s = math.cos(prev[2]), math.sin(prev[2])
            wx, wy = pose[0] - prev[0], pose[1] - prev[1]
            dx, dy, dyaw = c * wx + s * wy, -s * wx + c * wy, core.wrap(pose[2] - prev[2])
        if glitch and k in glitch:
            dx, dy, dyaw = dx + glitch[k][0], dy + glitch[k][1], dyaw + glitch[k][2]
        prev = pose
        sm.update(p, dx, dy, dyaw, dt, dets)
        hist.append((k, sm.structures(), dets))
    return sm, hist


def straight(n, v=3.0, dt=0.1):
    return [(v * dt * k, 0.0, 0.0) for k in range(n)]


def world(items, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    out = []
    for it in items:
        P = np.array(it["pts"], float)
        out.append(np.stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]], 1))
    return out


def seg_dist(p, a, b):
    ab = b - a
    t = np.clip(((p - a) @ ab) / max(float(ab @ ab), 1e-9), 0, 1)
    return float(np.hypot(*(p - (a + t * ab))))


def dist_to_polys(p, polys):
    return min(seg_dist(p, P[i], P[i + 1]) for P in polys for i in range(len(P) - 1))


def sample(P, step=0.5):
    out = []
    for a, b in zip(P[:-1], P[1:]):
        m = max(int(np.hypot(*(b - a)) / step), 1)
        out.extend(a + (b - a) * (i / m) for i in range(m))
    out.append(P[-1])
    return np.array(out)


def ring_area(P):
    x, y = P[:, 0], P[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def check_schema(tc, items):
    tc.assertLessEqual(len(items), 64)
    ids = [it["id"] for it in items]
    tc.assertEqual(len(ids), len(set(ids)), "ids must be unique within a message")
    for it in items:
        tc.assertIsInstance(it["id"], int)
        tc.assertGreaterEqual(it["id"], 0)
        tc.assertIsInstance(it["closed"], bool)
        tc.assertTrue(math.isfinite(it["h"]) and 0.5 <= it["h"] <= 60.0, it["h"])
        pts = it["pts"]
        tc.assertTrue(2 <= len(pts) <= 64, len(pts))
        for q in pts:
            tc.assertEqual(len(q), 2)
            tc.assertTrue(all(math.isfinite(v) and round(v, 2) == v for v in q), q)
        if "t" in it:
            tc.assertTrue(math.isfinite(it["t"]) and 0.05 <= it["t"] <= 5.0)
        if it["closed"]:
            tc.assertGreaterEqual(len(pts), 3)
            tc.assertNotEqual(pts[0], pts[-1], "a ring must not repeat its first vertex")
            tc.assertGreater(ring_area(np.array(pts)), 0.0, "rings are counter-clockwise")
    json.dumps(items)       # plain python numbers: the bridge puts it into JSON


WALL = [(10.0, 8.0, 0.0, 40.0, 0.6, 9.0)]    # world x -10 .. 30, facade at y = 7.7


def wall_frame(X, rng, y0=8.0, height=6.0, x_lo=-1e9, x_hi=1e9, n=4000, r_max=38.0):
    """Ego-frame points (car at world (X, 0), heading +x) of a flat wall along y = y0 (its face towards the car) from world x_lo to x_hi, plus
    ground. Direct points (no ray tracing): for long drives and many frames."""
    lo, hi = max(X - r_max - 2, x_lo), min(X + r_max + 2, x_hi)
    if hi > lo:
        wx = rng.uniform(lo, hi, n)
        w = np.c_[wx - X, y0 + rng.normal(0, 0.02, n), rng.uniform(0, height, n)]
    else:
        w = np.zeros((0, 3))
    g = np.c_[rng.uniform(-35, 35, 2000), rng.uniform(-35, y0, 2000), rng.normal(0, 0.03, 2000)]
    p = np.vstack([w, g])
    return p[np.hypot(p[:, 0], p[:, 1]) < r_max]


class _Det:
    def __init__(self, cls, x, y, l=4.0, w=2.0, axis=0.0):
        self.cls, self.x, self.y, self.l, self.w, self.axis = cls, x, y, l, w, axis


# ------------------------------------------------------------------------------------------------ scenes
class Scenes(unittest.TestCase):
    def test_long_wall_with_a_pedestrian_walking_in_front_of_part_of_it(self):
        def ped(k):
            return [(5.0 + 1.4 * 0.1 * k, 6.0, 0.0, 0.5, 0.5, 1.7)]      # walks 1.7 m from the facade
        path = straight(70)
        sm, hist = drive(WALL, path, moving=ped)
        ids = set()
        for k, items, dets in hist:
            check_schema(self, items)
            if k >= 20:
                self.assertEqual(len(items), 1, f"frame {k}: one outline for one wall")
                ids.add(items[0]["id"])
        self.assertEqual(len(ids), 1, "the id stays")
        it = hist[-1][1][0]
        P = np.array(it["pts"])
        self.assertFalse(it["closed"])
        self.assertLess(float(np.abs(P[:, 1] - WALL_Y).max()), 0.35, "the walking person is not drawn into the outline")
        self.assertGreater(float(P[:, 0].max() - P[:, 0].min()), 30.0, "the long wall comes out whole")
        self.assertGreaterEqual(it["h"], 4.0)
        peds = [d for d in hist[-1][2] if d.cls == "pedestrian"]
        self.assertTrue(peds, "the person is still detected")
        self.assertFalse(any(sm.suppresses(d) for d in peds), "a person is never suppressed")

    def test_building_with_a_recessed_bay_is_one_outline_with_a_step_in(self):
        bld = [(6, 8, 0, 12, 0.6, 9), (24, 8, 0, 12, 0.6, 9), (15, 11, 0, 6.6, 0.6, 9),
               (12.0, 9.5, 0, 0.6, 3.6, 9), (18.0, 9.5, 0, 0.6, 3.6, 9)]
        # the whole facade is assembled while the car drives past it (about 8 s); with other noise seeds the join can take longer
        _, hist = drive(bld, straight(100))
        items = hist[-1][1]
        check_schema(self, items)
        self.assertEqual(len(items), 1, "front, bay and the other front are one structure")
        P = np.array(items[0]["pts"])
        self.assertGreaterEqual(len(P), 5, "the bay shows as vertices")
        self.assertGreater(float(P[:, 1].max()), 10.3, "the back of the bay (3 m deeper)")
        self.assertLess(float(P[:, 1].min()), 8.0)
        self.assertFalse(items[0]["closed"])

    def test_two_buildings_with_a_4_m_alley_do_not_merge(self):
        al = [(0, 10, 0, 22, 8, 10), (26, 10, 0, 22, 8, 10)]     # world x -11..11 and 15..37, facades at y = 6
        path = straight(70)
        _, hist = drive(al, path)
        for k, items, _ in hist[40:]:
            check_schema(self, items)
            polys = world(items, path[k])
            self.assertGreaterEqual(len(polys), 2, f"frame {k}: two buildings, two outlines")
            for P in polys:    # nothing runs along the facade line across the alley
                for a, b in zip(P[:-1], P[1:]):
                    if abs(a[1] - 6.0) < 0.5 and abs(b[1] - 6.0) < 0.5:
                        crosses = (a[0] < 11.5 and b[0] > 14.5) or (b[0] < 11.5 and a[0] > 14.5)
                        self.assertFalse(crosses, f"frame {k}: an edge crosses the alley")

    def test_l_shaped_corner_is_one_polyline_with_the_corner_vertex(self):
        L = [(10, 8, 0, 30, 0.6, 9), (24.7, -3.0, 0, 0.6, 22, 9)]   # facade y = 7.7 from x -5 to 25, then x = 24.4 going to y = -14
        path = straight(70)
        _, hist = drive(L, path)
        items = hist[-1][1]
        check_schema(self, items)
        self.assertEqual(len(items), 1)
        P = world(items, path[-1])[0]
        self.assertGreaterEqual(len(P), 3)
        self.assertLess(min(float(np.hypot(*(q - np.array([24.4, 7.7])))) for q in P), 0.8, "a vertex at the corner")
        self.assertFalse(items[0]["closed"], "an L is not closed into a footprint: the far side was never seen")

    def test_tree_next_to_a_wall_is_not_merged_into_it(self):
        tree = WALL + [(12, 5.5, 0, 0.4, 0.4, 3.0), (12, 5.5, 0, 3.0, 3.0, 2.5, 3.0)]   # trunk and a canopy 2.2 m from the facade
        path = straight(70)
        _, hist = drive(tree, path)
        items = hist[-1][1]
        check_schema(self, items)
        self.assertTrue(items)
        wp = world(items, path[-1])
        for P in wp:
            self.assertLess(float(np.abs(P[:, 1] - WALL_Y).max()), 0.45, "the outline stays on the wall: it does not wrap round the tree")
        self.assertGreater(dist_to_polys(np.array([12.0, 5.5]), wp), 1.5, "nothing at the trunk")
        # honest limit: the canopy hides the wall's upper part right behind it, so the wall comes in two pieces there (not asserted)

    def test_parked_car_next_to_a_wall_stays_a_car(self):
        car = WALL + [(12, 6.0, 0, 4.5, 1.9, 1.5)]      # its side is 0.75 m from the facade
        path = straight(70)
        sm, hist = drive(car, path)
        items = hist[-1][1]
        check_schema(self, items)
        self.assertEqual(len(items), 1)
        P = np.array(world(items, path[-1])[0])
        self.assertLess(float(np.abs(P[:, 1] - WALL_Y).max()), 0.35, "the car does not bend the outline")
        cars = [d for d in hist[-1][2] if d.cls in st.VEHICLE_CLASSES]
        self.assertTrue(cars, "the car is detected")
        self.assertFalse(any(sm.suppresses(d) for d in cars), "a car beside a wall is not suppressed")

    def test_big_vehicle_touching_a_building_is_a_known_limit(self):
        # A 4 m tall, 12 m long bus touching the facade looks like part of the building: the outline makes a bump round it. This documents
        # the failure; it only checks that the output stays valid and is never closed into a ring.
        bus = WALL + [(8, 6.45, 0, 12, 2.5, 4.0)]
        _, hist = drive(bus, straight(70))
        for k, items, _ in hist:
            check_schema(self, items)
        items = hist[-1][1]
        self.assertTrue(items)
        self.assertFalse(any(it["closed"] for it in items), "never a ring from one side")

    def test_ego_turning(self):
        x = y = th = 0.0
        path = []
        for k in range(90):
            path.append((x, y, th))
            x += 0.3 * math.cos(th)
            y += 0.3 * math.sin(th)
            th += 0.015 if k > 10 else 0.0           # 0.15 rad/s: a gentle left turn of about 0.9 rad in 9 s
        walls = [(10.0, 8.0, 0.0, 40.0, 0.6, 9.0), (28.0, -6.0, 0.0, 0.6, 30.0, 9.0)]
        sm, hist = drive(walls, path)
        truth = [np.array([[-10.0, 7.7], [30.0, 7.7]]), np.array([[27.7, -21.0], [27.7, 9.0]])]
        worst = 0.0
        for k, items, _ in hist[25:]:
            check_schema(self, items)
            for P in world(items, path[k]):
                for q in sample(P, 1.0):
                    worst = max(worst, dist_to_polys(q, truth))
        self.assertLess(worst, 0.7, f"every outline point is within 0.7 m of a true wall (worst {worst:.2f}): turning does not smear walls")
        self.assertTrue(hist[-1][1], "something is still shown at the end of the turn")

    def test_a_false_odometry_jump_clears_the_map_and_nothing_stale_is_shown(self):
        path = straight(80)
        sm, hist = drive(WALL, path, glitch={40: (12.0, 0.0, 0.0)})     # 12 m in 0.1 s: over max_step
        self.assertTrue(hist[39][1], "the wall was shown before")
        self.assertEqual(hist[40][1], [], "after the jump: nothing, instead of a wall 12 m off")
        for k, items, _ in hist[41:]:
            check_schema(self, items)
        last = hist[-1][1]          # it comes back at the true place
        self.assertTrue(last, "the wall is back within 4 s")
        P = world(last, path[-1])[0]
        self.assertLess(float(np.abs(P[:, 1] - WALL_Y).max()), 0.35)

    def test_a_jump_in_yaw_clears_the_map_too(self):
        sm, hist = drive(WALL, straight(50), glitch={30: (0.0, 0.0, 2.0)})
        self.assertTrue(hist[29][1])
        self.assertEqual(hist[30][1], [])

    def test_no_points(self):
        sm = st.StructureMap()
        for _ in range(5):
            sm.update(np.zeros((0, 3), np.float32), 0.3, 0.0, 0.0, 0.1, None)
            self.assertEqual(sm.structures(), [])
        nan = np.full((50, 3), np.nan, np.float32)
        sm.update(nan, 0.3, 0.0, 0.0, 0.1, [])
        sm.update(np.ones((5, 3)), 0.3, 0.0, 0.0, 0.1, None)
        self.assertEqual(sm.structures(), [])
        # a wall seen, then 5 s without points: it fades or stays but nothing breaks, and the output stays valid
        sm, _ = drive(WALL, straight(40))
        for _ in range(50):
            sm.update(np.zeros((0, 3), np.float32), 0.3, 0.0, 0.0, 0.1, None)
        check_schema(self, sm.structures())

    def test_bad_numbers_never_raise(self):
        sm = st.StructureMap()
        p = np.random.default_rng(1).uniform(-30, 30, (3000, 3)).astype(np.float32)
        for dx, dy, dyaw, dt in ((float("nan"), 0, 0, 0.1), (0, float("inf"), 0, 0.1), (0, 0, float("nan"), 0.1), (0.3, 0, 0, -1.0),
                                 (0.3, 0, 0, float("nan")), (0.3, 0, 0, 1e9), (1e9, 0, 0, 0.1), (0.3, 0, 7.0, 0.1)):
            sm.update(p, dx, dy, dyaw, dt, None)
            check_schema(self, sm.structures())
        sm.update(p.astype(np.float64), 0.3, 0, 0, 0.1, None)
        check_schema(self, sm.structures())

    def test_one_structure_per_building_with_stable_ids_and_bounded_drift(self):
        two = [(10.0, 8.0, 0.0, 40.0, 0.6, 9.0), (10.0, -9.0, 0.0, 30.0, 0.6, 7.0)]      # walls on both sides of a street
        path = straight(130)
        sm, hist = drive(two, path)
        by_id = {}
        for k, items, _ in hist:
            check_schema(self, items)
            for it in items:
                by_id.setdefault(it["id"], []).append(k)
        long_lived = {i: v for i, v in by_id.items() if len(v) > 60}
        self.assertEqual(len(long_lived), 2, f"two walls, two ids that last: {sorted(by_id)}")
        for k in range(30, 130):
            self.assertEqual(len(hist[k][1]), 2, f"frame {k}: {len(hist[k][1])} structures for 2 walls")
        for i, v in long_lived.items():       # the wall line (the perpendicular position) does not wander
            ys = []
            for k in v:
                it = next(s for s in hist[k][1] if s["id"] == i)
                ys.append(float(np.median(world([it], path[k])[0][:, 1])))
            self.assertLess(max(ys) - min(ys), 0.15, f"id {i} wandered {max(ys) - min(ys):.2f} m")

    def test_a_footprint_that_was_seen_all_the_way_round_becomes_a_ring(self):
        cx, cy, R, n = 30.0, 0.0, 16.0, 240
        box = [(cx, cy, 0.3, 14, 10, 12)]
        pos = []
        for k in range(n):
            a = 2 * math.pi * k / n * 1.3
            pos.append((cx + R * math.cos(a - math.pi), cy + R * math.sin(a - math.pi)))
        path = [(pos[k][0], pos[k][1], math.atan2(pos[(k + 1) % n][1] - pos[k][1], pos[(k + 1) % n][0] - pos[k][0])) for k in range(n - 1)]
        _, hist = drive(box, path)
        early = hist[40][1]
        self.assertTrue(early and not any(it["closed"] for it in early), "one side seen: an open outline, not a ring")
        final = hist[-1][1]
        check_schema(self, final)
        self.assertEqual(len(final), 1)
        self.assertTrue(final[0]["closed"], "all four sides were seen: a ring")
        self.assertEqual(len(final[0]["pts"]), 4)
        P = world(final, path[-1])[0]
        self.assertAlmostEqual(abs(ring_area(P)), 140.0, delta=25.0)

    def test_reset(self):
        sm, hist = drive(WALL, straight(50))
        old = hist[-1][1]
        self.assertTrue(old)
        sm.reset()
        self.assertEqual(sm.structures(), [])
        self.assertFalse(sm.suppresses(_Det("structure", 10.0, 7.7)))
        sm2, hist2 = drive(WALL, straight(50), sm=sm)
        new = hist2[-1][1]
        self.assertTrue(new)
        self.assertNotEqual(old[0]["id"], new[0]["id"], "ids are not reused after a reset")

    def test_cold_start_shows_nothing_for_about_a_second_then_the_wall(self):
        _, hist = drive(WALL, straight(40))
        first = next(k for k, items, _ in hist if items)
        self.assertGreaterEqual(first, 5, "a few frames of evidence are needed (not one frame: no flashing boxes)")
        self.assertLessEqual(first, 20, "and it must not take more than about 2 s")

    def test_determinism(self):
        a = drive(WALL, straight(40))[1]
        b = drive(WALL, straight(40))[1]
        self.assertEqual(json.dumps([h[1] for h in a]), json.dumps([h[1] for h in b]))

    def test_schema_bounds_with_many_buildings(self):
        # many small separate buildings in a grid: at most 64 structures come out, nearest first, every message valid
        boxes = [(x, y, 0.0, 6.0, 1.0, 8.0) for x in range(-30, 40, 14) for y in range(-36, 40, 9) if abs(y) > 3]
        sm, hist = drive(boxes, straight(40), n=12000, dets_on=False)
        for k, items, _ in hist:
            check_schema(self, items)
        d = [dist_to_polys(np.zeros(2), [np.array(it["pts"])]) for it in hist[-1][1]]
        self.assertTrue(all(b >= a - 0.05 for a, b in zip(d, d[1:])), "nearest first")

    def test_caps_of_64_structures_and_64_vertices(self):
        sm = st.StructureMap()
        rng = np.random.default_rng(3)
        for i in range(100):      # 100 outlines, the first with 300 wiggly vertices
            n = 300 if i == 0 else 2
            x0, y0 = rng.uniform(-30, 30), rng.uniform(-30, 30)
            xs = x0 + np.arange(n) * 0.1
            w = np.stack([xs, y0 + (0.3 * np.sin(np.arange(n) * 0.9) if n > 2 else np.zeros(n))], 1)
            sm.chains.append({"w": w, "closed": False, "h": 8.0, "id": i, "seen": 5, "miss": 0})
        items = sm.structures()
        check_schema(self, items)
        self.assertEqual(len(items), 64)
        d = [dist_to_polys(np.zeros(2), [np.array(it["pts"])]) for it in items]
        self.assertTrue(all(b >= a - 0.4 for a, b in zip(d, d[1:])), "nearest first")

    # ---- behaviour added in the polish round: staged fit, hysteresis, seams, vehicles, turns, ring ids
    def test_one_fit_is_spread_over_several_frames(self):
        sm = st.StructureMap()
        busy, started = [], 0
        was = False
        for k, pose in enumerate(straight(60)):
            xyz = mid360_frame([to_ego(b, pose) for b in WALL], MOUNT, n=9000, seed=k)
            p = core.process_cloud(xyz, MOUNT, max_points=100000, voxel=0.0)
            sm.update(p, 0.0 if k == 0 else 0.3, 0.0, 0.0, 0.1, lo.detect(p, LCFG))
            now = sm._job is not None
            started += int(now and not was)
            was = now
            busy.append(now)
        self.assertGreaterEqual(started, 5, "fits run repeatedly")
        runs, cur = [], 0
        for b in busy + [False]:
            if b:
                cur += 1
            elif cur:
                runs.append(cur)
                cur = 0
        self.assertGreaterEqual(min(runs[:-1] or runs), 3, f"a fit takes at least 3 frames (stages {runs}), it is not done in one frame")
        self.assertTrue(sm.structures(), "and the wall is found")

    def test_a_wall_with_a_door_gap_is_one_outline(self):
        gap = [(0.0, 8.0, 0.0, 20.0, 0.6, 9.0), (20.6, 8.0, 0.0, 20.0, 0.6, 9.0)]       # x -10 .. 10 and 10.6 .. 30.6: a 0.6 m gap
        path = straight(100)
        _, hist = drive(gap, path)
        for k, items, _ in hist[45:]:
            check_schema(self, items)
            self.assertEqual(len(items), 1, f"frame {k}: a small gap does not split the facade")
        P = np.array(hist[-1][1][0]["pts"])
        self.assertLess(float(np.abs(P[:, 1] - hist[-1][1][0]["pts"][0][1]).max()), 0.35, "and it stays one straight line")

    def test_a_tall_thing_flush_against_a_wall_does_not_bend_the_outline_until_it_stays(self):
        # A 12 m long, 4 m tall box 2.5 m deep, flush against the facade. The detector calls it 'structure' (its front is a tall wall-like
        # line; also tried with the detector off). For 20 s it must not move the outline by 0.5 m or more; a thing that stays longer than that
        # is drawn (it may be a building: known limit).
        bus = WALL + [(8, 6.45, 0, 12, 2.5, 4.0)]
        path = straight(80, v=1.2)
        path += [path[-1]] * 200
        for dets_on in (False, True):
            sm, hist = drive(bus, path, n=5000, dets_on=dets_on)

            def bend(k):
                return max([float(np.abs(sample(P, 0.5)[:, 1] - WALL_Y).max()) for P in world(hist[k][1], path[k])] or [0.0])
            for k in range(0, 190):
                self.assertLess(bend(k), 0.5, f"dets_on={dets_on} frame {k}: the outline stays on the facade")
            self.assertGreater(bend(len(path) - 1), 2.0, f"dets_on={dets_on}: after about 20 s of staying it is part of the outline")

    def test_after_a_fast_turn_no_stale_rotated_picture_is_left(self):
        walls = [(10.0, 8.0, 0.0, 60.0, 0.6, 9.0), (10.0, -8.0, 0.0, 60.0, 0.6, 9.0)]
        truth = [np.array([[-20.0, 7.7], [40.0, 7.7]]), np.array([[-20.0, -7.7], [40.0, -7.7]])]
        x = y = th = 0.0
        path = []
        for k in range(100):
            path.append((x, y, th))
            x += 0.3 * math.cos(th)
            y += 0.3 * math.sin(th)
            if 40 <= k < 44:
                th += 0.25                       # 2.5 rad/s for 0.4 s: a fast turn of 1 rad
        sm, hist = drive(walls, path, glitch={42: (0.0, 0.0, 0.06)})       # a timing error of the odometry in the middle of the turn
        for k, items, _ in hist[:40]:
            self.assertTrue(items or k < 15)
        shown = 0
        for k, items, _ in hist[50:95]:
            check_schema(self, items)
            shown += len(items)
            for P in world(items, path[k]):
                for q in sample(P, 1.0):
                    self.assertLess(dist_to_polys(q, truth), 0.5, f"frame {k}: an outline point is off the true walls")
        self.assertGreater(shown, 20, "the walls are rebuilt after the turn")

    def test_a_ring_keeps_the_id_the_open_outline_had(self):
        cx, cy, R, n = 30.0, 0.0, 16.0, 240
        pos = [(cx + R * math.cos(2 * math.pi * k / n * 1.3 - math.pi), cy + R * math.sin(2 * math.pi * k / n * 1.3 - math.pi)) for k in range(n)]
        path = [(pos[k][0], pos[k][1], math.atan2(pos[(k + 1) % n][1] - pos[k][1], pos[(k + 1) % n][0] - pos[k][0])) for k in range(n - 1)]
        _, hist = drive([(cx, cy, 0.3, 14, 10, 12)], path)
        first_ring = next(k for k, items, _ in hist if any(it["closed"] for it in items))
        before = hist[first_ring - 1][1]
        self.assertEqual(len(before), 1)
        self.assertFalse(before[0]["closed"])
        self.assertEqual(hist[first_ring][1][0]["id"], before[0]["id"], "closing the chain does not change its id")
        self.assertEqual(hist[-1][1][0]["id"], before[0]["id"])


class SeenFromInside(unittest.TestCase):
    """A ring means 'a footprint seen from outside'. Walls round the car (a courtyard, a car park) stay open polylines."""

    @staticmethod
    def square(vis, car=(40.0, 0.0), trail=()):
        """Four tracked segments round a 12 x 12 m square, counter-clockwise; vis = what each was seen from ([left, right] of p0 -> p1: the left is the
        inside of a counter-clockwise ring)."""
        sm = st.StructureMap()
        pts = [(0, 0), (12, 0), (12, 12), (0, 12)]
        sm.segs = []
        for i in range(4):
            a, b = np.array(pts[i], float), np.array(pts[(i + 1) % 4], float)
            S = Tracking.seg(i, a, b)
            S["vis"] = list(vis)
            sm.segs.append(S)
        sm.pose = [car[0], car[1], 0.0]
        sm._trail = [(0.0, x, y) for x, y in trail]
        sm._build()
        return sm

    def test_a_ring_of_walls_seen_from_outside_is_closed(self):
        sm = self.square([False, True])
        self.assertEqual([c["closed"] for c in sm.chains], [True])

    def test_a_ring_of_walls_seen_from_inside_is_an_open_polyline(self):
        sm = self.square([True, False])
        self.assertEqual([c["closed"] for c in sm.chains], [False], "the faces look inwards: this is a courtyard")
        self.assertEqual(len(sm.chains), 1, "still one outline for the four walls")
        self.assertGreater(_len_of(sm.chains[0]["w"]), 30.0)

    def test_walls_with_no_known_side_or_seen_from_both_sides_are_not_closed(self):
        for vis in ([False, False], [True, True]):
            sm = self.square(vis)
            self.assertEqual([c["closed"] for c in sm.chains], [False], vis)

    def test_a_ring_the_car_has_been_inside_of_is_not_closed(self):
        sm = self.square([False, True], car=(40.0, 0.0), trail=[(40.0, 0.0), (30.0, 0.0), (6.0, 6.0), (20.0, -9.0)])
        self.assertEqual([c["closed"] for c in sm.chains], [False], "the track went through the footprint")
        sm = self.square([False, True], car=(6.0, 6.0))
        self.assertEqual([c["closed"] for c in sm.chains], [False], "the car is in it now")

    def test_a_courtyard_driven_round_inside_is_never_published_as_a_ring(self):
        S = 15.0
        walls = [(0, -S - 0.3, 0, 2 * S + 1.2, 0.6, 7.0), (0, S + 0.3, 0, 2 * S + 1.2, 0.6, 7.0),
                 (-S - 0.3, 0, 0, 0.6, 2 * S, 7.0), (S + 0.3, 0, 0, 0.6, 2 * S, 7.0)]
        R, v = 7.0, 2.0
        path = [(R * math.cos(v * 0.1 * k / R), R * math.sin(v * 0.1 * k / R), v * 0.1 * k / R + math.pi / 2) for k in range(int(1.3 * 2 * math.pi * R / (v * 0.1)))]
        _, hist = drive(walls, path, dets_on=False, n=6000)
        shown = 0
        for k, items, _ in hist:
            check_schema(self, items)
            self.assertFalse(any(it["closed"] for it in items), f"frame {k}: a roof over the car")
            shown += bool(items)
        self.assertGreater(shown, len(hist) // 2, "the inner walls are drawn (as open polylines)")


def _len_of(P):
    return float(np.hypot(*np.diff(np.asarray(P, float), axis=0).T).sum())


class WindowAndLimits(unittest.TestCase):
    """Long walls and fast cars, the evidence range and the grid, the height setting, the cost of a frame."""

    def drive_wall(self, speed, frames, seed=2, **kw):
        sm, rng, X, out = st.StructureMap(), np.random.default_rng(seed), -60.0, []
        for k in range(frames):
            sm.update(wall_frame(X, rng, **kw), speed * 0.1 if k else 0.0, 0.0, 0.0, 0.1, [])
            X += speed * 0.1
            out.append((X, sm.structures()))
        return sm, out

    def test_a_long_wall_passed_at_25_ms_keeps_one_outline_inside_the_window(self):
        R = st.StructCfg().window * st.StructCfg().max_range
        sm, out = self.drive_wall(25.0, 600)         # 60 s, 1500 m of wall
        for k, (X, items) in enumerate(out):
            for it in items:
                for x, y in it["pts"]:
                    self.assertLessEqual(math.hypot(x, y), R + 0.02, f"frame {k}: vertex ({x}, {y}) is outside the window")
            if k >= 40:
                self.assertEqual(len(items), 1, f"frame {k}: one wall, one structure")
        self.assertLess(len(sm.segs), 6)

    def test_a_500_m_wall_passed_at_25_ms_never_leaves_the_window(self):
        R = st.StructCfg().window * st.StructCfg().max_range
        _, out = self.drive_wall(25.0, 400, x_lo=-100.0, x_hi=500.0)
        shown = 0
        for k, (X, items) in enumerate(out):
            shown += bool(items)
            for it in items:
                self.assertTrue(all(math.hypot(x, y) <= R + 0.02 for x, y in it["pts"]), f"frame {k}")
        self.assertGreater(shown, 150)

    def test_a_wall_that_passes_close_with_both_ends_far_away_is_kept(self):
        sm = st.StructureMap()
        sm.chains.append({"id": 3, "w": np.array([[-3000.0, 8.0], [3000.0, 8.0]]), "closed": False, "h": 7.0})
        sm.chains.append({"id": 4, "w": np.array([[-3000.0, 500.0], [3000.0, 500.0]]), "closed": False, "h": 7.0})      # too far: not shown
        items = sm.structures()
        check_schema(self, items)
        self.assertEqual([it["id"] for it in items], [3])
        R = sm.cfg.window * sm.cfg.max_range
        P = np.array(items[0]["pts"])
        self.assertEqual(len(P), 2)
        self.assertAlmostEqual(float(np.hypot(*P[0])), R, delta=0.05)
        self.assertAlmostEqual(float(np.hypot(*P[1])), R, delta=0.05)
        self.assertTrue(np.allclose(P[:, 1], 8.0))

    def test_a_ring_larger_than_the_window_is_cut_to_an_open_line(self):
        sm = st.StructureMap()
        sm.chains.append({"id": 1, "w": np.array([[-90.0, -90.0], [90.0, -90.0], [90.0, 90.0], [-90.0, 90.0]]), "closed": True, "h": 9.0})
        sm.chains.append({"id": 2, "w": np.array([[10.0, -5.0], [20.0, -5.0], [20.0, 5.0], [10.0, 5.0]]), "closed": True, "h": 9.0})
        items = {it["id"]: it for it in sm.structures()}
        self.assertEqual(sorted(items), [2], "a ring 180 m wide has no part within 60 m of the car")
        self.assertTrue(items[2]["closed"], "a ring inside the window is not touched")

    def test_tracked_segments_beyond_the_window_are_cut_and_the_number_is_capped(self):
        sm = st.StructureMap()
        sm.segs = [Tracking.seg(i, (-3000.0 + i, 8 + 4 * i), (3000.0, 8 + 4 * i)) for i in range(3)] + [Tracking.seg(9, (-3000.0, 500.0), (3000.0, 500.0))]
        sm._trim()
        R = sm.cfg.window * sm.cfg.max_range
        self.assertEqual(sorted(s["sid"] for s in sm.segs), [0, 1, 2], "three long lines pass within 60 m (cut to a chord), the one at 500 m is gone")
        for s in sm.segs:
            self.assertLessEqual(float(np.hypot(*s["p0"])), R + 1e-6)
            self.assertLessEqual(float(np.hypot(*s["p1"])), R + 1e-6)
        sm = st.StructureMap()
        sm.segs = [Tracking.seg(i, (-4.0, 0.3 * i), (4.0, 0.3 * i)) for i in range(150)]
        sm._trim()
        self.assertEqual(len(sm.segs), sm.cfg.max_segs, "at the cap the farthest go")
        self.assertEqual(max(s["sid"] for s in sm.segs), sm.cfg.max_segs - 1)

    def test_evidence_at_the_edge_of_max_range_is_seen_at_every_recentring_phase(self):
        for max_range, d in ((40.0, 39.0), (60.0, 58.0)):
            cfg = st.StructCfg(max_range=max_range)
            sm = st.StructureMap(cfg)
            rng = np.random.default_rng(5)
            wall = np.c_[np.full(2500, d), rng.uniform(-6, 6, 2500), rng.uniform(0, 6, 2500)]
            ground = np.c_[rng.uniform(-30, d - 3, 2000), rng.uniform(-30, 30, 2000), rng.normal(0, 0.03, 2000)]
            p = np.vstack([wall, ground])
            p = p[np.hypot(p[:, 0], p[:, 1]) < max_range - 0.5]
            self.assertGreater(float(np.hypot(wall[:, 0], wall[:, 1]).min()), 0)
            moves, bad = 0, []
            for k in range(160):               # 1 m per frame: the wall is d ahead all the time; the grid is re-centred several times
                i0 = sm.i0
                sm.update(p, 1.0 if k else 0.0, 0.0, 0.0, 0.1, [])
                moves += int(sm.i0 != i0)
                X = sm.pose[0] + d
                ci, cj = int(math.floor(X / cfg.cell)) - sm.i0, int(math.floor(0.0 / cfg.cell)) - sm.j0
                n = sm._n
                have = 0.0
                if 0 <= ci < n and 0 <= cj < n:
                    have = float(sm.A[1:4, max(ci - 1, 0):ci + 2, max(cj - 1, 0):cj + 2].sum())
                if have <= 0.0:
                    bad.append(k)
            self.assertGreaterEqual(moves, 3, "the test drives through several re-centrings")
            self.assertEqual(bad, [], f"max_range {max_range}: the wall {d} m ahead was lost at frames {bad[:10]}")

    def test_the_local_ground_of_places_beyond_64_m_is_not_shared(self):
        cfg = st.StructCfg(max_range=80.0)
        sm = st.StructureMap(cfg)
        rng = np.random.default_rng(1)
        near = np.c_[rng.uniform(65.0, 66.0, 300), rng.uniform(-1, 1, 300), np.full(300, -0.25)]      # ground 0.25 m low at 65 m
        far = np.c_[rng.uniform(77.0, 78.0, 300), rng.uniform(-1, 1, 300), np.full(300, 0.25)]         # ground 0.25 m high at 77 m ...
        post = np.c_[np.full(200, 77.5), rng.uniform(-1, 1, 200), rng.uniform(0.4, 0.98, 200)]         # ... with a post 0.73 m tall on it
        fill = np.c_[rng.uniform(-20, 20, 500), rng.uniform(-20, 20, 500), rng.normal(0, 0.02, 500)]
        sm.update(np.vstack([near, far, post, fill]), 0.0, 0.0, 0.0, 0.1, [])
        self.assertEqual(float(sm.A[0:4].sum()), 0.0, "nothing is 1 m above its own ground: no wall evidence")

    def test_min_height_sets_the_height_a_wall_must_have(self):
        def count(height, min_top):
            cfg = st.StructCfg(min_top=min_top)
            sm, rng = st.StructureMap(cfg), np.random.default_rng(3)
            for k in range(70):
                sm.update(wall_frame(0.3 * k, rng, height=height, r_max=36.0), 0.3 if k else 0.0, 0.0, 0.0, 0.1, [])
            return [it["h"] for it in sm.structures()]
        self.assertEqual(count(2.9, 3.4), [], "a 2.9 m wall is lower than the default 3.4 m")
        low = count(2.9, 2.0)
        self.assertEqual(len(low), 1, "...but counts when structures.min_height is 2")
        self.assertAlmostEqual(low[0], 2.9, delta=0.4)
        self.assertEqual(len(count(5.2, 3.4)), 1)
        self.assertEqual(len(count(5.2, 5.0)), 1)
        self.assertEqual(count(5.2, 5.5), [], "a 5.2 m wall is lower than 5.5 m")
        self.assertEqual(count(2.9, 3.0), [], "just above the wall's height: not a wall")

    def test_the_worst_frame_in_a_built_up_scene_is_not_a_whole_fit(self):
        # 25 x 25 small blocks (5 x 5 m, 2 m streets): about 100 tracked segments. The tracker, the fuse, the held-back test and the chain build used
        # to run in one frame (100 - 300 ms measured on a desktop PC); they are stages now (about 6 - 17 ms measured, the same frames, one machine).
        # The bound is far above that, so a slow CI machine passes, and far below the old spike, so a stage that grows with the square of the
        # segments again fails. The 3rd largest of the per-frame minimum of two runs: one scheduling hiccup does not decide.
        rng = np.random.default_rng(7)
        blocks = [(i * 7, j * 7, 5, 5, 8.0) for i in range(-12, 13) for j in range(-12, 13)]
        frames = []
        X, Y = -80.0, -3.5
        for k in range(130):
            pts = []
            for cx, cy, sx, sy, h in blocks:
                if math.hypot(cx - X, cy - Y) > 50:
                    continue
                x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
                if Y < y0:
                    pts.append(np.c_[rng.uniform(x0, x1, 30), np.full(30, y0), rng.uniform(0, h, 30)])
                if Y > y1:
                    pts.append(np.c_[rng.uniform(x0, x1, 30), np.full(30, y1), rng.uniform(0, h, 30)])
                if X < x0:
                    pts.append(np.c_[np.full(30, x0), rng.uniform(y0, y1, 30), rng.uniform(0, h, 30)])
                if X > x1:
                    pts.append(np.c_[np.full(30, x1), rng.uniform(y0, y1, 30), rng.uniform(0, h, 30)])
            g = np.c_[X + rng.uniform(-38, 38, 3000), Y + rng.uniform(-38, 38, 3000), rng.normal(0, 0.03, 3000)]
            ok = np.ones(len(g), bool)
            for cx, cy, sx, sy, h in blocks:
                ok &= ~((abs(g[:, 0] - cx) < sx / 2 + 0.3) & (abs(g[:, 1] - cy) < sy / 2 + 0.3))
            w = np.vstack(pts + [g[ok]])
            q = np.c_[w[:, 0] - X, w[:, 1] - Y, w[:, 2]]
            frames.append(q[np.hypot(q[:, 0], q[:, 1]) < 38])
            X += 0.3
        runs = []
        for _ in range(2):
            sm, ms = st.StructureMap(), []
            for k, p in enumerate(frames):
                t0 = time.perf_counter()
                sm.update(p, 0.3 if k else 0.0, 0.0, 0.0, 0.1, [])
                items = sm.structures()
                ms.append((time.perf_counter() - t0) * 1e3)
            runs.append(ms)
        self.assertGreaterEqual(len(sm.segs), 60, "the scene must be dense, else this test shows nothing")
        self.assertLessEqual(len(sm.segs), sm.cfg.max_segs)
        check_schema(self, items)
        ms = np.sort(np.min(np.array(runs), axis=0))
        self.assertLess(float(ms[-3]), 80.0, f"3rd worst frame {ms[-3]:.0f} ms, median {np.median(ms):.1f} ms")


class Tracking(unittest.TestCase):
    """The segment tracker on its own (no scene): hysteresis of the ends and the line, fusing of pieces of one wall."""

    @staticmethod
    def seg(sid, a, b, seen=3):
        a, b = np.array(a, float), np.array(b, float)
        return {"sid": sid, "p0": a.copy(), "p1": b.copy(), "h": 6.0, "w": 40.0, "born": 0.0, "seen": seen, "miss": 0, "shr": [0, 0]}

    @staticmethod
    def fit(a, b):
        return {"p0": np.array(a, float), "p1": np.array(b, float), "h": 6.0, "w": 40.0}

    def test_an_end_grows_at_once_and_shrinks_only_after_two_short_fits(self):
        sm = st.StructureMap()
        S = self.seg(1, (0, 0), (10, 0))
        sm._update_seg(S, self.fit((0, 0), (12, 0)))
        self.assertAlmostEqual(S["p1"][0], 12.0, places=6, msg="grows at once")
        sm._update_seg(S, self.fit((0, 0), (10.5, 0)))
        self.assertAlmostEqual(S["p1"][0], 12.0, places=6, msg="one short fit: nothing")
        sm._update_seg(S, self.fit((0, 0), (10.5, 0)))
        self.assertAlmostEqual(S["p1"][0], 10.5, places=6, msg="two short fits in a row: it shrinks")
        sm._update_seg(S, self.fit((0, 0), (10.5 - 0.3, 0)))          # inside the dead band (shrink_db)
        sm._update_seg(S, self.fit((0, 0), (10.5 - 0.3, 0)))
        self.assertAlmostEqual(S["p1"][0], 10.5, places=6, msg="a small shortfall is ignored")

    def test_a_shrink_goes_by_steps_and_a_grow_in_between_resets_it(self):
        sm = st.StructureMap()
        S = self.seg(1, (0, 0), (20, 0))
        for _ in range(2):
            sm._update_seg(S, self.fit((0, 0), (10, 0)))
        self.assertAlmostEqual(S["p1"][0], 20.0 - sm.cfg.shrink_step, places=6, msg="at most shrink_step per fit")
        S = self.seg(1, (0, 0), (20, 0))
        sm._update_seg(S, self.fit((0, 0), (10, 0)))
        sm._update_seg(S, self.fit((0, 0), (21, 0)))               # grows: the count of short fits starts again
        sm._update_seg(S, self.fit((0, 0), (10, 0)))
        self.assertAlmostEqual(S["p1"][0], 21.0, places=6)

    def test_the_line_is_kept_inside_the_hold_and_pulled_outside_it(self):
        sm = st.StructureMap()
        S = self.seg(1, (0, 0), (10, 0))
        sm._update_seg(S, self.fit((0, 0.06), (10, 0.06)))
        self.assertEqual(float(S["p0"][1]), 0.0, "a 6 cm wobble does not move the line")
        sm._update_seg(S, self.fit((0, 0.30), (10, 0.30)))
        self.assertAlmostEqual(float(S["p0"][1]), sm.cfg.line_gain * 0.30, places=6, msg="a clear move pulls it part of the way")

    def test_pieces_of_one_wall_are_fused_and_the_older_id_stays(self):
        sm = st.StructureMap()
        sm.segs = [self.seg(2, (0, 0), (8, 0)), self.seg(5, (8.2, 0.05), (20, 0.05)), self.seg(7, (30, 0), (40, 0))]
        sm._fuse()
        self.assertEqual(sorted(s["sid"] for s in sm.segs), [2, 7], "touching collinear pieces become one; a piece 10 m away does not")
        a = next(s for s in sm.segs if s["sid"] == 2)
        self.assertAlmostEqual(float(a["p0"][0]), 0.0, delta=0.05)
        self.assertAlmostEqual(float(a["p1"][0]), 20.0, delta=0.05)
        sm.segs = [self.seg(1, (0, 0), (20, 0)), self.seg(3, (2, 0.3), (18, 0.3))]
        sm._fuse()
        self.assertEqual(len(sm.segs), 1, "a parallel, overlapping duplicate 0.3 m off is the same wall")
        sm.segs = [self.seg(1, (0, 0), (20, 0)), self.seg(3, (2, 3.0), (18, 3.0))]
        sm._fuse()
        self.assertEqual(len(sm.segs), 2, "a parallel line 3 m off is not")


class Helpers(unittest.TestCase):
    def test_suppresses_only_what_is_on_an_outline(self):
        sm, hist = drive(WALL, straight(50), dets_on=False)
        ex = 10.0 - 3.0 * 0.1 * 49                       # the wall's centre x in the ego frame
        self.assertTrue(sm.structures())
        for cls in ("structure", "wall", "unknown", "pole", "tree"):
            self.assertTrue(sm.suppresses(_Det(cls, ex, WALL_Y)), cls)
        self.assertFalse(sm.suppresses(_Det("structure", ex, WALL_Y - 4.0)), "a box 4 m in front of the wall is something else")
        for cls in ("pedestrian", "bicycle", "cone"):
            self.assertFalse(sm.suppresses(_Det(cls, ex, WALL_Y)), cls)
        self.assertFalse(sm.suppresses(_Det("car", ex, WALL_Y - 1.5)), "a car 1.5 m off the facade stays")
        self.assertTrue(sm.suppresses(_Det("car", ex, WALL_Y - 0.2)), "a 'car' centred on the facade is a mislabelled piece of the wall")
        self.assertFalse(st.StructureMap().suppresses(_Det("structure", 0, 0)), "an empty map suppresses nothing")

    def test_suppresses_never_raises(self):
        sm, _ = drive(WALL, straight(40), dets_on=False)

        class Bad:
            cls = "structure"
            x = y = float("nan")
            l = w = 1.0
            axis = None
        self.assertIn(sm.suppresses(Bad()), (True, False))
        self.assertFalse(sm.suppresses(object()))

    def test_outline_distance_is_the_distance_to_the_nearest_published_outline(self):
        self.assertIsNone(st.StructureMap().outline_distance(10.0, 0.0), "no outline: None")
        sm, hist = drive(WALL, straight(50))
        self.assertTrue(hist[-1][1])
        # the wall's facade is at world y = 7.7 and the car drives along y = 0: the distance of a point of the ego frame is that to the facade
        for x, y, expect in ((8.0, 6.7, 1.0), (8.0, 4.7, 3.0), (6.0, 0.0, 7.7)):
            self.assertAlmostEqual(sm.outline_distance(x, y), expect, delta=0.5, msg=(x, y))
        self.assertLess(sm.outline_distance(8.0, 7.2), 0.8)
        sm.reset()
        self.assertIsNone(sm.outline_distance(8.0, 6.7), "after a reset there is none")

    def test_advance_moves_outlines_with_the_car(self):
        it = [{"id": 3, "h": 6.0, "closed": False, "pts": [[10.0, 5.0], [20.0, 5.0]]}]
        a = st.advance(it, 2.0, 0.0)
        self.assertEqual(a[0]["pts"], [[8.0, 5.0], [18.0, 5.0]])
        self.assertEqual(it[0]["pts"], [[10.0, 5.0], [20.0, 5.0]], "the input is not changed")
        b = st.advance([{"id": 3, "h": 6.0, "closed": False, "pts": [[10.0, 0.0], [20.0, 0.0]]}], 0.0, math.pi / 2)
        self.assertAlmostEqual(b[0]["pts"][0][0], 0.0, places=2)      # the car turned left by 90 deg: a point ahead is now on the right
        self.assertAlmostEqual(b[0]["pts"][0][1], -10.0, places=2)
        check_schema(self, b)
        self.assertEqual(st.advance([], 1.0, 0.1), [])


class TallColumns(unittest.TestCase):
    """wall_distance(): the tall columns of the last fit, for the grey gate (is a small box beside a wall?)."""

    def test_a_fit_gives_the_tall_columns_and_a_forgotten_map_knows_none(self):
        post = (35.0, -3.5, 0.0, 0.5, 0.5, 4.0)          # 11 m ahead of the car at the end, 11 m from the end of the wall
        sm, _ = drive(WALL + [post], straight(80))
        X, Y, th = sm.pose
        px, py = post[0] - X, post[1] - Y                 # ego frame (heading +x)
        self.assertLess(sm.wall_distance(0.0, 7.7), 0.3)                       # the facade
        self.assertIsNone(sm.wall_distance(0.0, -3.0))                         # open ground
        self.assertLess(sm.wall_distance(px, py), 0.5, "the post's own returns are a tall column (the grey gate leaves slender posts out of its wall rule for that)")
        self.assertIsNone(sm.wall_distance(px - 8.0, py), "8 m before the post: nothing within 6 m")
        sm._forget()
        self.assertIsNone(sm.wall_distance(0.0, 7.7))
        self.assertIsNone(sm._tall)

    def test_the_columns_are_in_the_turned_ego_frame_too(self):
        x = y = th = 0.0
        path = []
        for k in range(80):                                 # 4 s straight, then a gentle left turn of 0.78 rad: the map's own heading is no longer 0
            path.append((x, y, th))
            x, y = x + 0.3 * math.cos(th), y + 0.3 * math.sin(th)
            if k >= 40:
                th += 0.02
        sm, _ = drive(WALL, path)
        X, Y, TH = path[-1]
        self.assertGreater(sm.pose[2], 0.7)
        c, s = math.cos(TH), math.sin(TH)
        for wx0 in (15.0, 22.0, 28.0):                      # points of the facade (world y = 7.7) in the ego frame
            ex, ey = c * (wx0 - X) + s * (7.7 - Y), -s * (wx0 - X) + c * (7.7 - Y)
            self.assertLess(sm.wall_distance(ex, ey), 0.3, wx0)
        self.assertIsNone(sm.wall_distance(-3.0, -7.8))     # the mirrored place is open ground


if __name__ == "__main__":
    unittest.main()
