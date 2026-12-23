"""ground_surface: synthetic scenes only (no recording is needed or used).

World model used below: flat ground at z = 0; ASPHALT returns have a low reflectivity (1..4), GRASS returns a high one (40..120);
the ego frame is x forward, y left. Points are sampled uniformly over the ground in the ego frame and the material is looked up
from the world position, so a moving ego sees the same patches shifted."""
import json
import math
import os
import sys
import time
import unittest
import warnings

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import ground_surface as gs  # noqa: E402

GRASS_BOX = (8.0, 16.0, -4.0, 4.0)   # world x0, x1, y0, y1 of a grass patch in an asphalt world


def in_box(x, y, box):
    return (x >= box[0]) & (x <= box[1]) & (y >= box[2]) & (y <= box[3])


def frame(rng, pose=(0.0, 0.0, 0.0), n=14000, grass=(GRASS_BOX,), extent=(-20.0, 25.0, -14.0, 14.0), boxes=(), floor_hole=()):
    """One 100 ms cloud in the ego frame at world pose (x, y, yaw): (points (n, 3), intensity (n,)). `boxes`: list of
    (cx, cy, l, w, h) standing obstacles in the WORLD frame (their sides and top are sampled, the ground under them is not)."""
    ex, ey, ea = pose
    x = rng.uniform(extent[0], extent[1], n)
    y = rng.uniform(extent[2], extent[3], n)
    c, s = math.cos(ea), math.sin(ea)
    wx, wy = ex + c * x - s * y, ey + s * x + c * y
    is_grass = np.zeros(n, bool)
    for g in grass:
        is_grass |= in_box(wx, wy, g)
    keep = np.ones(n, bool)
    for cx, cy, l, w, h in boxes:
        keep &= ~((np.abs(wx - cx) < l / 2) & (np.abs(wy - cy) < w / 2))
    inten = np.where(is_grass, rng.uniform(40, 120, n), rng.uniform(1, 4, n))
    z = rng.normal(0, 0.01, n)
    x, y, z, inten = x[keep], y[keep], z[keep], inten[keep]
    pts = [np.c_[x, y, z]]
    ints = [inten]
    for cx, cy, l, w, h in boxes:  # four walls and a lid, sampled densely
        m = 1500
        u, v, k = rng.uniform(-0.5, 0.5, m), rng.uniform(-0.5, 0.5, m), rng.integers(0, 5, m)
        bx = np.where(k == 0, 0.5, np.where(k == 1, -0.5, u))
        by = np.where(k == 2, 0.5, np.where(k == 3, -0.5, v))
        bz = np.where(k == 4, 1.0, rng.uniform(0, 1, m))
        wxx, wyy = cx + bx * l, cy + by * w
        # world -> ego
        dx, dy = wxx - ex, wyy - ey
        pts.append(np.c_[c * dx + s * dy, -s * dx + c * dy, bz * h])
        ints.append(rng.uniform(1, 4, m))  # a dark box: its wall base must not brighten the asphalt cells around it
    return np.vstack(pts), np.concatenate(ints)


def at(g, x, y):
    """grid value at ego-frame position (x, y)"""
    ix = int(math.floor((x - g["x0"]) / g["cell"]))
    iy = int(math.floor((y - g["y0"]) / g["cell"]))
    return {k: g[k][ix, iy] for k in ("code", "obstacle", "lowscore")}


def centres(g):
    return gs.cell_centres(gs.SurfaceCfg(x0=g["x0"], y0=g["y0"], nx=g["nx"], ny=g["ny"], cell=g["cell"]))


class IntensityRequired(unittest.TestCase):
    def test_without_intensity_every_surface_code_is_unknown(self):
        pts, inten = frame(np.random.default_rng(0))
        for kw in ({}, {"intensity": None}, {"intensity": np.zeros(len(pts))}, {"intensity": np.full(len(pts), np.nan)}):
            g = gs.classify_ground(pts, **kw)
            self.assertEqual(int(g["code"].max()), 0, kw.keys())
            self.assertEqual(int(g["lowscore"].max()), 0)
            self.assertEqual(float(g["score"].max()), 0.0)
        sm = gs.SurfaceMap()
        for _ in range(5):
            g = sm.update(pts, 0.5, 0.0, 0.0, None)
        self.assertEqual(int(g["code"].max()), 0)
        self.assertEqual(int(sm.update(pts, 0, 0, 0, np.zeros(len(pts)))["code"].max()), 0)
        self.assertGreater(int(gs.classify_ground(pts, intensity=inten)["code"].max()), 0)  # and it does classify with intensity

    def test_wrong_length_intensity_is_an_error_not_a_guess(self):
        pts, inten = frame(np.random.default_rng(0), n=500)
        with self.assertRaises(ValueError):
            gs.classify_ground(pts, intensity=inten[:-3])


class Classification(unittest.TestCase):
    def setUp(self):
        self.pts, self.inten = frame(np.random.default_rng(1))
        self.g = gs.classify_ground(self.pts, intensity=self.inten)
        self.gx, self.gy = centres(self.g)

    def test_grass_patch_is_grass_and_asphalt_is_paved_in_a_majority_sense(self):
        g, gx, gy = self.g, self.gx, self.gy
        inside = in_box(gx, gy, (GRASS_BOX[0] + 2, GRASS_BOX[1] - 2, GRASS_BOX[2] + 0.5, GRASS_BOX[3] - 0.5))  # the 7x7 window is 3.5 m wide
        near_patch = in_box(gx, gy, (GRASS_BOX[0] - 5, GRASS_BOX[1] + 5, GRASS_BOX[2] - 5, GRASS_BOX[3] + 5))
        far_asphalt = (np.hypot(gx, gy) < 16) & ~near_patch & (np.hypot(gx, gy) > 3)
        self.assertGreater(inside.sum(), 5)
        self.assertGreater((g["code"][inside] == gs.GRASS).mean(), 0.8)
        known = far_asphalt & (g["code"] > 0)
        self.assertGreater(known.sum(), 300)
        self.assertGreater((g["code"][known] == gs.PAVED).mean(), 0.95)
        self.assertLessEqual(int(g["code"].max()), 2)  # 0 unknown, 1 paved, 2 grass: nothing else is ever a code

    def test_score_and_p_grass_are_probabilities(self):
        g = self.g
        self.assertTrue(np.isfinite(g["score"]).all() and np.isfinite(g["p_grass"]).all())
        self.assertTrue(((g["score"] >= 0.5) | (g["code"] == 0)).all() and (g["score"] <= 1).all())

    def test_lowscore_is_set_far_away_and_not_everywhere_near(self):
        g, gx, gy = self.g, self.gx, self.gy
        r = np.hypot(gx, gy)
        cls = g["code"] > 0
        far, near = cls & (r > 14.0), cls & (r < 12.0)
        self.assertGreater(far.sum(), 100)
        self.assertEqual(int(g["lowscore"][far].min()), 1)  # every classified cell beyond 14 m
        self.assertGreater(near.sum(), 100)
        self.assertLess(g["lowscore"][near].mean(), 0.2)    # a dense scene near the car is mostly confident
        self.assertEqual(int(g["lowscore"][~cls].max()), 0)  # an unknown cell is not 'uncertain', it is unknown

    def test_lowscore_for_thin_evidence_and_for_a_weak_score(self):
        pts, inten = frame(np.random.default_rng(2), n=260, extent=(2.0, 12.0, -6.0, 6.0), grass=())
        g = gs.classify_ground(pts, intensity=inten)
        cls = g["code"] > 0
        self.assertGreater(cls.sum(), 5, "the scene must be dense enough to classify some cells")
        thin = cls & (g["n7"] < 30)  # fewer than low_pts7 surface points in the window ...
        self.assertGreater(thin.sum(), 5)
        self.assertEqual(int(g["lowscore"][thin].min()), 1)  # ... so the cell is uncertain
        # a weak calibrated score: a half-bright window (share ~0.4 -> P(grass) 0.64, score 0.64 is fine, share 0.2 -> 0.31/0.69 fine);
        # use a cfg whose table has a coin-flip bin to hit the low_score rule on its own
        cfg = gs.SurfaceCfg(calib_p=(0.5,) * 12, low_pts7=0.0, far_range=100.0)
        pts, inten = frame(np.random.default_rng(3))
        g = gs.classify_ground(pts, cfg, inten)
        cls = g["code"] > 0
        self.assertGreater(cls.sum(), 100)
        self.assertEqual(int(g["lowscore"][cls].min()), 1)


class WeakestBin(unittest.TestCase):
    """The shipped table's weakest bin (bright share 0.3 to 0.4, P(grass) 0.4) has a score of exactly 0.6 = low_score: the clause
    'score <= low_score' must fire there (with '<' it could never fire)."""

    def test_min_shipped_score_is_exactly_low_score(self):
        cfg = gs.SurfaceCfg()
        self.assertAlmostEqual(min(max(p, 1 - p) for p in cfg.calib_p), cfg.low_score, places=12)

    def test_lowscore_mask_fires_at_the_weakest_bin(self):
        cfg = gs.SurfaceCfg()
        code = np.full((cfg.nx, cfg.ny), gs.PAVED, np.uint8)
        n7 = np.full((cfg.nx, cfg.ny), 500.0)                       # plenty of points
        near = np.hypot(*gs.cell_centres(cfg)) < cfg.far_range      # and near the car: only the score can raise the flag
        for score, flagged in ((0.6, 1), (max(0.4, 1 - 0.4), 1), (0.61, 0), (0.74, 0)):
            low = gs.lowscore_mask(code, np.full(code.shape, score), n7, cfg)
            self.assertEqual(int(low[near].min()), flagged, score)
            self.assertEqual(int(low[near].max()), flagged, score)

    def test_a_scene_in_the_weakest_bin_is_flagged_and_a_clear_scene_is_not(self):
        rng = np.random.default_rng(20)
        pts, _ = frame(rng, n=16000, grass=())
        r = np.hypot(pts[:, 0], pts[:, 1])
        bright = rng.random(len(pts)) < 0.35                        # about 35 % bright ground returns: share in 0.3..0.4 almost everywhere
        inten = np.where(bright, 300.0 / np.maximum(r, 1.0) + 100.0, 0.5 / np.maximum(r, 1.0))
        g = gs.classify_ground(pts, intensity=inten, return_cues=True)
        gx, gy = centres(g)
        near = (g["code"] > 0) & (np.hypot(gx, gy) < 12) & (g["n7"] >= 30)
        weak = near & (g["cues"]["qf7"] >= 0.3) & (g["cues"]["qf7"] < 0.4)
        self.assertGreater(weak.sum(), 100)
        self.assertAlmostEqual(float(g["score"][weak].max()), 0.6, places=5)
        self.assertEqual(int(g["lowscore"][weak].min()), 1)         # near, dense, and still flagged: the score alone did it
        pts, inten = frame(np.random.default_rng(21), grass=())     # all asphalt: share about 0, score 0.94
        g = gs.classify_ground(pts, intensity=inten)
        near = (g["code"] > 0) & (np.hypot(gx, gy) < 12) & (g["n7"] >= 30)
        self.assertGreater(near.sum(), 100)
        self.assertLess(g["lowscore"][near].mean(), 0.05)


class Obstacles(unittest.TestCase):
    BOX = (10.0, 3.0, 3.0, 2.0, 1.2)  # cx, cy, l, w, h standing on the ground

    def check(self, grass):
        pts, inten = frame(np.random.default_rng(4), grass=grass, boxes=[self.BOX])
        g = gs.classify_ground(pts, intensity=inten)
        gx, gy = centres(g)
        obst = g["obstacle"] == 1
        self.assertGreater(obst.sum(), 4)
        cx, cy, l, w, _ = self.BOX
        self.assertTrue((np.abs(gx[obst] - cx) < l / 2 + 1.6).all() and (np.abs(gy[obst] - cy) < w / 2 + 1.6).all(), "flags only near the box")
        self.assertEqual(int(g["obstacle"][np.hypot(gx - cx, gy - cy) > 6].max()), 0)
        self.assertLessEqual(int(g["code"].max()), 2)  # an obstacle cell keeps its surface class: no code 3
        return g, obst

    def test_obstacle_flag_does_not_overwrite_the_surface_class(self):
        g, obst = self.check(grass=())  # a box on asphalt
        self.assertGreater((g["code"][obst] == gs.PAVED).mean(), 0.8)
        self.assertEqual(int((g["code"][obst] == gs.GRASS).sum()), 0)
        g, obst = self.check(grass=((5.0, 16.0, -3.0, 9.0),))  # the same box standing in grass: the ground under it is still grass
        self.assertGreater((g["code"][obst] == gs.GRASS).mean(), 0.8)
        # and the grass map around it is not punctured: every classified cell of the patch interior is grass, flagged or not
        gx, gy = centres(g)
        interior = in_box(gx, gy, (8.0, 13.0, -0.5, 6.5)) & (g["code"] > 0)
        self.assertGreater((g["code"][interior] == gs.GRASS).mean(), 0.9)

    def test_encoded_obstacle_bit_is_separate_from_the_code(self):
        g, obst = self.check(grass=((5.0, 16.0, -3.0, 9.0),))
        code, ob, low = gs.decode_ground(gs.encode_ground(g, 1))
        self.assertTrue((ob == g["obstacle"]).all() and (code == g["code"]).all())
        self.assertGreater(int(((ob == 1) & (code == gs.GRASS)).sum()), 0)

    def test_map_reports_the_current_frame_obstacle_only(self):
        sm = gs.SurfaceMap()
        pts, inten = frame(np.random.default_rng(5), boxes=[self.BOX])
        g1 = sm.update(pts, intensity=inten)
        self.assertGreater(int(g1["obstacle"].sum()), 4)
        pts, inten = frame(np.random.default_rng(6))
        g2 = sm.update(pts, intensity=inten)
        self.assertEqual(int(g2["obstacle"].sum()), 0)
        self.assertGreater(int((g2["code"] > 0).sum()), 500)  # the surface votes stay


class EgoMotion(unittest.TestCase):
    """SurfaceMap.update(points, dx, dy, dyaw): the NEW ego origin sits at (dx, dy) in the PREVIOUS ego frame, heading turned by dyaw
    (left +). A patch seen before the move must be found where the move puts it, and NOT where the opposite sign would put it."""

    def seen_once(self, grass_box):
        """a map that has seen one frame of the world (ego at the origin, heading +x)"""
        sm = gs.SurfaceMap()
        pts, inten = frame(np.random.default_rng(7), grass=(grass_box,))
        sm.update(pts, intensity=inten)
        self.sm = sm
        return sm

    def moved(self, dx=0.0, dy=0.0, dyaw=0.0):
        return self.sm.update(np.zeros((0, 3)), dx, dy, dyaw, None, dt=0.0)  # no new points: only the move shows

    def test_forward_motion_moves_things_back(self):
        self.seen_once(GRASS_BOX)  # grass x 8..16 ahead
        g = self.moved(dx=3.0)     # drove 3 m forward: the patch is now x 5..13
        self.assertEqual(at(g, 8.25, 0.25)["code"], gs.GRASS)    # old x 11.25 (a wrong sign would put the patch at 11..19: asphalt here)
        self.assertEqual(at(g, 15.25, 0.25)["code"], gs.PAVED)   # old x 18.25, asphalt (a wrong sign: grass)
        self.assertEqual(at(g, 2.25, 0.25)["code"], gs.PAVED)    # old x 5.25 asphalt

    def test_reversing_moves_things_forward(self):
        self.seen_once(GRASS_BOX)
        g = self.moved(dx=-3.0)    # patch now x 11..19
        self.assertEqual(at(g, 14.25, 0.25)["code"], gs.GRASS)
        self.assertEqual(at(g, 6.25, 0.25)["code"], gs.PAVED)    # old x 3.25 (a wrong sign: grass)

    def test_left_motion_moves_things_to_the_right(self):
        self.seen_once(GRASS_BOX)
        g = self.moved(dy=5.0)     # the new origin is 5 m to the left: the patch (y -4..4) is now y -9..-1
        self.assertEqual(at(g, 12.25, -6.25)["code"], gs.GRASS)
        self.assertEqual(at(g, 12.25, 3.25)["code"], gs.PAVED)   # a wrong sign would put grass here

    def test_turning_left_moves_things_ahead_to_the_right(self):
        self.seen_once(GRASS_BOX)
        g = self.moved(dyaw=math.pi / 2)  # now facing old +y: what was 12 m ahead is 12 m to the RIGHT
        self.assertEqual(at(g, 0.25, -10.25)["code"], gs.GRASS)
        self.assertEqual(at(g, 0.25, 10.25)["code"], gs.PAVED)   # a wrong sign puts the patch on the left
        self.assertEqual(at(g, 8.25, -10.25)["code"], gs.PAVED)  # old y 8.25: beside the patch

    def test_small_turn_with_translation_matches_the_inverse_pose(self):
        """dx, dy, dyaw in the previous frame <-> ego pose in the world; the patch is predicted where the world geometry says."""
        self.seen_once(GRASS_BOX)
        pose = (3.0, 1.0, math.radians(20))  # new ego pose in the previous ego frame (= the world frame, the first pose was the origin)
        g = self.moved(dx=pose[0], dy=pose[1], dyaw=pose[2])
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for wx, wy, want in ((12.0, 0.0, gs.GRASS), (12.0, -1.0, gs.GRASS), (12.0, 7.5, gs.PAVED), (12.0, -7.5, gs.PAVED), (18.75, 0.0, gs.PAVED),
                             (4.0, 0.0, gs.PAVED)):
            ex, ey = c * (wx - pose[0]) + s * (wy - pose[1]), -s * (wx - pose[0]) + c * (wy - pose[1])  # world point -> new ego frame
            self.assertEqual(at(g, ex, ey)["code"], want, (wx, wy, ex, ey))

    def test_driving_a_curve_the_map_stays_registered_and_a_flipped_sign_does_not(self):
        rng = np.random.default_rng(8)
        grass = (GRASS_BOX, (18.0, 26.0, 6.0, 12.0))
        poses, (x, y, a) = [], (0.0, 0.0, 0.0)
        for _ in range(26):  # 0.1 s frames, 5 m/s, turning left at 0.1 rad/s
            poses.append((x, y, a))
            x += 0.5 * math.cos(a + 0.005)
            y += 0.5 * math.sin(a + 0.005)
            a += 0.01
        results = {}
        for sign in (1.0, -1.0):
            sm = gs.SurfaceMap()
            prev = None
            for pose in poses:
                pts, inten = frame(np.random.default_rng(int(abs(pose[0]) * 1000) + 11), pose, n=9000, grass=grass)
                if prev is None:
                    dx = dy = dyaw = 0.0
                else:
                    c, s = math.cos(prev[2]), math.sin(prev[2])
                    ddx, ddy = pose[0] - prev[0], pose[1] - prev[1]
                    dx, dy, dyaw = c * ddx + s * ddy, -s * ddx + c * ddy, pose[2] - prev[2]  # world delta in the previous ego frame
                g = sm.update(pts, sign * dx, sign * dy, sign * dyaw, inten, dt=0.1)
                prev = pose
            gx, gy = centres(g)
            c, s = math.cos(prev[2]), math.sin(prev[2])
            wx, wy = prev[0] + c * gx - s * gy, prev[1] + s * gx + c * gy
            truth = np.zeros_like(gx, bool)
            for b in grass:
                truth |= in_box(wx, wy, (b[0] + 1.5, b[1] - 1.5, b[2] + 1.5, b[3] - 1.5))  # cells deep inside a patch
            clear = ~np.zeros_like(truth)
            for b in grass:
                clear &= ~in_box(wx, wy, (b[0] - 4, b[1] + 4, b[2] - 4, b[3] + 4))
            known = g["code"] > 0
            sel_g, sel_p = truth & known, clear & known & (np.hypot(gx, gy) < 12)
            results[sign] = ((g["code"][sel_g] == gs.GRASS).mean() if sel_g.any() else 0.0, (g["code"][sel_p] == gs.PAVED).mean() if sel_p.any() else 0.0,
                             int(sel_g.sum()))
        good, flipped = results[1.0], results[-1.0]
        self.assertGreater(good[2], 3)
        self.assertGreater(good[0], 0.85, results)
        self.assertGreater(good[1], 0.95, results)
        self.assertLess(flipped[0], 0.5, results)  # with the sign wrong the grass lands in the wrong place

    # --- sub-cell motion: the old nearest-cell lookup rounded every move below 0.25 m to nothing and the rest to whole cells ---
    @staticmethod
    def grass_centroid(sm):
        w = np.maximum(sm.votes[..., 1] - sm.votes[..., 0], 0).astype(np.float64)   # grass cells only (asphalt cells carry P(grass) ~ 0.06)
        return (w * sm._gx).sum() / w.sum(), (w * sm._gy).sum() / w.sum()

    def drive_blind(self, dx, dy, dyaw, n):
        """see the patch once, then n frames without points, moving by (dx, dy, dyaw) each. Returns (measured, predicted) patch centroid
        in the final ego frame; predicted composes the poses, so it needs no cell rounding."""
        sm = self.seen_once(GRASS_BOX)
        c0 = self.grass_centroid(sm)
        x = y = th = 0.0
        for _ in range(n):
            sm.update(np.zeros((0, 3)), dx, dy, dyaw, None, dt=0.0)
            x, y, th = x + math.cos(th) * dx - math.sin(th) * dy, y + math.sin(th) * dx + math.cos(th) * dy, th + dyaw
        c, s = math.cos(th), math.sin(th)
        want = (c * (c0[0] - x) + s * (c0[1] - y), -s * (c0[0] - x) + c * (c0[1] - y))
        return self.grass_centroid(sm), want, sm

    def test_subcell_forward_steps_accumulate_instead_of_rounding_away(self):
        for dx, n in ((0.2, 25), (0.26, 25), (0.37, 25), (0.1, 30), (0.49, 20)):
            got, want, sm = self.drive_blind(dx, 0.0, 0.0, n)
            err = math.hypot(got[0] - want[0], got[1] - want[1])
            self.assertLess(err, 0.25, (dx, n, got, want))                          # within half a cell (0.5 m cells)
            self.assertGreater(sm.votes[..., 1].sum(), 300, dx)                      # and the vote mass is not lost

    def test_subcell_sideways_and_turning_steps_stay_registered(self):
        for dx, dy, dyaw, n in ((0.0, 0.2, 0.0, 25), (0.3, -0.15, 0.0, 25), (0.3, 0.0, 0.02, 25), (0.3, 0.0, -0.03, 25), (0.25, 0.1, 0.015, 25)):
            got, want, _ = self.drive_blind(dx, dy, dyaw, n)
            self.assertLess(math.hypot(got[0] - want[0], got[1] - want[1]), 0.25, (dx, dy, dyaw, n, got, want))

    def test_whole_cell_shift_is_exact_and_fractional_shift_blends_without_creating_votes(self):
        sm = gs.SurfaceMap()
        rng = np.random.default_rng(30)
        sm.votes[:] = rng.uniform(0, 3, sm.votes.shape).astype(np.float32)
        before = sm.votes.copy()
        sm._move(1.0, 0.5, 0.0)                                        # two cells in x, one in y: exact copy, zero outside
        self.assertTrue(np.array_equal(sm.votes[:-2, :-1], before[2:, 1:]))
        self.assertEqual(float(sm.votes[-2:].max()), 0.0)
        self.assertEqual(float(sm.votes[:, -1].max()), 0.0)
        sm.votes[:] = before
        sm._move(0.2, 0.13, 0.04)                                      # fractional + rotation: convex blend of old votes
        v = sm.votes
        self.assertTrue(np.isfinite(v).all())
        self.assertGreaterEqual(float(v.min()), 0.0)
        self.assertLessEqual(float(v.max()), float(before.max()) * (1 + 1e-6))
        sm.votes[:] = 2.0
        sm._move(0.2, 0.13, 0.04)
        inner = sm.votes[10:-10, 10:-10]
        self.assertTrue(np.allclose(inner, 2.0, atol=1e-5))            # weights sum to 1 inside the grid: a flat field stays flat
        sm.votes[:] = 2.0
        sm._move(1e30, -1e30, 0.0)                                     # a huge but finite motion: an empty map, no overflow, no NaN
        self.assertEqual(float(sm.votes.max()), 0.0)

    def test_accumulated_map_with_real_frames_is_as_good_as_a_single_frame_at_low_speed(self):
        """2.4 m/s (0.24 m per frame, below the old 0.25 m rounding limit) for 40 frames in a world with three grass patches: the 4 s
        accumulation must classify the final frame about as well as that frame alone (the nearest-cell code scored about 0.84 against 0.97)."""
        grass = (GRASS_BOX, (18.0, 26.0, 6.0, 12.0), (30.0, 60.0, -14.0, -3.0))
        rng = np.random.default_rng(31)
        sm, prev = gs.SurfaceMap(), None
        for k in range(40):
            pose = (0.24 * k, 0.0, 0.0)
            pts, inten = frame(rng, pose, n=12000, grass=grass)
            g = sm.update(pts, 0.0 if prev is None else 0.24, 0.0, 0.0, inten)
            prev = pose
        gx, gy = centres(g)
        truth = np.zeros(gx.shape, bool)
        for b in grass:
            truth |= in_box(prev[0] + gx, gy, b)
        sel = (g["code"] > 0) & (np.hypot(gx, gy) < 14)
        single = gs.classify_ground(pts, intensity=inten)
        sel1 = (single["code"] > 0) & (np.hypot(gx, gy) < 14)
        acc = ((g["code"][sel] == gs.GRASS) == truth[sel]).mean()
        acc1 = ((single["code"][sel1] == gs.GRASS) == truth[sel1]).mean()
        self.assertGreater(sel.sum(), 1500)
        self.assertGreater(acc, 0.93, (acc, acc1))
        self.assertGreater(acc, acc1 - 0.04, (acc, acc1))

    def test_votes_decay_and_a_bad_motion_resets(self):
        sm = self.seen_once(GRASS_BOX)
        for _ in range(60):  # 6 s without data at memory 4 s: the picture fades out
            g = sm.update(np.zeros((0, 3)), 0, 0, 0, None, dt=0.1)
        self.assertEqual(int((g["code"] > 0).sum()), 0)
        sm = self.seen_once(GRASS_BOX)
        g = sm.update(np.zeros((0, 3)), float("nan"), 0, 0, None)
        self.assertEqual(int((g["code"] > 0).sum()), 0)  # unknown motion: start over rather than smear


class WireFormat(unittest.TestCase):
    def test_encode_length_characters_and_round_trip(self):
        pts, inten = frame(np.random.default_rng(9), boxes=[(10.0, 3.0, 3.0, 2.0, 1.2)])
        sm = gs.SurfaceMap()
        g = sm.update(pts, intensity=inten)
        m = gs.encode_ground(g, 7)
        self.assertEqual(set(m), {"seq", "x0", "y0", "cell", "nx", "ny", "rows"})
        self.assertEqual((m["seq"], m["x0"], m["y0"], m["cell"], m["nx"], m["ny"]), (7, -20.0, -12.0, 0.5, 80, 48))
        self.assertIsInstance(m["rows"], str)
        self.assertEqual(len(m["rows"]), m["nx"] * m["ny"])
        self.assertTrue(all(48 <= ord(ch) <= 63 for ch in m["rows"]))
        json.dumps(m, allow_nan=False)
        code, ob, low = gs.decode_ground(m)
        self.assertTrue((code == g["code"]).all() and (ob == g["obstacle"]).all() and (low == g["lowscore"]).all())
        self.assertGreater(int(code.max()), 0)

    def test_cell_order_and_bit_layout(self):
        n = gs.SurfaceCfg()
        g = dict(x0=n.x0, y0=n.y0, cell=n.cell, nx=n.nx, ny=n.ny, code=np.zeros((n.nx, n.ny), np.uint8), obstacle=np.zeros((n.nx, n.ny), np.uint8),
                 lowscore=np.zeros((n.nx, n.ny), np.uint8))
        g["code"][3, 5], g["obstacle"][3, 5], g["lowscore"][3, 5] = 2, 1, 1   # b = 2 | 4 | 8 = 14
        g["code"][79, 47] = 1                                                   # the last cell, b = 1
        rows = gs.encode_ground(g)["rows"]
        self.assertEqual(rows[3 * n.ny + 5], chr(48 + 14))       # k = ix * ny + iy, iy fastest
        self.assertEqual(rows[-1], chr(49))
        self.assertEqual(rows[5 * n.ny + 3], "0")
        self.assertEqual(rows.count("0"), n.nx * n.ny - 2)

    def test_decode_rejects_bad_rows(self):
        good = gs.encode_ground(gs.classify_ground(np.zeros((0, 3))))
        for bad in ({**good, "rows": good["rows"][:-1]}, {**good, "rows": "@" + good["rows"][1:]}, {**good, "rows": "/" + good["rows"][1:]}):
            with self.assertRaises(ValueError):
                gs.decode_ground(bad)


class Robustness(unittest.TestCase):
    def test_nan_inf_and_huge_values_are_ignored_without_warnings(self):
        pts, inten = frame(np.random.default_rng(10))
        pts, inten = pts.copy(), inten.copy()
        pts[::97, 0] = np.nan
        pts[1::97, 1] = np.inf
        pts[2::97, 2] = -np.inf
        pts[3::97] = 1e30
        inten[4::53] = np.nan
        inten[5::53] = np.inf
        clean_pts, clean_inten = frame(np.random.default_rng(10))
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            g = gs.classify_ground(pts, intensity=inten)
            sm = gs.SurfaceMap()
            for _ in range(3):
                g2 = sm.update(pts, 0.3, 0.0, 0.01, inten)
            gs.classify_ground(clean_pts, intensity=clean_inten)
        for out in (g, g2):
            self.assertTrue(np.isfinite(out["score"]).all() and np.isfinite(out["p_grass"]).all() and np.isfinite(out["n7"]).all())
        self.assertGreater(int((g["code"] > 0).sum()), 500)
        m = gs.encode_ground(g2)
        self.assertEqual(len(m["rows"]), 80 * 48)

    def test_empty_float32_and_all_zero_intensity(self):
        for pts in (np.zeros((0, 3)), np.zeros((0, 3), np.float32), [], np.full((50, 3), np.nan)):
            for inten in (None, np.zeros(len(pts)), np.zeros(len(pts), np.float32)):
                g = gs.classify_ground(pts, intensity=inten)
                self.assertEqual(int(g["code"].max()), 0)
                self.assertEqual(g["code"].shape, (80, 48))
                self.assertEqual(len(gs.encode_ground(gs.SurfaceMap().update(pts, 1.0, 0.0, 0.1, inten))["rows"]), 3840)
        pts, inten = frame(np.random.default_rng(12))
        a = gs.classify_ground(pts.astype(np.float32), intensity=inten.astype(np.float32))
        b = gs.classify_ground(pts, intensity=inten)
        self.assertGreater((a["code"] == b["code"]).mean(), 0.99)  # float32 rounding moves a point across a cell edge at most
        self.assertEqual(a["code"].dtype, np.uint8)

    def test_speed_of_9000_20000_and_50000_point_frames(self):
        out = []
        for n in (9000, 20000, 50000):
            pts, inten = frame(np.random.default_rng(13), n=n)
            sm = gs.SurfaceMap()
            sm.update(pts, intensity=inten)
            best_c = best_m = 1e9
            for _ in range(8):
                t = time.perf_counter()
                gs.classify_ground(pts, intensity=inten)
                best_c = min(best_c, time.perf_counter() - t)
                t = time.perf_counter()
                sm.update(pts, 0.37, 0.0, 0.01, inten)
                best_m = min(best_m, time.perf_counter() - t)
            out.append(f"{n} pts: classify {best_c * 1000:.1f} ms, update {best_m * 1000:.1f} ms")
            self.assertLess(best_c, 0.1)
            self.assertLess(best_m, 0.1)
        print("\n  ground_surface (best of 8): " + "; ".join(out), end=" ")


if __name__ == "__main__":
    unittest.main()
