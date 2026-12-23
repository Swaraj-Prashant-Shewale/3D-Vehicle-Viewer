"""Grey gate ("earn the draw", grey_gate.py + Tracker.grey_gate): an unknown / small structure box is drawn only when it has earned it.

The rules are tested as functions (decide, merge, gap, in_path), with an edge on both sides of every threshold, then through the Tracker with synthetic LiDAR
detections (a fixed thing seen at 10 Hz), then the two context queries the node gives the tracker (CrownMap.foliage_near, StructureMap.wall_distance) and
the detector's own evidence (Det.npts / Det.lo from lidar_objects.detect on a simulated cluster). Every patch is undone (addCleanup)."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bridge_core as core  # noqa: E402
import crowns  # noqa: E402
import grey_gate as gg  # noqa: E402
import lidar_objects  # noqa: E402
import structures  # noqa: E402
from lidar_sim import mid360_frame  # noqa: E402

T0 = 1000.0
CFG = gg.GreyCfg()


def box(i=1, x=10.0, y=5.0, l=1.2, w=0.8, h=1.0, yaw=0.0, cls="unknown"):
    return {"id": i, "cls": cls, "x": x, "y": y, "yaw": yaw, "l": l, "w": w, "h": h}


class Rules(unittest.TestCase):
    def test_a_box_with_evidence_that_has_lived_long_enough_earns_the_draw(self):
        self.assertIsNone(gg.decide(CFG, box(), 3.0, 30.0, 0.0, False, [], None))

    def test_few_points_are_not_drawn_whatever_their_age(self):
        self.assertEqual(gg.decide(CFG, box(), 3.0, 6.0, 0.0, False, [], None), "sparse")
        self.assertEqual(gg.decide(CFG, box(), 30.0, 3.0, 0.0, False, [], None), "sparse")
        self.assertEqual(gg.decide(CFG, box(), 30.0, float("nan"), 0.0, False, [], None), "sparse")
        self.assertEqual(gg.decide(CFG, box(), float("nan"), 60.0, 0.0, False, [], None), "sparse")

    def test_a_box_that_has_lived_long_needs_fewer_points(self):
        self.assertEqual(gg.decide(CFG, box(), 3.0, 7.0, 0.0, False, [], None), "sparse")
        self.assertIsNone(gg.decide(CFG, box(), 4.5, 7.0, 0.0, False, [], None))
        self.assertEqual(gg.decide(CFG, box(), 4.5, 4.0, 0.0, False, [], None), "sparse")

    def test_a_slender_post_on_the_ground_needs_only_a_few_points(self):
        post = box(l=0.3, w=0.3, h=3.0)                                   # a post, a pole, a trunk: a few points wide at any distance
        self.assertIsNone(gg.decide(CFG, post, 3.0, 6.0, 0.2, False, [], None))
        self.assertEqual(gg.decide(CFG, post, 3.0, 5.0, 0.2, False, [], None), "sparse")
        # not slender (wide), not tall enough, or not standing on the ground: the normal evidence is asked
        self.assertEqual(gg.decide(CFG, box(l=0.9, w=0.4, h=3.0), 3.0, 6.0, 0.2, False, [], None), "sparse")
        self.assertEqual(gg.decide(CFG, box(l=0.3, w=0.3, h=1.5), 3.0, 6.0, 0.2, False, [], None), "sparse")
        self.assertEqual(gg.decide(CFG, post, 3.0, 6.0, 0.6, False, [], None), "sparse")
        # the other rules still hold: it must live a short time (the age of a box with many points) and may not sit on a facade
        self.assertEqual(gg.decide(CFG, post, 0.3, 6.0, 0.2, False, [], None), "young")
        self.assertIsNone(gg.decide(CFG, post, 0.6, 6.0, 0.2, False, [], None))
        self.assertEqual(gg.decide(CFG, box(l=0.9, w=0.4, h=3.0), 0.6, 14.0, 0.2, False, [], None), "young")
        self.assertEqual(gg.decide(CFG, post, 3.0, 6.0, 0.2, False, [], lambda x, y, r: (0.8, 0.0, None)), "outline")

    def test_a_box_that_hangs_in_the_air_is_not_drawn_unless_solid(self):
        self.assertEqual(gg.decide(CFG, box(h=3.0), 30.0, 30.0, 1.2, False, [], None), "floating")
        self.assertIsNone(gg.decide(CFG, box(h=3.0), 30.0, 80.0, 1.2, False, [], None))

    def test_a_box_must_live_longer_when_it_has_few_points(self):
        self.assertEqual(gg.decide(CFG, box(), 1.0, 14.0, 0.0, False, [], None), "young")
        self.assertIsNone(gg.decide(CFG, box(), 1.6, 14.0, 0.0, False, [], None))
        self.assertEqual(gg.decide(CFG, box(), 0.8, 30.0, 0.0, False, [], None), "young")
        self.assertIsNone(gg.decide(CFG, box(), 1.1, 30.0, 0.0, False, [], None))
        self.assertEqual(gg.decide(CFG, box(), 0.3, 80.0, 0.0, False, [], None), "young")
        self.assertIsNone(gg.decide(CFG, box(), 0.6, 80.0, 0.0, False, [], None))

    def test_in_the_path_of_the_car_it_is_drawn_sooner_and_with_less_evidence(self):
        self.assertEqual(gg.decide(CFG, box(), 0.7, 14.0, 0.0, False, [], None), "young")
        self.assertIsNone(gg.decide(CFG, box(), 0.8, 14.0, 0.0, True, [], None))
        self.assertEqual(gg.decide(CFG, box(), 3.0, 8.0, 0.0, False, [], None), "sparse")
        self.assertIsNone(gg.decide(CFG, box(), 3.0, 8.0, 0.0, True, [], None))

    def test_a_tiny_box_is_not_drawn(self):
        self.assertEqual(gg.decide(CFG, box(l=0.25, w=0.2, h=0.3), 30.0, 40.0, 0.0, False, [], None), "tiny")

    def test_a_box_beside_a_box_of_another_kind_is_a_piece_of_it(self):
        ped = box(2, x=10.0, y=5.9, l=0.6, w=0.6, h=1.7, cls="pedestrian")      # 0.2 m gap
        self.assertEqual(gg.decide(CFG, box(), 30.0, 30.0, 0.0, False, [ped], None), "beside")
        far = box(2, x=10.0, y=8.0, l=0.6, w=0.6, h=1.7, cls="pedestrian")
        self.assertIsNone(gg.decide(CFG, box(), 30.0, 30.0, 0.0, False, [far], None))

    def test_context_rules(self):
        b = box(h=3.0, l=1.6)
        self.assertEqual(gg.decide(CFG, b, 30.0, 30.0, 0.0, False, [], lambda x, y, r: (0.8, 0.0, None)), "outline")
        self.assertEqual(gg.decide(CFG, b, 30.0, 30.0, 0.0, False, [], lambda x, y, r: (None, 9.0, None)), "crown")
        self.assertEqual(gg.decide(CFG, b, 30.0, 30.0, 0.0, False, [], lambda x, y, r: (None, 0.0, 0.5)), "wall")
        self.assertIsNone(gg.decide(CFG, b, 30.0, 30.0, 0.0, False, [], lambda x, y, r: (4.0, 1.0, 3.0)))
        # a low box beside a tall column is not a piece of the wall (a bin at a facade)
        self.assertIsNone(gg.decide(CFG, box(h=0.8), 30.0, 30.0, 0.0, False, [], lambda x, y, r: (None, 0.0, 0.5)))
        # a solid thing and a thing in the path are drawn whatever the context says
        always = lambda x, y, r: (0.1, 99.0, 0.1)  # noqa: E731
        self.assertIsNone(gg.decide(CFG, b, 30.0, 400.0, 0.0, False, [], always))
        self.assertIsNone(gg.decide(CFG, b, 30.0, 30.0, 0.0, True, [], always))

    def test_a_slender_post_is_not_on_a_wall_of_its_own(self):
        # a tall box's own returns are a tall column of the structure map (wall_distance 0): for a post, a pole or a trunk that says nothing about a wall
        on_wall = lambda x, y, r: (None, 0.0, 0.0)  # noqa: E731
        post = box(l=0.5, w=0.5, h=4.0)
        self.assertIsNone(gg.decide(CFG, post, 30.0, 30.0, 0.2, False, [], on_wall))
        self.assertEqual(gg.decide(CFG, box(l=0.8, w=0.5, h=4.0), 30.0, 30.0, 0.2, False, [], on_wall), "wall")    # wider than a post
        self.assertEqual(gg.decide(CFG, box(l=0.5, w=0.5, h=1.9), 30.0, 30.0, 0.2, False, [], on_wall), "wall")    # not tall enough for a post
        self.assertEqual(gg.decide(CFG, post, 30.0, 30.0, 0.5, False, [], on_wall), "wall")                        # does not stand on the ground
        # the other context rules still hold for it: a post on a facade outline or in a crown is a piece of it
        self.assertEqual(gg.decide(CFG, post, 30.0, 30.0, 0.2, False, [], lambda x, y, r: (0.8, 0.0, 0.0)), "outline")
        self.assertEqual(gg.decide(CFG, post, 30.0, 30.0, 0.2, False, [], lambda x, y, r: (None, 9.0, 0.0)), "crown")

    def test_a_context_that_fails_says_nothing(self):
        def bad(x, y, r):
            raise RuntimeError("boom")
        self.assertIsNone(gg.decide(CFG, box(), 30.0, 30.0, 0.0, False, [], bad))

    def test_the_context_is_asked_about_this_box_in_this_place(self):
        seen = []

        def ctx(x, y, r):
            seen.append((x, y, r))
            return None, 0.0, None
        b = box(x=12.0, y=-4.0, l=2.0, w=0.5, h=2.0, yaw=0.3)
        self.assertIsNone(gg.decide(CFG, b, 30.0, 30.0, 0.0, False, [], ctx))
        self.assertEqual(seen, [(12.0, -4.0, 1.75)])                                    # r = half the length + 0.75 m
        seen.clear()
        gg.decide(CFG, box(l=8.0, w=1.0), 30.0, 30.0, 0.0, False, [], ctx)
        self.assertEqual(seen[0][2], 2.25)                                              # ... the length counted to 3 m at most
        seen.clear()
        gg.decide(CFG, b, 30.0, 30.0, 0.0, True, [], ctx)                                # in the path: the context is not asked at all
        gg.decide(CFG, b, 30.0, 150.0, 0.0, False, [], ctx)                              # solid: neither
        self.assertEqual(seen, [])

    def test_path(self):
        P = lambda x, y, speed, yr=0.0, l=0.6, w=0.6, yaw=0.0: gg.in_path(x, y, yaw, l, w, speed, yr, CFG)  # noqa: E731
        self.assertTrue(P(10.0, 0.5, 5.0))
        self.assertFalse(P(10.0, 4.0, 5.0))
        self.assertFalse(P(-3.0, 0.0, 5.0))
        self.assertFalse(P(float("nan"), 0.0, 5.0))
        self.assertFalse(P(10.0, 0.0, float("nan")))
        self.assertFalse(P(10.0, 0.0, 5.0, yr=float("inf")))
        # the width: half the path (1.6 m) plus the box's half extent across the road
        self.assertTrue(P(10.0, 1.89, 5.0))
        self.assertFalse(P(10.0, 1.91, 5.0))
        # the range ahead
        self.assertTrue(P(29.9, 0.0, 5.0))
        self.assertFalse(P(30.1, 0.0, 5.0))
        self.assertTrue(P(0.4, 0.0, 5.0))
        self.assertFalse(P(0.2, 0.0, 5.0))
        # the same arc the viewer draws (core.predicted_path): straight below 1.5 m/s, curvature at most 0.15 1/m, nothing beyond a quarter turn
        self.assertTrue(P(8.0, 0.0, 0.6, yr=0.1))             # creeping: the path is straight whatever the turn rate says
        self.assertFalse(P(8.0, 5.3, 0.6, yr=0.1))
        self.assertTrue(P(8.0, 2.3, 1.5, yr=0.1))             # k = 0.0667: the arc is at y = 2.31 at x = 8
        self.assertFalse(P(8.0, 0.0, 1.5, yr=0.1))
        self.assertTrue(P(10.0, 4.8, 5.0, yr=0.4))            # k = 0.08: y = 5.0 at x = 10 (not the 4.0 of a parabola)
        self.assertFalse(P(10.0, 2.0, 5.0, yr=0.4))
        self.assertTrue(P(5.0, 2.3, 2.0, yr=1.0))             # k clamped to 0.15: y = 2.26 at x = 5
        self.assertFalse(P(5.0, 0.0, 2.0, yr=1.0))
        self.assertFalse(P(8.0, 5.0, 2.0, yr=1.0))            # 8 m is beyond the quarter turn of a 6.7 m radius: no path there at all
        self.assertFalse(P(8.0, 0.0, 2.0, yr=1.0))
        # reversing: the path is behind the car
        self.assertTrue(P(-4.0, 0.0, -1.0))
        self.assertFalse(P(4.0, 0.0, -1.0))
        self.assertFalse(P(-4.0, 0.0, 5.0))
        self.assertTrue(P(-4.0, 0.0, -0.31))
        self.assertFalse(P(-4.0, 0.0, -0.3))                  # rolling back at 0.3 m/s is not yet reversing (core.predicted_path draws the path ahead until then)
        # the lateral extent of the box counts, not its width: a 2.9 m log across the lane
        self.assertTrue(P(8.0, 3.0, 3.0, l=2.9, w=0.5, yaw=math.pi / 2))
        self.assertFalse(P(8.0, 3.0, 3.0, l=2.9, w=0.5, yaw=0.0))
        self.assertTrue(P(10.0, 2.6, 5.0, l=2.0, w=1.0, yaw=0.7))         # half extent across the road = sin(0.7) * 1.0 + cos(0.7) * 0.5 = 1.03
        self.assertFalse(P(10.0, 2.65, 5.0, l=2.0, w=1.0, yaw=0.7))

    def test_time_to_contact(self):
        self.assertAlmostEqual(gg.time_to_contact(12.0, 8.0), 1.5)
        self.assertAlmostEqual(gg.time_to_contact(-6.0, -2.0), 3.0)         # reversing towards something behind
        self.assertIsNone(gg.time_to_contact(12.0, 0.4))                    # crawling
        self.assertIsNone(gg.time_to_contact(-12.0, 5.0))                   # moving away
        self.assertIsNone(gg.time_to_contact(float("nan"), 5.0))
        self.assertIsNone(gg.time_to_contact(5.0, float("nan")))

    def test_a_fast_car_does_not_wait_for_the_age_of_a_thing_ahead(self):
        # 14 points: a box beside the road needs 1.5 s, in the path 0.75 s, and in the path at most a quarter of the time to contact
        self.assertEqual(gg.decide(CFG, box(), 0.74, 14.0, 0.0, True, [], None, None), "young")
        self.assertIsNone(gg.decide(CFG, box(), 0.75, 14.0, 0.0, True, [], None, None))
        self.assertEqual(gg.decide(CFG, box(), 0.24, 14.0, 0.0, True, [], None, 1.0), "young")
        self.assertIsNone(gg.decide(CFG, box(), 0.26, 14.0, 0.0, True, [], None, 1.0))
        self.assertIsNone(gg.decide(CFG, box(), 0.8, 14.0, 0.0, True, [], None, 20.0))      # a slow car: the age is what counts
        # not in the path: the time to contact says nothing
        self.assertEqual(gg.decide(CFG, box(), 0.5, 14.0, 0.0, False, [], None, 1.0), "young")

    def test_every_threshold_has_its_edge(self):
        D = lambda o=None, life=30.0, pts=30.0, lo=0.0, path=False, others=(), ctx=None, ttc=None: gg.decide(CFG, o or box(), life, pts, lo, path, list(others), ctx, ttc)  # noqa: E731
        # evidence: points, and fewer for a box in the path or one that has lived long
        self.assertEqual(D(life=3.0, pts=9.9), "sparse")
        self.assertIsNone(D(life=3.0, pts=10.0))
        self.assertEqual(D(life=3.0, pts=6.9, path=True), "sparse")
        self.assertIsNone(D(life=3.0, pts=7.0, path=True))
        self.assertEqual(D(life=3.9, pts=6.0), "sparse")
        self.assertIsNone(D(life=4.0, pts=6.0))
        self.assertEqual(D(life=4.0, pts=5.9), "sparse")
        # a slender post: width, height, lowest point, points
        post = lambda **k: box(**{"l": 0.3, "w": 0.3, "h": 3.0, **k})  # noqa: E731
        self.assertIsNone(D(post(l=0.7, w=0.7), life=0.6, pts=6.0, lo=0.2))
        self.assertEqual(D(post(l=0.71, w=0.71), life=0.6, pts=6.0, lo=0.2), "sparse")
        self.assertIsNone(D(post(h=2.0), life=0.6, pts=6.0, lo=0.2))
        self.assertEqual(D(post(h=1.99), life=0.6, pts=6.0, lo=0.2), "sparse")
        self.assertIsNone(D(post(), life=0.6, pts=6.0, lo=0.49))
        self.assertEqual(D(post(), life=0.6, pts=6.0, lo=0.5), "sparse")
        self.assertEqual(D(post(), life=0.6, pts=5.9, lo=0.2), "sparse")
        # hanging
        self.assertIsNone(D(lo=0.64))
        self.assertEqual(D(lo=0.65), "floating")
        self.assertEqual(D(pts=59.9, lo=1.0), "floating")
        self.assertIsNone(D(pts=60.0, lo=1.0))
        self.assertIsNone(D(pts=14.0, lo=1.0, path=True, life=3.0))     # a thing in the path is drawn whatever hangs above it
        # size
        self.assertEqual(D(box(l=0.34, w=0.34, h=0.39)), "tiny")
        self.assertIsNone(D(box(l=0.35, w=0.2, h=0.39)))
        self.assertIsNone(D(box(l=0.34, w=0.34, h=0.4)))
        # age: with few points, some, many (a box with many points needs a box that is at least min_h high)
        self.assertEqual(D(life=1.49, pts=14.0), "young")
        self.assertIsNone(D(life=1.5, pts=14.0))
        self.assertEqual(D(life=0.99, pts=24.9 + 0.1), "young")
        self.assertIsNone(D(life=1.0, pts=25.0))
        self.assertEqual(D(life=1.0, pts=24.9), "young")
        self.assertEqual(D(life=0.49, pts=50.0), "young")
        self.assertIsNone(D(life=0.5, pts=50.0))
        self.assertEqual(D(life=0.5, pts=49.9), "young")
        self.assertEqual(D(box(h=0.3, l=0.6), life=0.5, pts=50.0), "young")
        self.assertEqual(D(life=0.74, pts=14.0, path=True), "young")
        self.assertIsNone(D(life=0.75, pts=14.0, path=True))
        self.assertEqual(D(life=0.24, pts=14.0, path=True, ttc=1.0), "young")
        self.assertIsNone(D(life=0.25, pts=14.0, path=True, ttc=1.0))
        # alone: the true gap to a box of another kind
        ped = lambda y: box(2, x=10.0, y=y, l=0.6, w=0.6, h=1.7, cls="pedestrian")  # noqa: E731   (the unknown box is 0.8 wide: its edge is at y = 5.4)
        self.assertEqual(D(others=[ped(6.39)]), "beside")
        self.assertIsNone(D(others=[ped(6.41)]))
        self.assertIsNone(D(others=[ped(5.0 + 12.5)]))
        # context
        ctx = lambda od=None, fol=0.0, wd=None: (lambda x, y, r: (od, fol, wd))  # noqa: E731
        b = box(h=1.5)
        self.assertEqual(D(b, ctx=ctx(od=1.5)), "outline")
        self.assertIsNone(D(b, ctx=ctx(od=1.51)))
        self.assertEqual(D(b, ctx=ctx(fol=3.0)), "crown")
        self.assertIsNone(D(b, ctx=ctx(fol=2.9)))
        self.assertEqual(D(b, ctx=ctx(wd=1.0)), "wall")
        self.assertIsNone(D(b, ctx=ctx(wd=1.01)))
        self.assertIsNone(D(box(h=1.49), ctx=ctx(wd=0.1)))
        self.assertEqual(D(b, pts=149.9, ctx=ctx(wd=0.1)), "wall")
        self.assertIsNone(D(b, pts=150.0, ctx=ctx(wd=0.1)))
        # a structure of 3 m is a building, not grey
        self.assertTrue(gg.is_grey("structure", 2.99, 0.5, CFG))
        self.assertFalse(gg.is_grey("structure", 3.0, 0.5, CFG))
        self.assertFalse(gg.is_grey("structure", 0.5, 3.0, CFG))
        self.assertTrue(gg.is_grey("unknown", 9.0, 5.0, CFG))
        self.assertFalse(gg.is_grey("cone", 0.3, 0.3, CFG))

    def test_gap_is_the_distance_between_the_rectangles(self):
        a, b = box(1, x=0.0, y=0.0), box(2, x=1.5, y=0.0)      # 1.2 long: edges at 0.6 and 0.9
        self.assertAlmostEqual(gg.gap(a, b), 0.3, places=6)
        self.assertEqual(gg.gap(a, a), 0.0)
        # a long box: the distance across it, not along the line of the centres (a car and a crate in front of its flank)
        car, crate = box(1, x=12.0, y=2.5, l=4.6, w=1.9, cls="car"), box(2, x=10.2, y=0.0, l=0.4, w=0.4)
        self.assertAlmostEqual(gg.gap(car, crate), 1.35, places=6)
        self.assertAlmostEqual(gg.gap(crate, car), 1.35, places=6)
        # a corner to a corner, and a corner to a side of a box turned by 45 degrees
        sq = lambda i, x, y, yaw=0.0: box(i, x=x, y=y, l=1.0, w=1.0, yaw=yaw)  # noqa: E731
        self.assertAlmostEqual(gg.gap(sq(1, 0.0, 0.0), sq(2, 2.0, 2.0)), math.sqrt(2.0), places=6)
        self.assertAlmostEqual(gg.gap(sq(1, 0.0, 0.0), sq(2, 2.5, 0.0, math.pi / 4)), 2.5 - 0.5 - math.sqrt(0.5), places=6)
        self.assertAlmostEqual(gg.gap(sq(1, 0.0, 0.0), sq(2, 0.0, 2.5, math.pi / 4)), 2.5 - 0.5 - math.sqrt(0.5), places=6)
        # touching, overlapping and crossing boxes: 0 (also with the same centre)
        self.assertEqual(gg.gap(sq(1, 0.0, 0.0), sq(2, 1.0, 0.0)), 0.0)
        self.assertEqual(gg.gap(sq(1, 0.0, 0.0), sq(2, 0.4, 0.3, 0.5)), 0.0)
        self.assertEqual(gg.gap(box(1, l=4.0, w=1.0, x=0.0, y=0.0), box(2, l=4.0, w=1.0, x=0.0, y=0.0, yaw=math.pi / 2)), 0.0)
        # with a limit a far box returns early with something that is at least the limit
        self.assertGreaterEqual(gg.gap(sq(1, 0.0, 0.0), sq(2, 30.0, 0.0), 0.7), 0.7)
        self.assertAlmostEqual(gg.gap(sq(1, 0.0, 0.0), sq(2, 1.5, 0.0), 0.7), 0.5, places=6)

    def test_merge(self):
        a, b = box(1, x=0.0, y=0.0), box(2, x=1.5, y=0.0)
        gone = gg.merge(CFG, [a, b], {1: 40.0, 2: 20.0})
        self.assertEqual(gone, {2})
        self.assertAlmostEqual(a["l"], 2.7, places=6)           # grew to hold the other box: the union of -0.6..0.6 and 0.9..2.1
        self.assertAlmostEqual(a["x"], 0.75, places=6)
        c, d = box(3, x=0.0, y=0.0), box(4, x=1.5, y=0.0, l=2.6)   # the union would be longer than struct_max: the smaller one is not drawn, the bigger is not changed
        gone = gg.merge(CFG, [c, d], {3: 60.0, 4: 10.0})
        self.assertEqual(gone, {4})
        self.assertEqual(c["l"], 1.2)
        e, f = box(5, x=0.0), box(6, x=6.0)
        self.assertEqual(gg.merge(CFG, [e, f], {}), set())
        # the gap: 0.49 m merges, 0.51 m does not
        self.assertEqual(gg.merge(CFG, [box(1, x=0.0), box(2, x=1.69)], {1: 9.0, 2: 1.0}), {2})
        self.assertEqual(gg.merge(CFG, [box(1, x=0.0), box(2, x=1.71)], {1: 9.0, 2: 1.0}), set())
        # the one with more points stays, whatever the order of the list (ties: the lower id)
        g, h = box(7, x=0.0), box(8, x=1.5)
        self.assertEqual(gg.merge(CFG, [g, h], {7: 5.0, 8: 50.0}), {7})
        self.assertAlmostEqual(h["l"], 2.7, places=6)
        self.assertAlmostEqual(h["x"], 0.75, places=6)
        self.assertEqual(gg.merge(CFG, [box(1, x=0.0), box(2, x=1.5)], {}), {2})
        # a chain: the biggest takes the next, which holds the third
        k1, k2, k3 = box(1, x=0.0), box(2, x=1.5), box(3, x=3.0)
        self.assertEqual(gg.merge(CFG, [k3, k2, k1], {1: 60.0, 2: 40.0, 3: 20.0}), {2, 3})
        self.assertAlmostEqual(k1["l"], 2.7, places=6)
        # boxes turned to the road: the union is made in the frame of the bigger one
        y1, y2 = box(1, x=0.0, y=0.0, yaw=math.pi / 2), box(2, x=0.0, y=1.5, yaw=math.pi / 2)
        self.assertEqual(gg.merge(CFG, [y1, y2], {1: 9.0, 2: 1.0}), {2})
        self.assertAlmostEqual(y1["l"], 2.7, places=6)
        self.assertAlmostEqual(y1["w"], 0.8, places=6)
        self.assertAlmostEqual(y1["y"], 0.75, places=6)
        self.assertAlmostEqual(y1["x"], 0.0, places=6)
        self.assertEqual(y1["yaw"], math.pi / 2)

    def test_merge_details(self):
        # the union of two boxes turned to +y that are offset sideways as well: in the frame of the bigger one
        a, b = box(1, x=1.0, y=2.0, yaw=math.pi / 2, h=1.0), box(2, x=1.4, y=3.5, yaw=math.pi / 2, h=2.5)
        self.assertEqual(gg.merge(CFG, [a, b], {1: 9.0, 2: 1.0}), {2})
        self.assertAlmostEqual(a["x"], 1.2, places=6)
        self.assertAlmostEqual(a["y"], 2.75, places=6)
        self.assertAlmostEqual(a["l"], 2.7, places=6)
        self.assertAlmostEqual(a["w"], 1.2, places=6)
        self.assertEqual(a["h"], 2.5)                                            # the taller of the two
        # boxes at an angle that is not a multiple of a quarter turn: every corner of both is inside the new box
        c, d = box(1, x=0.0, y=0.0, yaw=0.5, l=1.2, w=0.7), box(2, x=1.2, y=0.7, yaw=0.9, l=0.8, w=0.5)
        orig = [dict(c), dict(d)]
        self.assertEqual(gg.merge(CFG, [c, d], {1: 9.0, 2: 1.0}), {2})
        cs, sn = math.cos(c["yaw"]), math.sin(c["yaw"])
        for o in orig:
            for px, py in gg._corners(o):
                u, v = (px - c["x"]) * cs + (py - c["y"]) * sn, -(px - c["x"]) * sn + (py - c["y"]) * cs
                self.assertLessEqual(abs(u), c["l"] / 2 + 1e-9)
                self.assertLessEqual(abs(v), c["w"] / 2 + 1e-9)
        self.assertAlmostEqual(c["l"], 2.4544759, places=5)           # (a box that does not hold the other any tighter would pass the corner test too)
        self.assertAlmostEqual(c["w"], 0.7750297, places=5)
        # a box that was dropped does not drop what lies next to it (the next one stays when only the dropped one touches it) and is not grown by it
        a1, a2, b2 = box(1, x=0.0, l=2.8), box(2, x=1.9, l=1.0), box(3, x=3.1, l=0.6)
        self.assertEqual(gg.merge(CFG, [a1, a2, b2], {1: 60.0, 2: 40.0, 3: 10.0}), {2})
        # a box that is not touched by the bigger one is not grown by a box that the bigger one dropped
        a1, a2, b = box(1, x=0.0, l=2.8), box(2, x=3.0, l=1.0), box(3, x=2.0, l=0.4)
        self.assertEqual(gg.merge(CFG, [a1, a2, b], {1: 60.0, 2: 40.0, 3: 10.0}), {3})
        self.assertEqual(a2["l"], 1.0)

    def test_two_solid_boxes_that_touch_stay_two_and_so_does_a_box_in_the_path(self):
        # two solid unknown boxes of vehicle size 0.35 m apart (parked cars side by side, two columns): neither is a fragment of the other
        a, b = box(1, x=0.0, y=0.0, l=4.2, w=1.8), box(2, x=4.35, y=0.0, l=3.8, w=1.7)
        self.assertEqual(gg.merge(CFG, [a, b], {1: 300.0, 2: 250.0}), set())
        self.assertEqual((a["l"], b["l"]), (4.2, 3.8))
        # ... one that is not solid is the piece of the other
        a, b = box(1, x=0.0, y=0.0, l=4.2, w=1.8), box(2, x=4.35, y=0.0, l=3.8, w=1.7)
        self.assertEqual(gg.merge(CFG, [a, b], {1: 300.0, 2: 149.9}), {2})
        # a small thing in the path 0.4 m past the end of a 2.8 m structure box is kept, as it is not a piece of it
        s, c = box(1, x=0.0, y=0.0, l=2.8, w=0.5, cls="structure"), box(2, x=1.8, y=0.0, l=0.4, w=0.4)
        self.assertEqual(gg.merge(CFG, [s, c], {1: 60.0, 2: 30.0}, paths={2}), set())
        self.assertEqual(gg.merge(CFG, [s, c], {1: 60.0, 2: 30.0}), {2})
        # ... but when the union is short enough the two are one box also in the path
        s, c = box(1, x=0.0, y=0.0, l=1.2, w=0.5), box(2, x=1.1, y=0.0, l=0.4, w=0.4)
        self.assertEqual(gg.merge(CFG, [s, c], {1: 60.0, 2: 30.0}, paths={2}), {2})


def detections(n, cls="unknown", x=10.0, y=5.0, l=1.2, w=0.8, h=1.0, npts=40, lo=0.0, conf=1.0, noisy=True, fixed=False):
    return core.Det(-1, cls, x, y, 0.0, l, w, h, conf, None, noisy, fixed=fixed, npts=npts, lo=lo)


def run(seconds, dets_at, gate=True, ctx=None, ego=0.0, hz=10, yaw_rate=0.0, **kw):
    """Plays a scene; returns (tracker, [snapshot per update]). yaw_rate: a callable of the frame number or a number."""
    tr = core.Tracker(grey_gate=gate, **kw)
    tr.grey_context = ctx
    out = []
    for i in range(int(seconds * hz) + 1):
        t = T0 + i / hz
        yr = yaw_rate(i) if callable(yaw_rate) else yaw_rate
        tr.update("lidar", dets_at(i), t, ego, yr)
        out.append(tr.snapshot(t, ego, yr))
    return tr, out


def first_shown(out, cls="unknown"):
    return next((i for i, s in enumerate(out) if any(o["cls"] == cls for o in s)), None)


class TrackerGate(unittest.TestCase):
    def test_a_sparse_unknown_box_is_never_drawn_and_with_the_gate_off_it_is(self):
        _, out = run(8, lambda i: [detections(i, npts=3)])
        self.assertIsNone(first_shown(out))
        _, out = run(8, lambda i: [detections(i, npts=3)], gate=False)
        self.assertIsNotNone(first_shown(out))

    def test_a_dense_box_appears_after_a_short_time_a_thin_one_later(self):
        _, out = run(8, lambda i: [detections(i, npts=80)])
        dense = first_shown(out)
        _, out = run(8, lambda i: [detections(i, npts=14)])
        thin = first_shown(out)
        _, out0 = run(8, lambda i: [detections(i, npts=80)], gate=False)
        self.assertLessEqual(dense, 10)                     # within about a second of a 10 Hz sensor
        self.assertGreaterEqual(dense, first_shown(out0))
        self.assertGreaterEqual(thin, 14)                   # about 1.5 s
        self.assertGreater(thin, dense)

    def test_a_thing_in_the_path_is_drawn_faster_than_one_beside_the_road(self):
        _, side = run(6, lambda i: [detections(i, y=6.0, npts=14)])
        _, path = run(6, lambda i: [detections(i, x=12.0, y=0.2, npts=14)])
        self.assertLessEqual(first_shown(path), 11)
        self.assertGreater(first_shown(side), first_shown(path))

    def test_a_box_that_lives_less_than_the_age_is_never_drawn(self):
        _, out = run(1.5, lambda i: [detections(i, npts=14)] if i < 14 else [])
        self.assertIsNone(first_shown(out))

    def test_named_classes_are_not_touched(self):
        for cls, l, w, h in (("pedestrian", 0.6, 0.6, 1.7), ("cone", 0.4, 0.4, 0.7), ("bicycle", 1.7, 0.6, 1.2), ("car", 4.5, 1.8, 1.5), ("tree", 3.0, 3.0, 4.0)):
            _, out = run(2, lambda i: [detections(i, cls=cls, l=l, w=w, h=h, npts=8)])
            self.assertTrue(any(o["cls"] == cls for s in out for o in s) or cls in ("car", "tree"), cls)   # the vehicle / tree rules have their own tests
        _, out = run(2, lambda i: [detections(i, cls="pedestrian", l=0.6, w=0.6, h=1.7, npts=8)])
        self.assertTrue(any(o["cls"] == "pedestrian" for o in out[-1]))

    def test_a_big_structure_is_not_grey_a_small_one_is(self):
        _, out = run(4, lambda i: [detections(i, cls="structure", l=5.0, w=0.5, h=3.0, npts=8)])
        self.assertTrue(any(o["cls"] == "structure" for o in out[-1]))
        _, out = run(4, lambda i: [detections(i, cls="structure", l=1.5, w=0.5, h=3.0, npts=3)])
        self.assertFalse(any(o["cls"] == "structure" for o in out[-1]))

    def test_a_box_beside_a_person_is_not_drawn(self):
        _, out = run(6, lambda i: [detections(i, npts=80), detections(i, cls="pedestrian", x=10.0, y=5.8, l=0.6, w=0.6, h=1.7, npts=60)])
        self.assertTrue(all(o["cls"] != "unknown" for s in out for o in s))
        self.assertTrue(any(o["cls"] == "pedestrian" for o in out[-1]))

    def test_the_context_decides_and_a_failing_context_does_not_hide_anything(self):
        scene = lambda i: [detections(i, npts=80, h=3.0, l=1.6)]  # noqa: E731
        _, out = run(6, scene, ctx=lambda x, y, r: (0.5, 0.0, None))
        self.assertIsNone(first_shown(out))
        _, out = run(6, scene, ctx=lambda x, y, r: (None, 0.0, None))
        self.assertIsNotNone(first_shown(out))

        def bad(x, y, r):
            raise ValueError("no")
        _, out = run(6, scene, ctx=bad)
        self.assertIsNotNone(first_shown(out))

    def test_a_drawn_box_stays_a_moment_when_the_context_turns_against_it(self):
        flag = {"on": False}
        scene = lambda i: [detections(i, npts=80, h=3.0, l=1.6)]  # noqa: E731
        tr = core.Tracker(grey_gate=True)
        tr.grey_context = lambda x, y, r: (0.5, 0.0, None) if flag["on"] else (None, 0.0, None)
        shown = []
        for i in range(80):
            t = T0 + i / 10
            flag["on"] = i >= 40
            tr.update("lidar", scene(i), t, 0.0)
            shown.append(bool(tr.snapshot(t, 0.0)))
        self.assertTrue(shown[39])
        self.assertTrue(shown[44])          # kept for hold seconds ...
        self.assertFalse(shown[60])         # ... then gone

    def test_two_pieces_of_one_thing_are_one_box(self):
        _, out = run(6, lambda i: [detections(i, x=10.0, npts=60), detections(i, x=11.4, npts=40)])
        last = [o for o in out[-1] if o["cls"] == "unknown"]
        self.assertEqual(len(last), 1)
        self.assertGreater(last[0]["l"], 2.0)

    def test_no_evidence_count_falls_back_to_the_confidence(self):
        _, out = run(6, lambda i: [core.Det(-1, "unknown", 10.0, 5.0, 0.0, 1.2, 0.8, 1.0, 1.0, None, True)])      # a detector that counts no points: conf 1.0 = 30 points
        self.assertIsNotNone(first_shown(out))
        _, out = run(6, lambda i: [core.Det(-1, "unknown", 10.0, 5.0, 0.0, 1.2, 0.8, 1.0, float("nan"), None, True)])
        self.assertIsNone(first_shown(out))

    def test_a_failure_in_the_rules_sends_the_message_whole(self):
        old = gg.decide

        def boom(*a, **k):
            raise RuntimeError("x")
        gg.decide = boom
        self.addCleanup(setattr, gg, "decide", old)
        tr, out = run(2, lambda i: [detections(i, npts=3)])
        self.assertIsNotNone(first_shown(out))
        self.assertGreater(tr.grey_errors, 0)

    def test_the_age_setting(self):
        _, out = run(6, lambda i: [detections(i, npts=14)], grey_age=0.0)
        self.assertLessEqual(first_shown(out), 4)
        _, out = run(8, lambda i: [detections(i, npts=14)], grey_age=5.0)
        self.assertGreaterEqual(first_shown(out), 49)
        for bad in (float("nan"), -1.0):
            tr = core.Tracker(grey_gate=True, grey_age=bad)
            self.assertEqual(tr.grey_cfg.age, gg.GreyCfg.age)


class TrackerGateEvidence(unittest.TestCase):
    """What the detections carry (points, lowest point, kind of track) and what the tracker does with it."""

    def test_a_cluster_that_hangs_in_the_air_is_not_drawn_and_one_that_stands_on_the_ground_is(self):
        _, out = run(8, lambda i: [detections(i, npts=14, h=3.0, lo=1.2)])
        self.assertIsNone(first_shown(out))
        _, out = run(8, lambda i: [detections(i, npts=14, h=3.0, lo=0.0)])
        self.assertIsNotNone(first_shown(out))
        # the lowest point is smoothed along the track: first low, then high = hanging
        _, out = run(8, lambda i: [detections(i, npts=14, h=3.0, lo=0.0 if i < 3 else 1.2)])
        self.assertIsNone(first_shown(out))
        # and the first value of the track counts at once
        _, out = run(2, lambda i: [detections(i, npts=14, h=3.0, lo=1.2)], grey_age=0.0)
        self.assertIsNone(first_shown(out))
        _, out = run(2, lambda i: [detections(i, npts=14, h=3.0, lo=0.0)], grey_age=0.0)
        self.assertLessEqual(first_shown(out), 2)

    def test_a_slender_post_is_drawn_with_six_points_after_half_a_second(self):
        post = lambda lo, npts=6: (lambda i: [detections(i, l=0.3, w=0.3, h=3.0, npts=npts, lo=lo)])  # noqa: E731
        _, out = run(4, post(0.1))
        self.assertLessEqual(first_shown(out), 8)
        self.assertGreaterEqual(first_shown(out), 4)
        _, out = run(4, post(0.8))                # hanging: not a post
        self.assertIsNone(first_shown(out))
        _, out = run(4, post(0.1, npts=5))
        self.assertIsNone(first_shown(out))

    def test_boxes_of_the_camera_and_of_the_crown_map_are_not_gated(self):
        for kw in ({"noisy": False}, {"fixed": True}):
            _, out = run(1, lambda i: [detections(i, npts=3, **kw)])
            self.assertIsNotNone(first_shown(out), kw)
            self.assertLessEqual(first_shown(out), 3, kw)
        _, out = run(1, lambda i: [detections(i, npts=3)])
        self.assertIsNone(first_shown(out))

    def test_a_drawn_box_is_held_for_a_moment_but_not_when_it_is_only_young(self):
        # 14 points, in the path: drawn after 0.75 s; when the car turns away the age asked is 1.5 s again and the box goes at once
        scene = lambda i: [detections(i, x=12.0, y=0.2, npts=14)]  # noqa: E731
        tr, out = run(3, scene, ego=5.0, yaw_rate=lambda i: 0.0 if i < 10 else 0.75)
        shown = [bool([o for o in s if o["cls"] == "unknown"]) for s in out]
        self.assertTrue(shown[9], "in the path after 0.9 s")
        self.assertFalse(shown[10], "turned away at 1.0 s: young again, no hold")
        self.assertFalse(shown[14])

    def test_the_points_are_smoothed_along_the_track(self):
        _, out = run(8, lambda i: [detections(i, npts=3 if i < 3 else 80)])
        self.assertIsNotNone(first_shown(out))
        _, out = run(8, lambda i: [detections(i, npts=80 if i < 3 else 3)])         # the evidence goes away: sparse again
        self.assertFalse(any(o["cls"] == "unknown" for o in out[-1]))

    def test_the_box_with_more_points_is_the_one_that_stays(self):
        def scene(i):
            return [detections(i, x=10.0, npts=40), detections(i, x=11.4, npts=60)]       # the second one (higher id) has the evidence
        tr, out = run(6, scene)
        ids = sorted(tr.tracks)
        self.assertEqual([o["id"] for o in out[-1] if o["cls"] == "unknown"], [tr.tracks[ids[-1]].gid])

    def test_a_small_thing_in_the_path_next_to_a_structure_is_drawn_beside_the_road_it_is_a_piece(self):
        def scene(y):
            return lambda i: [detections(i, cls="structure", x=10.0, y=y, l=2.8, w=0.5, h=1.0, npts=60), detections(i, x=11.8, y=y, l=0.4, w=0.4, h=0.5, npts=30)]
        _, out = run(6, scene(0.0))
        self.assertEqual(sorted(o["cls"] for o in out[-1]), ["structure", "unknown"])
        _, out = run(6, scene(6.0))
        self.assertEqual([o["cls"] for o in out[-1]], ["structure"])

    def test_a_free_standing_post_with_a_tall_column_of_its_own_is_drawn_all_the_time(self):
        post = lambda i: [detections(i, x=10.0, y=3.5, l=0.5, w=0.5, h=4.0, npts=25, cls="structure")]  # noqa: E731
        _, out = run(8, post, ctx=lambda x, y, r: (None, 0.0, 0.0))        # the structure map's column under the post is its own
        first = first_shown(out, "structure")
        self.assertIsNotNone(first)
        self.assertLessEqual(first, 8)
        self.assertTrue(all(any(o["cls"] == "structure" for o in s) for s in out[first:]), "no gap once it is drawn")
        wide = lambda i: [detections(i, x=10.0, y=3.5, l=1.2, w=1.2, h=4.0, npts=80, cls="structure")]  # noqa: E731
        _, out = run(8, wide, ctx=lambda x, y, r: (None, 0.0, 0.0))        # a piece of a facade of the same height: still hidden
        self.assertIsNone(first_shown(out, "structure"))

    def test_the_hold_time(self):
        flag = {"on": False}
        scene = lambda i: [detections(i, npts=80, h=3.0, l=1.6)]  # noqa: E731
        tr = core.Tracker(grey_gate=True)
        tr.grey_context = lambda x, y, r: (0.5, 0.0, None) if flag["on"] else (None, 0.0, None)
        shown = []
        for i in range(60):
            t = T0 + i / 10
            flag["on"] = i >= 40
            tr.update("lidar", scene(i), t, 0.0)
            shown.append(bool(tr.snapshot(t, 0.0)))
        self.assertTrue(shown[46])           # the last pass was at 3.9 s: 0.7 s later it is still there
        self.assertFalse(shown[49])          # 1.0 s later it is gone

    def test_the_context_is_asked_where_the_box_is(self):
        calls = []

        def ctx(x, y, r):
            calls.append((x, y, r))
            return None, 0.0, None
        run(4, lambda i: [detections(i, x=10.0, y=5.0, l=1.2, w=0.8, npts=80)], ctx=ctx)
        self.assertTrue(calls)
        for x, y, r in calls:
            self.assertAlmostEqual(x, 10.0, delta=0.5)
            self.assertAlmostEqual(y, 5.0, delta=0.5)
            self.assertAlmostEqual(r, 0.5 * 1.2 + 0.75, delta=0.2)

    def test_a_fast_car_sees_a_thing_ahead_sooner_than_a_slow_one(self):
        scene = lambda i: [detections(i, x=12.0, y=0.2, npts=14)]  # noqa: E731
        _, slow = run(4, scene, ego=1.0)
        _, fast = run(4, scene, ego=8.0)
        self.assertGreaterEqual(first_shown(slow), 7)        # 0.75 s
        self.assertLessEqual(first_shown(fast), 5)           # a quarter of the 1.5 s it takes to get there
        _, aside = run(4, lambda i: [detections(i, x=12.0, y=6.0, npts=14)], ego=8.0)
        self.assertGreaterEqual(first_shown(aside), 14)      # not in the path: the whole age

    def test_a_box_next_to_a_bigger_one_is_not_a_piece_of_it_when_it_is_further_than_the_gap(self):
        # a car 4.6 x 1.9 long beside the lane and a 0.4 m crate 1.35 m off its flank (in the lane): both are drawn
        def scene(i):
            return [core.Det(-1, "car", 12.0, 2.5, 0.0, 4.6, 1.9, 1.5, 1.0, None, True, npts=300),
                    detections(i, x=10.2, y=0.0, l=0.4, w=0.4, h=0.5, npts=120)]
        _, out = run(6, scene, ego=3.0)
        self.assertTrue(any(o["cls"] == "unknown" for o in out[-1]))

    def test_two_solid_boxes_that_touch_are_both_drawn(self):
        def scene(i):
            return [detections(i, x=10.0, y=5.0, l=2.6, w=1.0, h=2.0, npts=300), detections(i, x=13.3, y=5.0, l=2.6, w=1.0, h=2.0, npts=250)]
        _, out = run(6, scene)
        self.assertEqual(len([o for o in out[-1] if o["cls"] == "unknown"]), 2)


class Evidence(unittest.TestCase):
    """Det.npts and Det.lo are made by lidar_objects.detect from the cluster itself: the gate is blind without them."""
    MOUNT = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
    CFG = lidar_objects.LidarCfg(origin=(-0.2, 0.0))

    def detect(self, boxes):
        xyz = mid360_frame(boxes, self.MOUNT, seed=1, n=20000)
        p = core.process_cloud(xyz, self.MOUNT, max_points=100000, voxel=0.0)
        return lidar_objects.detect(p, self.CFG)

    def test_the_detector_counts_the_points_of_the_cluster(self):
        near = self.detect([(6.0, 2.0, 0.0, 0.8, 0.8, 1.3)])
        far = self.detect([(14.0, 2.0, 0.0, 0.8, 0.8, 1.3)])
        self.assertEqual((len(near), len(far)), (1, 1))
        self.assertGreater(near[0].npts, 40)           # a bin 6 m away: about 90 returns
        self.assertGreaterEqual(far[0].npts, 6)        # the cluster minimum
        self.assertGreater(near[0].npts, 2 * far[0].npts)
        self.assertIsInstance(near[0].npts, int)

    def test_the_detector_gives_the_height_of_the_lowest_point(self):
        on_ground = self.detect([(8.0, 2.0, 0.0, 1.0, 1.0, 0.6)])
        hanging = self.detect([(8.0, 2.0, 0.0, 1.0, 1.0, 0.5, 1.2)])          # a box that starts 1.2 m above the ground
        self.assertEqual((len(on_ground), len(hanging)), (1, 1))
        self.assertLess(on_ground[0].lo, 0.4)
        self.assertAlmostEqual(hanging[0].lo, 1.2, delta=0.15)
        self.assertIsInstance(hanging[0].lo, float)

    def test_the_gate_sees_a_hanging_box_through_the_tracker(self):
        det = self.detect([(8.0, 5.0, 0.0, 1.0, 1.0, 0.5, 1.2)])[0]
        _, out = run(6, lambda i: [core.Det(-1, "unknown", det.x, det.y, det.axis, det.l, det.w, det.h, det.conf, None, True, npts=det.npts, lo=det.lo)])
        self.assertIsNone(first_shown(out))


class Context(unittest.TestCase):
    def test_foliage_near(self):
        m = crowns.CrownMap()
        self.assertEqual(m.foliage_near(5.0, 0.0, 1.0), 0.0)                      # no fit yet
        fol = np.zeros((40, 40), np.float32)
        fol[20:23, 20:23] = 2.0                                                   # 18 returns on 9 cells
        m._fol = (fol, 100, 100)
        m.pose = [51.0, 50.5, 0.0]                                                # the ego stands at world (51, 50.5): cell (102, 101) is at world (51 .. 51.5, 50.5 .. 51)
        c = m.cfg.cell
        x_ego = (100 + 21 + 0.5) * c - 51.0                                       # ego-frame x of the middle of the patch, y = ...
        y_ego = (100 + 21 + 0.5) * c - 50.5
        self.assertAlmostEqual(m.foliage_near(x_ego, y_ego, 0.5), 18.0, places=3)
        self.assertEqual(m.foliage_near(x_ego + 10.0, y_ego, 0.5), 0.0)
        self.assertEqual(m.foliage_near(float("nan"), 0.0, 1.0), 0.0)
        m._fol = ("broken",)
        self.assertEqual(m.foliage_near(1.0, 1.0, 1.0), 0.0)

    def test_foliage_near_with_a_turned_ego_frame(self):
        m = crowns.CrownMap()
        fol = np.zeros((40, 40), np.float32)
        fol[20:23, 20:23] = 2.0
        m._fol = (fol, 100, 100)
        c = m.cfg.cell
        wxc = wyc = (100 + 21 + 0.5) * c                                           # the middle of the patch in the world
        for th in (math.pi / 2, -math.pi / 2, 0.7):
            m.pose = [51.0, 50.5, th]
            dx, dy = wxc - 51.0, wyc - 50.5
            x_ego, y_ego = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy      # world -> ego
            self.assertAlmostEqual(m.foliage_near(x_ego, y_ego, 0.5), 18.0, places=3, msg=th)
            self.assertEqual(m.foliage_near(-x_ego, -y_ego, 0.5), 0.0, th)

    def test_wall_distance(self):
        s = structures.StructureMap()
        self.assertIsNone(s.wall_distance(1.0, 1.0))
        s._tall = (np.array([10.0, 10.5, 11.0]), np.array([5.0, 5.0, 5.0]))
        s.pose = [0.0, 0.0, 0.0]
        self.assertAlmostEqual(s.wall_distance(10.0, 4.0), 1.0, places=6)
        self.assertIsNone(s.wall_distance(30.0, 4.0))
        s.pose = [0.0, 0.0, math.pi / 2]                                            # the ego looks along world y: ego (x, y) = world (-y, x)
        self.assertAlmostEqual(s.wall_distance(5.0, -10.0), 0.0, places=6)
        self.assertIsNone(s.wall_distance(float("nan"), 1.0))


if __name__ == "__main__":
    unittest.main()
