"""A vehicle class is a claim a LiDAR track has to earn over time (bridge_core.VehicleEvidence, Tracker(vehicle_evidence=True),
lidar_objects.vehicle_aux, the node settings lidar_objects.vehicle_evidence_time / _seconds).

Synthetic scenes only: Det objects fed to the Tracker, and ray-cast scenes from tests/lidar_sim.py through lidar_objects.detect. No real vehicle
was ever available: what these tests show is that the mechanism does what it says, not that real vehicles pass it.
"""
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
import lidar_sim  # noqa: E402

T0 = 1000.0
CAR_AUX = {"vl": 4.6, "vw": 1.9, "n": 120, "planar": 0.95, "sca": 0.15, "gap": 3.0, "edge": 0, "hmin": 0.2}
FOLIAGE_AUX = dict(CAR_AUX, planar=0.30, sca=0.40)
NO_GAP_AUX = dict(CAR_AUX, gap=0.0)       # a vehicle shape that touches something: it can only be earned by moving


def run(dets_at, n, ego=0.0, evidence=True, seconds=1.2, cam=None):
    """dets_at(i, t) -> list[Det] in the ego frame; returns (tracker, [published class of the first object or None per frame])."""
    tr = core.Tracker(vehicle_evidence=evidence, evidence_seconds=seconds)
    out = []
    for i in range(n):
        t = T0 + 0.1 * i
        tr.update("lidar", dets_at(i, 0.1 * i), t, ego)
        snap = tr.snapshot(t, ego)
        out.append(snap[0]["cls"] if snap else None)
    return tr, out


def fixed(cls="car", aux=CAR_AUX, ego=0.0, world=(15.0, 4.0), size=(4.6, 1.9, 1.5)):
    """A box fixed to the ground, seen from an ego driving forward at `ego` m/s."""
    return lambda i, t: [core.Det(-1, cls(i) if callable(cls) else cls, world[0] - ego * t, world[1], 0.0, *size, 0.6, None, True,
                                  aux(i) if callable(aux) else aux)]


class EarnedOverTime(unittest.TestCase):
    def test_a_parked_vehicle_shape_is_drawn_unknown_first_and_a_car_within_two_seconds(self):
        _, out = run(fixed(), 40)
        self.assertEqual(out[3], "unknown")
        first = out.index("car")
        self.assertGreaterEqual(first, 4, out)              # not at once ...
        self.assertLessEqual(first, 12, out)                # ... within 1.2 s of the first reading (fast way: three flat readings in 0.4 s, then the class vote)
        self.assertEqual(set(out[first:]), {"car"})        # and it stays one

    def test_the_old_behaviour_is_still_there_with_the_flag_off(self):
        _, out = run(fixed(), 10, evidence=False)
        self.assertEqual(out[3:], ["car"] * 7)

    def test_a_foliage_like_shape_that_reads_as_a_vehicle_now_and_then_never_earns_it(self):
        # judged on the evidence itself (tr.ev.earned), not on the published class (which also depends on the class vote)
        for seed in (4, 5, 6):
            pattern = np.random.default_rng(seed).random(120) < 0.45
            tr, out = run(fixed(cls=lambda i: "suv" if pattern[i] else "unknown", aux=FOLIAGE_AUX), 120)
            self.assertFalse(tr.tracks[1].ev.earned, seed)
            self.assertNotIn("suv", out, seed)

    def test_a_flat_shape_that_flickers_between_vehicle_and_unknown_does_earn_it(self):
        # 'unknown' readings are neutral (NEUTRAL = 1: a sparse or oddly cut view of a vehicle reads like that), so the vehicle readings in between decide:
        # documented behaviour, see test_readings_of_class_unknown_say_nothing_either_way
        pattern = np.random.default_rng(4).random(120) < 0.45
        tr, _ = run(fixed(cls=lambda i: "suv" if pattern[i] else "unknown"), 120)
        self.assertTrue(tr.tracks[1].ev.earned)

    def test_foliage_like_points_never_earn_it(self):
        _, out = run(fixed(aux=FOLIAGE_AUX), 80)
        self.assertNotIn("car", out)
        self.assertEqual(out[-1], "unknown")

    def test_a_long_stretch_that_is_not_flat_never_earns_it_even_when_it_does_not_scatter(self):
        long_aux = dict(CAR_AUX, vl=11.0, planar=0.30, sca=0.12)
        _, out = run(fixed(cls="bus", aux=long_aux, size=(11.5, 2.5, 3.3)), 60)
        self.assertNotIn("bus", out)
        _, out = run(fixed(cls="bus", aux=dict(long_aux, planar=0.9), size=(11.5, 2.5, 3.3)), 60)       # a flat 11 m side is a bus as before
        self.assertIn("bus", out)

    def test_a_cluster_cut_by_the_range_limit_a_box_on_a_facade_and_a_box_with_no_gap_never_earn_it(self):
        for name, aux in (("edge", dict(CAR_AUX, edge=1)), ("outline", dict(CAR_AUX, outline=0.8)), ("gap", dict(CAR_AUX, gap=0.0))):
            _, out = run(fixed(aux=aux), 60)
            self.assertNotIn("car", out, name)

    def test_one_clear_gap_is_not_needed_every_frame(self):
        aux = lambda i: dict(CAR_AUX, gap=0.0 if i % 3 else 3.0)       # a neighbour fragment now and then (a car with a wheel cluster beside it)
        _, out = run(fixed(aux=aux), 40)
        self.assertIn("car", out)

    def test_a_reading_without_aux_is_judged_by_time_and_class_alone(self):
        _, out = run(fixed(aux=None), 40)
        self.assertEqual(out[3], "unknown")
        self.assertEqual(out[-1], "car")

    def test_the_claim_is_lost_when_the_readings_turn_foliage_like(self):
        _, out = run(fixed(aux=lambda i: CAR_AUX if i < 30 else FOLIAGE_AUX), 90)
        self.assertEqual(out[29], "car")
        self.assertEqual(out[-1], "unknown")

    def test_the_window_is_a_setting(self):
        mid = dict(CAR_AUX, planar=0.7)       # a vehicle-like box whose faces are not flat enough for the fast way: only the window counts
        _, quick = run(fixed(aux=mid), 40, seconds=0.5)
        _, slow = run(fixed(aux=mid), 60, seconds=3.0)
        self.assertLess(quick.index("car"), 14)
        self.assertGreater(slow.index("car"), 24)


class MoversAndEgoMotion(unittest.TestCase):
    def mover(self, ego, v, aux=CAR_AUX):
        """A vehicle shape that drives along the ego direction at v m/s over the ground, seen from an ego that drives at `ego` m/s."""
        return lambda i, t: [core.Det(-1, "car", 15.0 + (v - ego) * t, 4.0, 0.0, 4.6, 1.9, 1.5, 0.6, None, True, aux)]

    def test_a_mover_is_a_car_as_soon_as_it_has_moved_a_second(self):
        _, out = run(self.mover(5.0, 11.0), 30, ego=5.0, seconds=3.0)       # the steady window alone would need 3 s
        self.assertEqual(out[2], "unknown")
        self.assertLessEqual(out.index("car"), 16, out)

    def test_a_mover_keeps_the_claim_after_it_stops(self):
        pos = lambda i, t: 15.0 + 8.0 * min(t, 1.5)
        _, out = run(lambda i, t: [core.Det(-1, "car", pos(i, t), 4.0, 0.0, 4.6, 1.9, 1.5, 0.6, None, True, FOLIAGE_AUX if i > 18 else CAR_AUX)], 50, seconds=3.0)
        self.assertEqual(out[-1], "car")

    def test_a_fixed_thing_seen_from_a_fast_ego_is_not_a_mover(self):
        # the box drifts back in the ego frame at 12 m/s; with the ego motion compensated it is fixed. A flat vehicle shape with no clear gap can only be
        # earned by moving (the steady and fast ways need a gap), so a car here means the ego motion was not compensated
        _, out = run(fixed(aux=NO_GAP_AUX, ego=12.0, world=(60.0, 4.0)), 40, ego=12.0)
        self.assertNotIn("car", out)
        _, out = run(self.mover(0.0, 6.0, aux=NO_GAP_AUX), 40, ego=0.0)       # the same shape that does move over the ground is a car
        self.assertIn("car", out)

    def turning(self, v, w, aux=NO_GAP_AUX, ground_speed=0.0, n=40):
        """A box fixed to the ground (or driving straight on at `ground_speed`) seen from an ego that drives a circle: speed v m/s, yaw rate w rad/s."""
        tr = core.Tracker(vehicle_evidence=True)
        out = []
        for i in range(n):
            t = 0.1 * i
            psi, ex, ey = w * t, (v / w) * math.sin(w * t), (v / w) * (1 - math.cos(w * t))
            dx, dy = 25.0 + ground_speed * t - ex, 6.0 - ey
            d = core.Det(-1, "car", math.cos(psi) * dx + math.sin(psi) * dy, -math.sin(psi) * dx + math.cos(psi) * dy, 0.0, 4.6, 1.9, 1.5, 0.6, None, True, aux)
            tr.update("lidar", [d], T0 + t, v, w)
            snap = tr.snapshot(T0 + t, v, w)
            out.append(snap[0]["cls"] if snap else None)
        return out

    def test_the_ego_turning_does_not_make_a_fixed_thing_a_mover(self):
        # a flat vehicle shape without a clear gap: only 'moved' can earn it, and a fixed thing seen from a turning ego has not moved
        for v, w in ((6.0, 0.5), (10.0, 0.3), (6.0, -0.5), (3.0, 1.0)):
            self.assertNotIn("car", self.turning(v, w), (v, w))

    def test_a_mover_seen_from_a_turning_ego_is_still_a_mover(self):
        self.assertIn("car", self.turning(6.0, 0.5, ground_speed=7.0))

    def test_a_slow_walker_with_a_vehicle_sized_box_is_no_mover(self):
        _, out = run(self.mover(0.0, 1.5, aux=FOLIAGE_AUX), 40)
        self.assertNotIn("car", out)


class HysteresisAndWindow(unittest.TestCase):
    """The steady claim does not flap while the evidence recovers, and the window setting works from its smallest value up."""

    def feed(self, pattern, window=0.7):
        ev = core.VehicleEvidence(window)
        seq = []
        for i, aux in enumerate(pattern):
            ev.update(T0 + 0.1 * i, 10.0, 4.0, True, aux)
            seq.append(ev.earned)
        return seq

    @staticmethod
    def changes(seq):
        return sum(a != b for a, b in zip(seq, seq[1:]))

    def test_a_lost_claim_is_earned_anew_once_and_does_not_flap(self):
        for bad in (14, 16, 18, 20, 25, 30):
            seq = self.feed([CAR_AUX] * 30 + [FOLIAGE_AUX] * bad + [CAR_AUX] * 40)
            self.assertTrue(seq[29], bad)
            self.assertTrue(seq[-1], bad)
            self.assertLessEqual(self.changes(seq), 3, (bad, "".join("C" if s else "." for s in seq)))     # earned, (lost, earned again): never car / unknown / car / unknown

    def test_through_the_tracker_the_published_class_changes_at_most_twice_more_than_the_evidence_does(self):
        aux = lambda i: FOLIAGE_AUX if 30 <= i < 48 else CAR_AUX
        _, out = run(fixed(aux=aux), 100, seconds=0.7)
        changes = sum(a != b for a, b in zip(out, out[1:]))
        self.assertLessEqual(changes, 4, out)
        self.assertEqual(out[-1], "car")

    def test_the_claim_earned_again_is_judged_on_the_readings_that_earned_it(self):
        # after a long bad spell the next good readings re-earn the claim; the 3 s memory must not hold the bad spell against it
        seq = self.feed([CAR_AUX] * 30 + [FOLIAGE_AUX] * 40 + [CAR_AUX] * 5 + [FOLIAGE_AUX] * 2 + [CAR_AUX] * 30)
        self.assertTrue(seq[-1])
        self.assertLessEqual(self.changes(seq), 4, "".join("C" if s else "." for s in seq))

    def test_every_window_setting_from_the_smallest_up_earns_a_vehicle_like_box_and_never_later_than_a_longer_one(self):
        mid = dict(CAR_AUX, planar=0.7)       # not flat enough for the fast way: only the window route
        first = {}
        for w in (0.2, 0.25, 0.3, 0.35, 0.4, 0.5, 0.7, 1.0, 1.5):
            seq = self.feed([mid] * 40, window=w)
            self.assertTrue(any(seq), w)
            first[w] = seq.index(True)
        ws = sorted(first)
        for a, b in zip(ws, ws[1:]):
            self.assertLessEqual(first[a], first[b], first)          # monotone: a shorter window is never slower
        self.assertLessEqual(first[0.2], 2, first)
        self.assertEqual(first[0.7], 7, first)                        # the default: unchanged

    def test_a_short_window_still_needs_most_of_its_readings_to_be_vehicle_like(self):
        for w in (0.2, 0.3, 0.35):
            seq = self.feed([dict(FOLIAGE_AUX)] * 30, window=w)
            self.assertFalse(any(seq), w)

    def test_the_window_numbers_follow_the_setting(self):
        ev = core.VehicleEvidence(0.7)
        self.assertEqual((ev.min_n, round(ev.min_span, 6)), (4, 0.63))
        ev = core.VehicleEvidence(0.25)
        self.assertEqual(ev.min_n, 3)
        self.assertLessEqual(ev.min_span, 0.2)


class MoveRules(unittest.TestCase):
    """The branches of the 'moved' claim, on VehicleEvidence directly: a box that really travels earns it, a box that only looks like it does not."""

    def run_ev(self, xs, vehicle=lambda i: True, aux=CAR_AUX, n=None):
        ev = core.VehicleEvidence(10.0)           # a window that never earns by itself: only 'moved' can
        seq = []
        for i in range(n or len(xs)):
            ev.update(T0 + 0.1 * i, xs(i), 4.0, vehicle(i), aux if not callable(aux) else aux(i))
            seq.append(ev.moved)
        return seq

    def test_a_box_that_travels_fast_enough_for_two_updates_in_a_row_moves(self):
        self.assertTrue(self.run_ev(lambda i: 5.0 * 0.1 * i * 1.0 + 0.0, n=40)[-1])        # 5 m/s

    def test_a_box_slower_than_the_limit_does_not(self):
        self.assertFalse(any(self.run_ev(lambda i: 2.5 * 0.1 * i, n=60)))                   # 2.5 m/s: under MOVE_SPEED

    def test_one_jump_is_not_a_mover(self):
        # the centre is 8 m off for one reading (a cluster that changes shape): the speed test holds for one update, fewer than MOVE_HITS in a row
        xs = lambda i: 18.0 if i == 20 else 10.0
        self.assertFalse(any(self.run_ev(xs, n=45)))

    def test_it_has_to_read_as_a_vehicle_in_most_of_the_time(self):
        xs = lambda i: 5.0 * 0.1 * i
        self.assertFalse(any(self.run_ev(xs, vehicle=lambda i: i % 2 == 0, n=60)))          # 50 % < MOVE_SHARE (0.7)
        self.assertTrue(self.run_ev(xs, vehicle=lambda i: i % 5 != 0, n=60)[-1])            # 80 %

    def test_it_has_to_pass_the_shape_tests_in_half_of_the_time(self):
        xs = lambda i: 5.0 * 0.1 * i
        aux = lambda i: CAR_AUX if i % 3 == 0 else FOLIAGE_AUX                               # a third passes: under MOVE_OK (0.5)
        self.assertFalse(any(self.run_ev(xs, aux=aux, n=60)))
        aux = lambda i: CAR_AUX if i % 3 != 0 else FOLIAGE_AUX                               # two thirds
        self.assertTrue(self.run_ev(xs, aux=aux, n=60)[-1])


class TrackerGuards(unittest.TestCase):
    def test_a_nan_window_is_the_default_not_the_longest(self):
        self.assertEqual(core.Tracker(vehicle_evidence=True, evidence_seconds=float("nan")).evidence_seconds, 0.7)
        self.assertEqual(core.Tracker(vehicle_evidence=True, evidence_seconds=float("inf")).evidence_seconds, 0.7)

    def test_only_lidar_tracks_with_the_differentiated_velocity_are_judged(self):
        tr = core.Tracker(vehicle_evidence=True, velocity_source="zed_absolute")
        for i in range(12):
            tr.update("lidar", fixed(aux=FOLIAGE_AUX)(i, 0.1 * i), T0 + 0.1 * i, 0.0)
        self.assertEqual(tr.snapshot(T0 + 1.1, 0.0)[0]["cls"], "car", "no evidence is gathered with another velocity source: the class is shown as it is (foliage-like points or not)")
        self.assertIsNone(next(iter(tr.tracks.values())).ev)
        tr = core.Tracker(vehicle_evidence=True)
        for i in range(12):
            d = fixed()(i, 0.1 * i)[0]
            d.noisy = False
            tr.update("cam", [d], T0 + 0.1 * i, 0.0)
        self.assertIsNone(next(iter(tr.tracks.values())).ev)

    def test_a_vehicle_with_nothing_to_show_instead_is_not_drawn_while_unearned(self):
        tr, _ = run(fixed(aux=dict(FOLIAGE_AUX, alt=None)), 5)
        self.assertEqual(tr.snapshot(T0 + 0.4, 0.0), [])

    def test_a_box_the_detector_stops_calling_worth_showing_is_not_drawn_any_more(self):
        tr = core.Tracker(vehicle_evidence=True)
        alt = ("structure", 15.0, 4.3, 0.3, 1.8, 0.9)
        for i in range(30):
            tr.update("lidar", fixed(aux=dict(FOLIAGE_AUX, alt=alt if i < 6 else None))(i, 0.1 * i), T0 + 0.1 * i, 0.0)
        self.assertEqual(tr.snapshot(T0 + 2.9, 0.0), [])          # 'none' has the votes now, though a visible extent was seen before

    def test_the_visible_extent_is_smoothed_and_old_votes_fade(self):
        tr = core.Tracker(vehicle_evidence=True)
        alts = [("structure", 15.0, 4.0, 0.0, 2.0, 1.0)] * 10 + [("structure", 16.0, 4.0, 0.0, 3.0, 1.0)] * 2
        for i, a in enumerate(alts):
            tr.update("lidar", fixed(aux=dict(FOLIAGE_AUX, alt=a))(i, 0.1 * i), T0 + 0.1 * i, 0.0)
        st = next(iter(tr.tracks.values())).alt
        self.assertTrue(2.0 < st["l"] < 3.0, st)                      # gain 0.25: not the last reading, not the first
        self.assertTrue(0.0 < st["off"][0] < 1.0, st)
        a = [("structure", 15.0, 4.0, 0.0, 2.0, 1.0)] * 6 + [("structure", 15.0, 4.0, 1.0, 2.0, 1.0)] * 2        # the heading turns by 1 rad
        tr = core.Tracker(vehicle_evidence=True)
        for i, alt in enumerate(a):
            tr.update("lidar", fixed(aux=dict(FOLIAGE_AUX, alt=alt))(i, 0.1 * i), T0 + 0.1 * i, 0.0)
        st = next(iter(tr.tracks.values())).alt
        self.assertTrue(0.05 < math.atan2(st["s2"], st["c2"]) / 2 < 0.6, st)       # between the two, not at the last one
        for i in range(10, 80):                                         # 'tree' now: the old 'structure' votes have faded (0.9 per reading) and are dropped
            tr.update("lidar", fixed(aux=dict(FOLIAGE_AUX, alt=("tree", 15.0, 4.0, 0.0, 2.0, 1.0)))(i, 0.1 * i), T0 + 0.1 * i, 0.0)
        self.assertEqual(set(next(iter(tr.tracks.values())).alt["votes"]), {"tree"})

    def test_a_stale_alt_flag_does_not_keep_the_visible_extent_when_the_box_is_shown_as_unknown(self):
        tr = core.Tracker(vehicle_evidence=True, unconfirmed="unknown", miss_limit=3)
        alt = ("structure", 15.0, 4.3, 0.3, 1.8, 0.9)
        for i in range(14):
            tr.update("lidar", fixed(aux=dict(FOLIAGE_AUX, alt=alt))(i, 0.1 * i), T0 + 0.1 * i, 0.0)
        before = tr.snapshot(T0 + 1.3, 0.0)[0]
        self.assertEqual((before["cls"], before["l"]), ("structure", 1.8))
        # the camera has looked at the box in clear view without a detection (unconfirmed: unknown): it is now the grey 'unknown' box of the vehicle's own
        # size, and must not keep the 1.8 x 0.9 m extent of the alt box it was drawn as a moment ago
        next(iter(tr.tracks.values())).cam_miss = 5
        after = tr.snapshot(T0 + 1.3, 0.0)[0]
        self.assertEqual(after["cls"], "unknown")
        self.assertGreater(after["l"], 4.0, after)


class CameraAndFailure(unittest.TestCase):
    def test_a_camera_label_that_names_a_vehicle_needs_no_lidar_evidence(self):
        tr = core.Tracker(vehicle_evidence=True)
        tr.update("lidar", fixed()(0, 0.0), T0, 0.0)
        tr.update("lidar", fixed()(1, 0.1), T0 + 0.1, 0.0)
        tr.update("lidar", fixed()(2, 0.2), T0 + 0.2, 0.0)
        gid = next(iter(tr.tracks))
        self.assertEqual(tr.snapshot(T0 + 0.2, 0.0)[0]["cls"], "unknown")
        tr.apply_camera([(gid, "car", 0.9)], [], T0 + 0.2)
        self.assertEqual(tr.snapshot(T0 + 0.2, 0.0)[0]["cls"], "car")

    def test_a_camera_label_that_is_not_a_vehicle_does_not_help(self):
        tr = core.Tracker(vehicle_evidence=True)
        for i in range(3):
            tr.update("lidar", fixed()(i, 0.1 * i), T0 + 0.1 * i, 0.0)
        gid = next(iter(tr.tracks))
        tr.apply_camera([(gid, "pedestrian", 0.9)], [], T0 + 0.2)
        self.assertNotEqual(tr.snapshot(T0 + 0.2, 0.0)[0]["cls"], "car")

    def test_a_failure_inside_the_evidence_gives_the_old_behaviour_and_is_counted(self):
        tr, out = run(fixed(aux=5), 12)        # aux of the wrong type: aux.get fails
        self.assertEqual(out[-1], "car")
        self.assertGreater(tr.evidence_errors, 0)

    def test_camera_tracks_and_other_classes_are_untouched(self):
        tr = core.Tracker(vehicle_evidence=True)
        tr.update("cam", [core.Det(7, "car", 12.0, 2.0, 0.0, 4.5, 1.9, 1.5, 0.9, None, False)], T0, 0.0)
        tr.update("cam", [core.Det(7, "car", 12.0, 2.0, 0.0, 4.5, 1.9, 1.5, 0.9, None, False)], T0 + 0.1, 0.0)
        self.assertEqual(tr.snapshot(T0 + 0.1, 0.0)[0]["cls"], "car")
        _, out = run(fixed(cls="pedestrian", size=(0.6, 0.6, 1.7), aux=None), 12)
        self.assertEqual(out[-1], "pedestrian")

    def test_a_bad_window_value_is_clamped(self):
        for v in (float("nan"), -3.0, 1e9):
            tr = core.Tracker(vehicle_evidence=True, evidence_seconds=v)
            self.assertTrue(0.2 <= tr.evidence_seconds <= 10.0, v)


class DetectorEvidence(unittest.TestCase):
    MOUNT = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])

    def detect(self, boxes, cfg=None, seed=1):
        xyz = lidar_sim.mid360_frame(boxes, self.MOUNT, n=20000, seed=seed)
        p = core.process_cloud(xyz, self.MOUNT, max_points=100000, voxel=0.0)
        return lo.detect(p, cfg or lo.LidarCfg(origin=(-0.2, 0.0)))

    def nearest_vehicle(self, dets, x, y):
        v = [d for d in dets if d.cls in lo.VEHICLES]
        return min(v, key=lambda d: math.hypot(d.x - x, d.y - y)) if v else None

    def test_a_vehicle_detection_carries_what_the_cluster_looked_like(self):
        ds = [self.nearest_vehicle(self.detect([(12.0, 3.5, 0.0, 4.6, 1.9, 1.5)], seed=k), 12.0, 3.5) for k in (1, 2, 3, 4)]
        self.assertTrue(all(d is not None for d in ds))
        d = max(ds, key=lambda q: q.aux["gap"])      # a stray fragment of the car itself can touch the box in one frame (gap 0): look at the best of four
        a = d.aux
        self.assertEqual(set(a), {"vl", "vw", "n", "planar", "sca", "gap", "edge", "hmin", "alt"})
        self.assertGreaterEqual(a["planar"], 0.9)          # flat faces
        self.assertEqual(a["gap"], 3.0)                    # nothing around it
        self.assertEqual(a["edge"], 0)
        self.assertLessEqual(a["vw"], 2.2)

    def test_a_neighbour_close_to_the_box_shrinks_the_gap(self):
        ds = [self.nearest_vehicle(self.detect([(12.0, 3.5, 0.0, 4.6, 1.9, 1.5), (12.0, 5.8, 0.0, 6.0, 0.4, 2.6)], seed=k), 12.0, 3.5) for k in (1, 2, 3)]   # a wall 0.7 m beside it
        self.assertTrue(all(d is not None for d in ds))
        self.assertTrue(all(d.aux["gap"] < 1.5 for d in ds), [d.aux["gap"] for d in ds])   # (a free-standing car: 3.0)

    def test_foliage_reads_as_scattering_and_not_planar(self):
        rng = np.random.default_rng(5)
        boxes = [(12.0, 4.0, 0.0, 0.3, 0.3, 2.2)]
        while len(boxes) < 41:
            q = rng.uniform(-1, 1, 3)
            if (q ** 2).sum() <= 1:
                s = rng.uniform(0.3, 0.55)
                boxes.append((12.0 + q[0] * 1.2, 4.0 + q[1] * 1.2, float(rng.uniform(0, math.pi)), s, s, s, 2.0 + q[2] * 1.5 - s / 2))
        dets = self.detect(boxes, lo.LidarCfg(origin=(-0.2, 0.0), veto=False, kinds=False))     # without the gate / kinds the blob is named a vehicle: its aux must say foliage
        v = self.nearest_vehicle(dets, 12.0, 4.0)
        if v is not None:
            self.assertFalse(v.aux["planar"] >= core.VehicleEvidence.PLANAR_MIN or v.aux["sca"] <= core.VehicleEvidence.SCATTER_MAX, v.aux)

    def test_the_aux_can_be_switched_off_and_non_vehicles_have_none(self):
        boxes = [(12.0, 3.5, 0.0, 4.6, 1.9, 1.5), (8.0, -3.0, 0.0, 0.6, 0.6, 1.75)]
        dets = self.detect(boxes)
        self.assertTrue(all(d.aux is None for d in dets if d.cls not in lo.VEHICLES))
        off = self.detect(boxes, lo.LidarCfg(origin=(-0.2, 0.0), aux=False))
        self.assertTrue(all(d.aux is None for d in off))
        self.assertTrue(any(d.cls in lo.VEHICLES for d in off))     # the detections themselves do not change
        same = [(d.cls, round(d.x, 3), round(d.y, 3)) for d in dets] == [(d.cls, round(d.x, 3), round(d.y, 3)) for d in off]
        self.assertTrue(same)

    def test_a_cluster_at_the_range_limit_is_marked(self):
        cfg = lo.LidarCfg(origin=(-0.2, 0.0), max_range=20.0)
        d = self.nearest_vehicle(self.detect([(21.5, 3.0, 0.0, 4.6, 1.9, 1.5)], cfg), 20.0, 3.0)     # its near face is at 19.2 m, the cloud is cut at 20 m
        self.assertIsNotNone(d)
        self.assertEqual(d.aux["edge"], 1)
        d = self.nearest_vehicle(self.detect([(12.0, 3.0, 0.0, 4.6, 1.9, 1.5)], cfg), 12.0, 3.0)
        self.assertEqual(d.aux["edge"], 0)


class SimulatedScenes(unittest.TestCase):
    """The whole chain (detector, tracker with evidence) on ray-cast scenes."""

    MOUNT = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])

    def play(self, world, vehicle, ego=5.0, frames=30, evidence=True):
        cfg = lo.LidarCfg(origin=(-0.2, 0.0))
        tr = core.Tracker(vehicle_evidence=evidence)
        out = []
        for f in range(frames):
            t = 0.1 * f
            ex = ego * t
            boxes = [(b[0] - ex, *b[1:]) for b in world]
            if vehicle:
                x, y, yaw, l, w, h = vehicle(t)
                boxes.append((x - ex, y, yaw, l, w, h))
            p = core.process_cloud(lidar_sim.mid360_frame(boxes, self.MOUNT, n=20000, seed=f), self.MOUNT, max_points=100000, voxel=0.0)
            tr.update("lidar", lo.detect(p, cfg), T0 + t, ego)
            out.append(tr.snapshot(T0 + t, ego))
        return out

    def vehicles(self, snaps):
        return [sum(o["cls"] in core.Tracker.CLASS_VEHICLES for o in s) for s in snaps]

    def test_a_simulated_parked_car_is_drawn_as_a_car_within_about_two_seconds(self):
        snaps = self.play([], lambda t: (22.0, 3.5, 0.0, 4.6, 1.9, 1.5))
        n = self.vehicles(snaps)
        first = next((i for i, k in enumerate(n) if k), None)
        self.assertIsNotNone(first)
        self.assertLessEqual(first, 20, n)

    def test_a_simulated_moving_car_is_a_car_within_about_a_second_and_a_half(self):
        snaps = self.play([], lambda t: (20.0 + 9.0 * t, 3.5, 0.0, 4.6, 1.9, 1.5))
        n = self.vehicles(snaps)
        self.assertLessEqual(next(i for i, k in enumerate(n) if k), 16, n)

    def test_a_wall_and_a_tree_without_a_vehicle_stay_free_of_vehicle_boxes(self):
        rng = np.random.default_rng(2)
        tree = [(18.0, 5.0, 0.0, 0.3, 0.3, 2.2)]
        while len(tree) < 41:
            q = rng.uniform(-1, 1, 3)
            if (q ** 2).sum() <= 1:
                s = rng.uniform(0.3, 0.55)
                tree.append((18.0 + q[0], 5.0 + q[1], float(rng.uniform(0, math.pi)), s, s, s, 2.0 + q[2] * 1.5 - s / 2))
        world = [(20.0, 6.5, 0.0, 12.0, 0.4, 3.0), (14.0, -5.0, 0.0, 4.5, 1.2, 1.3), (30.0, -5.5, 0.0, 8.0, 1.0, 1.4)] + tree
        base = self.vehicles(self.play(world, None, evidence=False))
        got = self.vehicles(self.play(world, None, evidence=True))
        # the car-sized hedge is a flat box of the size of a car: nothing in one scan's geometry (and nothing here) tells it from a parked car, so only fewer of them
        # are shown, and only later (the tree and the 12 m wall were named vehicles by the old code at times)
        self.assertGreater(sum(base), 1.25 * sum(got), (base, got))


class NodeWiring(unittest.TestCase):
    """The node reads the two settings, never stops on a bad value, hands the evidence flag to the tracker, and the whole chain works on a fake clock."""

    class Recorder:
        has_clients = True

        def __init__(self, *a, **k):
            self.clients = [object()]
            self.texts = []

        def start(self):
            pass

        def stop(self):
            pass

        def broadcast(self, text):
            self.texts.append(text)

    def node(self, clock=None, **kw):
        import socket
        from types import SimpleNamespace as NS
        from unittest import mock
        import ros_stubs
        ros_stubs.install()
        import ros2_bridge
        s = socket.socket()
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": port, "ui_port": 0, "lidar.ground_check_period": 0.0, "ego.fixed_speed": 5.0, **kw}
        if clock is not None:
            for name, val in (("time", NS(time=lambda: clock[0], monotonic=lambda: clock[0], perf_counter=__import__("time").perf_counter, sleep=lambda s_: None)),
                              ("FeedServer", self.Recorder)):
                p = mock.patch.object(ros2_bridge, name, val)
                p.start()
                self.addCleanup(p.stop)
        node = ros2_bridge.Bridge()
        self.addCleanup(node.server.stop)
        return node

    def test_defaults_and_the_off_switch(self):
        n = self.node()
        self.assertTrue(n.tracker.vehicle_evidence)
        self.assertEqual(n.tracker.evidence_seconds, 0.7)
        n = self.node(**{"lidar_objects.vehicle_evidence_time": False, "lidar_objects.vehicle_evidence_seconds": 2.5})
        self.assertFalse(n.tracker.vehicle_evidence)
        self.assertEqual(n.tracker.evidence_seconds, 2.5)
        n = self.node(**{"lidar_objects.enabled": False})
        self.assertFalse(n.tracker.vehicle_evidence)

    def test_a_bad_value_never_stops_the_node(self):
        nan = float("nan")
        for bad in ("maybe", 1, [True], nan):
            n = self.node(**{"lidar_objects.vehicle_evidence_time": bad})
            self.assertTrue(n.tracker.vehicle_evidence, bad)                    # the default (on) is used ...
            self.assertTrue([m for lvl, m in n.get_logger().lines if lvl == "error" and "vehicle_evidence_time" in m], bad)   # ... and the log says so
        for bad in ("slow", 0.0, 0.19, 10.1, -1.0, nan, True, [1.2], 1e9):
            n = self.node(**{"lidar_objects.vehicle_evidence_seconds": bad})
            self.assertEqual(n.tracker.evidence_seconds, 0.7, bad)
            self.assertTrue([m for lvl, m in n.get_logger().lines if lvl == "error" and "vehicle_evidence_seconds" in m], bad)

    def test_the_settings_are_known_and_documented(self):
        import ros2_bridge
        for k in ("lidar_objects.vehicle_evidence_time", "lidar_objects.vehicle_evidence_seconds"):
            self.assertIn(k, ros2_bridge.KNOWN_SETTINGS)
            with open(os.path.join(HERE, "..", "bridge_params.yaml"), encoding="utf-8") as f:
                self.assertIn(k.split(".")[1] + ":", f.read())

    def drive(self, node, clock, cb, tick, boxes_at, frames=30, ego=5.0):
        from test_node import livox_msg
        mount = node.lidar_mount
        out = []
        for f in range(frames):
            clock[0] = 1000.0 + 0.1 * f
            xyz = lidar_sim.mid360_frame([(b[0] - ego * 0.1 * f, *b[1:]) for b in boxes_at(0.1 * f)], mount, n=20000, seed=f)
            cb(livox_msg(xyz, stamp=clock[0]))
            clock[0] += 0.05
            n0 = len(node.server.texts)
            tick()
            import json
            out.append(json.loads(node.server.texts[-1])["objects"] if len(node.server.texts) > n0 else [])
        return out

    def test_a_parked_car_through_the_node_is_unknown_then_a_car_and_off_means_a_car_at_once(self):
        # the grey gate (tracker.grey_gate, on by default) holds the interim grey box back for a few frames: the interim 'unknown' is only checked with it off
        for flag, late, grey in ((True, True, False), (True, True, True), (False, False, True)):
            clock = [1000.0]
            node = self.node(clock, **{"lidar_objects.vehicle_evidence_time": flag, "tracker.grey_gate": grey, "lidar.mount": [-0.2, 0.0, 0.6, 0.0, 0.0, 0.0]})
            cb = {t: c for _, t, c, _ in node.subs}["/livox/lidar"]
            tick = [c for p, c in node.timers if abs(p - 0.1) < 1e-9][0]
            out = self.drive(node, clock, cb, tick, lambda t: [(22.0, 3.5, 0.0, 4.6, 1.9, 1.5)])
            seen = [next((o["cls"] for o in objs if abs(o["y"] - 3.5) < 1.5), None) for objs in out]
            first_car = next((i for i, c in enumerate(seen) if c == "car"), None)
            self.assertIsNotNone(first_car, seen)
            if late:
                self.assertGreaterEqual(first_car, 4, seen)       # not at once (two readings come before the box is first seen)
                self.assertLessEqual(first_car, 12, seen)         # but within 1.2 s
                if not grey:
                    self.assertIn("unknown", seen[:first_car])
                self.assertFalse({"car", "suv", "van", "truck", "bus"} & set(seen[:first_car]), seen)       # nothing is drawn as a vehicle before the claim is earned
            else:
                self.assertLessEqual(first_car, 6, seen)

    def test_a_box_beside_a_published_outline_never_earns_the_claim_through_the_node(self):
        results = {}
        for name, dist in (("near", 0.8), ("far", 6.0), ("none", None)):
            clock = [1000.0]
            node = self.node(clock, **{"lidar.mount": [-0.2, 0.0, 0.6, 0.0, 0.0, 0.0]})
            self.assertTrue(node.structs_on and node.veh_evidence)
            calls = []
            node._structs.outline_distance = lambda x, y, dist=dist: calls.append((x, y)) or dist     # what the structures layer would say of the box
            cb = {t: c for _, t, c, _ in node.subs}["/livox/lidar"]
            tick = [c for p, c in node.timers if abs(p - 0.1) < 1e-9][0]
            out = self.drive(node, clock, cb, tick, lambda t: [(22.0, 3.5, 0.0, 4.6, 1.9, 1.5)], frames=30)
            seen = [next((o["cls"] for o in objs if abs(o["y"] - 3.5) < 1.5), None) for objs in out]
            self.assertTrue(calls, name)                       # the outline distance is asked for the vehicle-class boxes
            results[name] = seen
        self.assertNotIn("car", results["near"])               # on a facade: never a vehicle (OUTLINE_MIN 1.5 m) ...
        self.assertIn("car", results["far"])                   # ... and a car 6 m from it is one
        self.assertIn("car", results["none"])

    def test_the_outline_distance_is_written_into_the_aux_of_vehicle_class_boxes_only(self):
        from types import SimpleNamespace as NS
        import ros_stubs
        ros_stubs.install()
        import ros2_bridge
        stub = NS(_structs=NS(outline_distance=lambda x, y: 0.5))
        car = core.Det(-1, "car", 10.0, 3.0, 0.0, 4.6, 1.9, 1.5, 0.6, None, True, dict(CAR_AUX))
        tree = core.Det(-1, "tree", 10.0, 3.0, 0.0, 2.0, 2.0, 3.0, 0.6, None, True, dict(CAR_AUX))
        none = core.Det(-1, "car", 10.0, 3.0, 0.0, 4.6, 1.9, 1.5, 0.6, None, True, None)
        ros2_bridge.Bridge._tag_outline_distance(stub, [car, tree, none])
        self.assertEqual(car.aux["outline"], 0.5)
        self.assertNotIn("outline", tree.aux)
        self.assertIsNone(none.aux)
        ros2_bridge.Bridge._tag_outline_distance(NS(_structs=NS(outline_distance=lambda x, y: 1 / 0)), [car])      # never raises


class UnearnedTrackIsDrawnAsWhatWasSeen(unittest.TestCase):
    """Until a vehicle class is earned the track is drawn as the box of what was SEEN with its honest kind (aux["alt"] = (class, cx, cy, heading, l, w)),
    not as a completed nominal-size vehicle; nothing at all when the detector says it is not worth showing."""

    ALT = ("tree", 15.0, 4.3, 0.3, 1.8, 0.9)

    def snap(self, aux, n=14):   # a track drawn as tree / bush waits for the foliage tidy's minimum of detections (12), as every other tree box
        tr, _ = run(fixed(aux=aux), n)
        return tr.snapshot(T0 + 0.1 * (n - 1), 0.0)

    def test_a_visible_extent_box_with_its_kind_is_drawn_not_the_nominal_vehicle_box(self):
        out = self.snap(dict(FOLIAGE_AUX, alt=self.ALT))
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0]["cls"], "tree")
        self.assertAlmostEqual(out[0]["l"], 1.8, delta=0.05)
        self.assertAlmostEqual(out[0]["w"], 0.9, delta=0.05)
        self.assertAlmostEqual(out[0]["x"], 15.0, delta=0.15)       # the centre of the visible part, not of the 4.6 m vehicle box around it
        self.assertAlmostEqual(out[0]["y"], 4.3, delta=0.15)

    def test_without_an_alt_reading_the_old_grey_vehicle_sized_box_is_drawn(self):
        out = self.snap(dict(FOLIAGE_AUX))
        self.assertEqual([(o["cls"], o["l"]) for o in out], [("unknown", 4.6)])

    def test_a_box_the_detector_or_the_node_calls_not_worth_showing_is_not_drawn(self):
        self.assertEqual(self.snap(dict(FOLIAGE_AUX, alt=None)), [])

    def test_a_young_tree_shaped_box_waits_for_the_minimum_age_like_every_tree_box(self):
        self.assertEqual(self.snap(dict(FOLIAGE_AUX, alt=self.ALT), n=5), [])

    def test_the_vehicle_is_drawn_as_a_vehicle_once_earned_and_alt_is_ignored(self):
        tr, out = run(fixed(aux=dict(CAR_AUX, alt=self.ALT)), 20)
        snap = tr.snapshot(T0 + 1.9, 0.0)
        self.assertEqual((snap[0]["cls"], snap[0]["l"]), ("car", 4.6))

    def test_the_vehicle_evidence_off_never_uses_alt(self):
        tr, _ = run(fixed(aux=dict(FOLIAGE_AUX, alt=self.ALT)), 5, evidence=False)
        self.assertEqual(tr.snapshot(T0 + 0.4, 0.0)[0]["cls"], "car")


class FastWayAndNeutralReadings(unittest.TestCase):
    def test_flat_faces_with_a_clear_gap_earn_the_claim_within_half_a_second_foliage_does_not(self):
        _, flat = run(fixed(aux=CAR_AUX), 20)
        self.assertLessEqual(flat.index("car"), 6, flat)
        _, leafy = run(fixed(aux=FOLIAGE_AUX), 40)
        self.assertNotIn("car", leafy)

    def test_a_flicker_of_flat_readings_in_foliage_does_not_use_the_fast_way(self):
        mixed = lambda i: CAR_AUX if i % 3 == 0 else FOLIAGE_AUX      # every third reading looks flat: neither way may earn it
        _, out = run(fixed(aux=mixed), 40)
        self.assertNotIn("car", out)

    def test_readings_of_class_unknown_say_nothing_either_way(self):
        alt = lambda i: "car" if i % 2 == 0 else "unknown"           # the detector's own rules demote every other frame of a sparsely seen car
        _, out = run(fixed(cls=alt), 40)
        self.assertIn("car", out)
        old = core.VehicleEvidence.NEUTRAL
        try:
            core.VehicleEvidence.NEUTRAL = 0                          # shown to matter: counted as failed readings they keep the claim away
            _, out0 = run(fixed(cls=alt), 40)
        finally:
            core.VehicleEvidence.NEUTRAL = old
        self.assertNotIn("car", out0)


class AltVettedByTheNode(unittest.TestCase):
    """ros2_bridge.Bridge._vet_alt: the box an unearned vehicle is drawn as obeys the outline / crown rules of every other box."""

    def stub(self, struct_hits=(), crown_hits=()):
        from types import SimpleNamespace as NS
        hit = lambda xs: (lambda d: d.x in xs)
        return NS(structs_on=True, _struct_suppress=True, _structs=NS(suppresses=hit(struct_hits)),
                  crowns_on=True, _crown_suppress=True, _crowns=NS(suppresses=hit(crown_hits)))

    def run_vet(self, stub, dets):
        import ros_stubs
        ros_stubs.install()
        import ros2_bridge
        ros2_bridge.Bridge._vet_alt(stub, dets)

    def det(self, x):
        return core.Det(-1, "car", x, 4.0, 0.0, 4.6, 1.9, 1.5, 0.6, None, True, dict(FOLIAGE_AUX, alt=("tree", x, 4.0, 0.0, 1.8, 0.9)))

    def test_an_alt_box_on_an_outline_or_a_crown_is_dropped_the_others_stay(self):
        dets = [self.det(10.0), self.det(11.0), self.det(12.0)]
        self.run_vet(self.stub(struct_hits=(10.0,), crown_hits=(11.0,)), dets)
        self.assertEqual([d.aux["alt"] is None for d in dets], [True, True, False])

    def test_a_failure_inside_never_escapes(self):
        from types import SimpleNamespace as NS
        bad = NS(structs_on=True, _struct_suppress=True, _structs=NS(suppresses=lambda d: 1 / 0), crowns_on=False, _crown_suppress=False)
        self.run_vet(bad, [self.det(10.0)])


if __name__ == "__main__":
    unittest.main()
