"""Foliage tidy of the tracker (Tracker.foliage_tidy): synthetic trees as the LiDAR detector delivers them (boxes that grow, turn, split and vanish).

Every scene is a fixed thing on the ground seen from an ego that drives forward at EGO m/s; a detection is given in the ego frame at 10 Hz."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bridge_core as core  # noqa: E402

EGO = 1.5
T0 = 1000.0


def det(cls, wx, wy, l, w, t, axis=0.0, h=4.0, conf=1.0):
    """A LiDAR detection of a thing fixed at (wx, wy) in the world frame as the moving ego sees it at time t."""
    return core.Det(-1, cls, wx - EGO * t, wy, axis, l, w, h, conf, None, True)


def play(frames, boxes_at, tracker=None, snap_every=1):
    """boxes_at(i) -> [(cls, wx, wy, l, w[, axis])]; returns (tracker, [published objects per frame])."""
    tr = tracker or core.Tracker()
    out = []
    for i in range(frames):
        t = 0.1 * i
        tr.update("lidar", [det(b[0], b[1], b[2], b[3], b[4], t, *(b[5:6] or (0.0,))) for b in boxes_at(i)], T0 + t, EGO)
        if i % snap_every == 0:
            out.append(tr.snapshot(T0 + t, EGO))
    return tr, out


def trees(snap):
    return [o for o in snap if o["cls"] in ("tree", "bush")]


def world_x(o, i):
    return o["x"] + EGO * 0.1 * i


class FoliageTidy(unittest.TestCase):
    def test_a_tree_seen_as_boxes_of_alternating_size_and_shape_is_one_id_with_a_steady_size(self):
        # one crown: a small round box one frame, a long box reaching to the side the next, its axis turning with it (the detector's min-area rectangle)
        def boxes(i):
            return [("tree", 20.0, 6.0, 4.0, 3.5, 0.0)] if i % 2 else [("tree", 23.4, 6.0, 9.5, 4.5, math.pi / 2)]
        tr, out = play(100, boxes)
        ids = {o["id"] for s in out for o in trees(s)}
        self.assertEqual(len(ids), 1, ids)
        late = [trees(s)[0] for s in out[40:]]
        area = np.array([o["l"] * o["w"] for o in late])
        self.assertLess(float(np.max(np.abs(np.diff(area) / area[:-1]))), 0.05, "published area changes by more than 5 % between messages")
        self.assertLessEqual(max(max(o["l"], o["w"]) for o in late), 5.0 + 1e-6)

    def test_a_long_foliage_box_is_capped_around_its_centre(self):
        tr, out = play(60, lambda i: [("tree", 20.0, 6.0, 11.0, 3.0, 0.0)])
        o = trees(out[-1])[0]
        self.assertLessEqual(o["l"], 5.0 + 1e-6)
        self.assertAlmostEqual(world_x(o, 59), 20.0, delta=0.4)
        self.assertEqual(max(o["l"], o["w"]), o["l"])   # still long in the same direction

    def test_the_cap_is_a_setting_and_the_tidy_can_be_switched_off(self):
        tr, out = play(60, lambda i: [("tree", 20.0, 6.0, 11.0, 3.0, 0.0)], core.Tracker(foliage_max_size=4.0))
        self.assertLessEqual(trees(out[-1])[0]["l"], 4.0 + 1e-6)
        tr, out = play(60, lambda i: [("tree", 20.0, 6.0, 11.0, 3.0, 0.0)], core.Tracker(foliage_tidy=False))
        self.assertGreater(trees(out[-1])[0]["l"], 9.0)

    def test_a_tree_seen_for_a_moment_is_not_shown_but_a_pedestrian_is(self):
        for cls, shown in (("tree", False), ("bush", False), ("pedestrian", True), ("cone", True)):
            tr, out = play(25, lambda i: [(cls, 20.0, 6.0, 0.6 if shown else 3.0, 0.6 if shown else 3.0)] if i < 5 else [])
            self.assertEqual(any(o["cls"] == cls for s in out for o in s), shown, cls)

    def test_a_tree_the_detector_loses_for_three_seconds_comes_back_as_the_same_id(self):
        tr, out = play(75, lambda i: [("tree", 20.0, 6.0, 4.0, 3.5, 0.0)] if not 30 <= i < 60 else [])
        ids = [o["id"] for s in out for o in trees(s)]
        self.assertEqual(len(set(ids)), 1, set(ids))
        self.assertTrue(all(len(trees(s)) == 1 for s in out[12:]), "it also stays on screen while nobody sees it")

    def test_a_tree_that_stays_lost_goes_away(self):
        tr, out = play(120, lambda i: [("tree", 20.0, 6.0, 4.0, 3.5, 0.0)] if i < 30 else [])
        self.assertEqual(len(trees(out[-1])), 0)

    def test_two_tracks_on_one_crown_become_one(self):
        # a small box is tracked alone first, then a big box of the same crown appears and the small one goes on being detected
        def boxes(i):
            return [("tree", 20.3, 6.0, 2.0, 2.0, 0.0)] + ([("tree", 20.0, 6.0, 5.0, 4.5, 0.0)] if i >= 20 else [])
        tr, out = play(80, boxes)
        self.assertEqual(len(tr.tracks), 1, [(k.gid, k.l, k.w) for k in tr.tracks.values()])
        self.assertEqual(len(trees(out[-1])), 1)

    def test_neighbouring_crowns_are_not_merged(self):
        tr, out = play(80, lambda i: [("tree", 20.0, 6.0, 3.0, 3.0, 0.0), ("tree", 24.0, 6.0, 3.0, 3.0, 0.0)])
        self.assertEqual(len(trees(out[-1])), 2)

    def test_a_crown_that_comes_as_one_box_or_as_two_halves_is_one_id(self):
        def boxes(i):
            return [("tree", 20.0, 6.0, 8.0, 4.0, 0.0)] if i < 10 or i % 2 == 0 else [("tree", 18.0, 6.0, 4.0, 4.0, 0.0), ("tree", 22.0, 6.0, 4.0, 4.0, 0.0)]
        tr, out = play(100, boxes)
        ids = {o["id"] for s in out for o in trees(s)}
        self.assertEqual(len(ids), 1, ids)
        self.assertEqual(max(len(trees(s)) for s in out), 1, "never two boxes on one crown")

    def test_the_message_limit_keeps_people_cones_and_vehicles(self):
        keep = [("pedestrian", 12.0, -3.0, 0.6, 0.6), ("pedestrian", 14.0, 3.0, 0.6, 0.6), ("cone", 10.0, 2.0, 0.3, 0.3), ("car", 30.0, -4.0, 4.6, 1.9)]
        many = [("tree", 15.0 + 7.0 * (k % 20), -40.0 + 4.0 * (k // 20) * 4.0 + 3.0 * (k % 3), 2.5, 2.5) for k in range(200)]
        tr, out = play(25, lambda i: keep + many)      # the default limit
        self.assertLessEqual(len(out[-1]), 150)
        self.assertEqual(sorted(o["cls"] for o in out[-1] if o["cls"] != "tree"), ["car", "cone", "pedestrian", "pedestrian"])
        tr = core.Tracker(max_objects=60)
        tr, out = play(25, lambda i: keep + many, tr)
        final = out[-1]
        self.assertEqual(len(final), 60)
        got = sorted(o["cls"] for o in final)
        for cls, n in (("pedestrian", 2), ("cone", 1), ("car", 1)):
            self.assertEqual(got.count(cls), n, got)
        tr, out = play(25, lambda i: keep + many, core.Tracker(max_objects=0))
        self.assertGreater(len(out[-1]), 150, "0 = no limit")

    def test_an_old_tree_is_not_renamed_by_a_long_run_of_structure_readings(self):
        tr, out = play(130, lambda i: [("tree" if i < 60 else "structure", 20.0, 6.0, 3.0, 3.0, 0.0)] if i < 100 else [("tree", 20.0, 6.0, 3.0, 3.0, 0.0)])
        names = [o["cls"] for s in out[20:] for o in s]
        self.assertEqual(set(names), {"tree"}, set(names))

    def test_a_young_track_still_changes_its_class_quickly(self):
        tr, out = play(25, lambda i: [("tree" if i < 4 else "structure", 20.0, 6.0, 3.0, 6.0, 0.0)])
        self.assertEqual(out[-1][0]["cls"], "structure")

    def test_a_vehicle_track_is_not_touched(self):
        # the tidy looks at trees and bushes only: a car-sized box is not capped, absorbed, held back or kept longer
        tr, out = play(40, lambda i: [("truck", 20.0, 6.0, 8.5, 2.5, 0.0, 3.3)] if i < 20 else [])
        self.assertEqual([o["cls"] for o in out[5]], ["truck"])
        self.assertAlmostEqual(out[5][0]["l"], 8.5, delta=0.2)
        self.assertEqual(out[-1], [], "a vehicle track is not coasted")

    def test_a_failure_inside_the_tidy_does_not_stop_the_tracker(self):
        tr = core.Tracker()

        def boom():
            raise RuntimeError("boom")
        tr._merge_nested_foliage = boom
        tr, out = play(40, lambda i: [("tree", 20.0, 6.0, 4.0, 4.0, 0.0), ("pedestrian", 12.0, 2.0, 0.6, 0.6)], tr)
        self.assertEqual(sorted(o["cls"] for o in out[-1]), ["pedestrian", "tree"])
        self.assertFalse(tr.foliage_tidy, "after a failure the tidy stays off (the tracker runs as before)")

    def crown(self, i=7, x=20.0, y=6.0, l=8.0, w=7.0, h=5.0):
        return core.Det(i, "tree", x, y, 0.3, l, w, h, 1.0, None, noisy=True, fixed=True)

    def test_a_crown_of_the_crown_map_is_not_cut_again_by_the_trackers_cap(self):
        # crowns.max_side is the crown's own limit: a crown that the map made 8 m long is published 8 m long, a per-frame tree box of 8 m is cut to the cap
        tr = core.Tracker()
        for k in range(30):
            tr.update("lidar", [self.crown(), core.Det(-1, "tree", 40.0, -6.0, 0.0, 8.0, 7.0, 5.0, 1.0, None, True)], T0 + 0.1 * k, 0.0)
        out = {round(o["x"]): o for o in tr.snapshot(T0 + 2.9, 0.0)}
        self.assertEqual((out[20]["l"], out[20]["w"]), (8.0, 7.0))
        self.assertLessEqual(max(out[40]["l"], out[40]["w"]), tr.FOL_CAP + 1e-6)

    def test_a_crown_track_that_still_has_the_size_of_the_per_frame_box_it_took_over_is_cut_to_the_crowns_own_size(self):
        tr = core.Tracker()
        for k in range(15):
            tr.update("lidar", [self.crown(l=3.0, w=3.0)], T0 + 0.1 * k, 0.0)
        track = next(iter(tr.tracks.values()))
        track.l, track.w = 12.0, 9.0                      # (a frame in which the tracker kept the old size of a long per-frame box)
        out = tr.snapshot(T0 + 1.4, 0.0)[0]
        self.assertEqual((out["l"], out["w"]), (5.0, 5.0))

    def test_two_overlapping_crowns_are_both_kept(self):
        tr = core.Tracker()
        for k in range(30):
            tr.update("lidar", [self.crown(7, 20.0, 6.0, 4.0, 3.5), self.crown(8, 20.3, 6.0, 3.0, 2.6)], T0 + 0.1 * k, 0.0)
        self.assertEqual(sorted(t.fixed for t in tr.tracks.values()), [True, True])
        tr = core.Tracker()      # ... while a per-frame box on a crown is merged away
        for k in range(30):
            tr.update("lidar", [self.crown(7, 20.0, 6.0, 4.0, 3.5), core.Det(-1, "tree", 20.3, 6.0, 0.0, 3.0, 2.6, 4.0, 1.0, None, True)], T0 + 0.1 * k, 0.0)
        self.assertEqual([t.fixed for t in tr.tracks.values()], [True])

    def test_the_message_limit_holds_with_the_tidy_switched_off_too(self):
        many = [("pedestrian", 10.0 + (k % 10) * 3.0, -20.0 + 2.5 * (k // 10), 0.6, 0.6) for k in range(40)]
        _, out = play(8, lambda i: many, core.Tracker(foliage_tidy=False, max_objects=10))
        self.assertEqual(len(out[-1]), 10)
        _, out = play(8, lambda i: many, core.Tracker(foliage_tidy=False, max_objects=0))
        self.assertEqual(len(out[-1]), 40)

    def test_a_failure_of_the_tidy_is_counted_and_a_failure_of_the_limit_does_not_switch_it_off(self):
        tr = core.Tracker(max_objects=5)
        self.assertEqual(tr.tidy_errors, 0)

        def boom(*a):
            raise RuntimeError("boom")
        tr._limit = boom
        many = [("pedestrian", 10.0 + (k % 10) * 3.0, -20.0 + 2.5 * (k // 10), 0.6, 0.6) for k in range(20)]
        tr, out = play(8, lambda i: many, tr)
        self.assertEqual(len(out[-1]), 20, "the message goes out whole")
        self.assertGreater(tr.tidy_errors, 0)
        self.assertTrue(tr.foliage_tidy)
        tr = core.Tracker()
        tr._merge_nested_foliage = boom
        play(5, lambda i: [("tree", 20.0, 6.0, 4.0, 4.0, 0.0)], tr)
        self.assertEqual(tr.tidy_errors, 1)
        self.assertFalse(tr.foliage_tidy)

    def test_the_node_reports_a_failure_of_the_tidy_once(self):
        from types import SimpleNamespace as NS
        import ros_stubs
        ros_stubs.install()
        import ros2_bridge
        lines = []
        node = NS(tracker=NS(tidy_errors=0, foliage_tidy=True), _tidy_errors=0, _throttle=lambda key, every: True,
                  get_logger=lambda: NS(error=lines.append))
        ros2_bridge.Bridge._report_tidy_errors(node)
        self.assertEqual(lines, [])
        node.tracker.tidy_errors, node.tracker.foliage_tidy = 1, False
        ros2_bridge.Bridge._report_tidy_errors(node)
        ros2_bridge.Bridge._report_tidy_errors(node)             # the same count: not reported again
        self.assertEqual(len(lines), 1)
        self.assertIn("foliage tidy", lines[0])
        self.assertIn("switched off", lines[0])

    def test_a_person_the_camera_has_named_is_not_hidden_inside_a_crown_box(self):
        def drive(label):
            tr = core.Tracker()
            for k in range(40):
                tr.update("lidar", [core.Det(-1, "tree", 12.0, 0.0, 0.0, 4.5, 4.0, 4.0, 1.0, None, True),
                                    core.Det(-1, "pedestrian", 12.5, 0.3, 0.0, 0.6, 0.6, 1.7, 1.0, None, True)], T0 + 0.1 * k, 0.0)
            ped = next(t for t in tr.tracks.values() if t.cls == "pedestrian")
            if label:
                tr.apply_camera([(ped.gid, label, 0.95)], [], T0 + 3.9)
            return sorted(o["cls"] for o in tr.snapshot(T0 + 3.9, 0.0))
        self.assertEqual(drive(None), ["tree"], "a LiDAR-only small box inside a bigger one is a duplicate of it (the old rule, unchanged)")
        self.assertEqual(drive("pedestrian"), ["pedestrian", "tree"])
        self.assertEqual(drive("bicycle"), ["bicycle", "tree"])
        self.assertEqual(drive("car"), ["tree"], "only the camera's person / two-wheeler / cone families are exempt")


if __name__ == "__main__":
    unittest.main()
