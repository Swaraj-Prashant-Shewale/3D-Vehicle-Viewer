import math
import os
import sys
import unittest
from types import SimpleNamespace as NS

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import bridge_core as core  # noqa: E402
import camera_fusion as cf  # noqa: E402
from camera_geometry import CameraModel, Intrinsics, box_corners, iou, overlap_frac  # noqa: E402

K = Intrinsics(1000.0, 1000.0, 960.0, 600.0, 1920, 1200)


def cam(mount=(0.0, 0.0, 1.0, 0.0, 0.0, 0.0)):
    return CameraModel(K, core.Mount.from_list(mount))


def det_for(model, name, x, y, yaw, l, w, h, shrink=0.9, score=0.8):
    """What a perfect detector would draw around a box: the projected rectangle, a little tighter."""
    pr = model.project_box(box_corners(x, y, yaw, l, w, h))
    x1, y1, x2, y2 = pr.box
    cx, cy, hw, hh = (x1 + x2) / 2, (y1 + y2) / 2, (x2 - x1) / 2 * shrink, (y2 - y1) / 2 * shrink
    return cf.Det2D(name, score, (cx - hw, cy - hh, cx + hw, cy + hh))


class Geometry(unittest.TestCase):
    def test_axes(self):
        uv, z = cam().project(np.array([[10, 0, 1.0], [10, 1.0, 1.0], [10, 0, 0.0], [10, 0, 2.0], [-5, 0, 1.0]]))
        self.assertTrue(np.allclose(uv[0], [960, 600]) and z[0] == 10)
        self.assertLess(uv[1][0], 960)  # left of the car = left in the image
        self.assertGreater(uv[2][1], 600)  # lower = lower
        self.assertLess(uv[3][1], 600)
        self.assertTrue(np.isnan(uv[4]).all())  # behind the camera

    def test_pitch_down_moves_horizon_up(self):
        uv, _ = cam((0, 0, 1.0, 0, 10, 0)).project(np.array([[10, 0, 1.0]]))
        self.assertLess(uv[0][1], 600)
        self.assertAlmostEqual(uv[0][1], 600 - 1000 * math.tan(math.radians(10)) + 0, delta=15)

    def test_yaw_left_moves_things_right(self):
        uv, _ = cam((0, 0, 1.0, 0, 0, 10)).project(np.array([[10, 0, 1.0]]))
        self.assertGreater(uv[0][0], 960)

    def test_mount_offset(self):
        uv, z = cam((2.0, 0.5, 1.0, 0, 0, 0)).project(np.array([[12.0, 0.5, 1.0]]))
        self.assertTrue(np.allclose(uv[0], [960, 600]) and abs(z[0] - 10) < 1e-9)

    def test_box_rectangle_matches_corners(self):
        m = cam()
        pr = m.project_box(box_corners(15, 0, 0, 4.6, 1.9, 1.5))
        uv, _ = m.project(box_corners(15, 0, 0, 4.6, 1.9, 1.5))
        self.assertAlmostEqual(pr.raw[0], uv[:, 0].min(), 6)
        self.assertAlmostEqual(pr.raw[3], uv[:, 1].max(), 6)
        self.assertAlmostEqual(pr.visible, 1.0)
        self.assertTrue(pr.inside)

    def test_behind_and_off_image(self):
        m = cam()
        self.assertIsNone(m.project_box(box_corners(-10, 0, 0, 4.6, 1.9, 1.5)))
        self.assertIsNone(m.project_box(box_corners(5, 40, 0, 4.6, 1.9, 1.5)))  # far to the left, outside the 88 deg view

    def test_box_crossing_the_near_plane_is_finite_and_partly_visible(self):
        pr = cam().project_box(box_corners(0.5, 0, 0, 4.6, 1.9, 1.5))  # the camera is inside the box's footprint
        self.assertIsNotNone(pr)
        self.assertTrue(all(math.isfinite(v) for v in pr.raw))
        self.assertLess(pr.visible, 0.5)

    def test_partly_outside(self):
        pr = cam().project_box(box_corners(6, 5.0, 0, 4.6, 1.9, 1.5))  # at the left edge
        self.assertIsNotNone(pr)
        self.assertTrue(0 < pr.visible < 1)

    def test_intrinsics(self):
        info = NS(k=[1000, 0, 960, 0, 1001, 600, 0, 0, 1], width=1920, height=1200)
        i = Intrinsics.from_camera_info(info)
        self.assertEqual((i.fx, i.fy, i.cx, i.cy), (1000, 1001, 960, 600))
        h = i.scaled(960, 600)
        self.assertEqual((h.fx, h.cx, h.width), (500, 480, 960))
        self.assertAlmostEqual(i.hfov_deg(), 87.0, delta=1.0)
        with self.assertRaises(ValueError):
            Intrinsics(0, 1, 1, 1, 10, 10)
        with self.assertRaises(ValueError):
            Intrinsics.from_camera_info(NS(k=[float("nan")] * 9, width=10, height=10))

    def test_rect_helpers(self):
        self.assertAlmostEqual(iou((0, 0, 10, 10), (0, 0, 10, 10)), 1.0)
        self.assertAlmostEqual(iou((0, 0, 10, 10), (5, 0, 15, 10)), 1 / 3)
        self.assertEqual(iou((0, 0, 1, 1), (2, 2, 3, 3)), 0.0)
        self.assertAlmostEqual(overlap_frac((0, 0, 10, 10), (0, 0, 5, 10)), 0.5)


class MergeClass(unittest.TestCase):
    def test_rules(self):
        m = core.merge_class
        self.assertEqual(m("suv", "car"), "suv")  # same kind: keep the LiDAR subtype
        self.assertEqual(m("truck", "car"), "truck")
        self.assertEqual(m("car", "truck"), "car")
        self.assertEqual(m("unknown", "car"), "car")
        self.assertEqual(m("unknown", "pedestrian"), "pedestrian")
        self.assertEqual(m("car", "pedestrian"), "pedestrian")  # different kind: the camera decides
        self.assertEqual(m("pedestrian", "car"), "car")
        self.assertEqual(m("car", "bicycle"), "bicycle")
        self.assertEqual(m("bicycle", "motorcycle"), "motorcycle")  # the LiDAR cannot tell these apart
        self.assertEqual(m("car", None), "car")
        # street furniture the camera names: it decides for a LiDAR box that has no kind of its own, and over a vehicle guess
        for lidar in ("unknown", "structure"):
            self.assertEqual(m(lidar, "bench"), "bench", lidar)
        for lidar in ("tree", "bush", "pole", "car", "truck", "pedestrian", "bicycle", "cone"):   # weak labels never overrule a kind the LiDAR knows
            for cam_cls in ("bench", "planter", "sign"):
                self.assertEqual(m(lidar, cam_cls), lidar, (lidar, cam_cls))
        self.assertEqual(m("unknown", "planter"), "planter")
        self.assertEqual(m("unknown", "sign"), "sign")
        self.assertEqual(m("bench", "bench"), "bench")
        # the camera's vehicle / person verdict still wins over a LiDAR structure or tree (it is a trained detector for those)
        self.assertEqual(m("structure", "truck"), "truck")
        self.assertEqual(m("tree", "pedestrian"), "pedestrian")


def S(gid, x, y, l=4.6, w=1.9, h=1.5, cls="car", yaw=0.0):
    return (gid, x, y, yaw, l, w, h, cls)


class Fusion(unittest.TestCase):
    def setUp(self):
        self.m = cam()

    def test_perfect_detections_label_everything(self):
        states = [S(1, 15, 0), S(2, 10, 5.0, 0.6, 0.6, 1.75, "unknown"), S(3, 30, -4)]
        dets = [det_for(self.m, "car", 15, 0, 0, 4.6, 1.9, 1.5), det_for(self.m, "person", 10, 5.0, 0, 0.6, 0.6, 1.75),
                det_for(self.m, "truck", 30, -4, 0, 4.6, 1.9, 1.5)]
        r = cf.fuse(states, dets, self.m)
        got = {g: c for g, c, _, _ in r.matches}
        self.assertEqual(got, {1: "car", 2: "pedestrian", 3: "truck"})
        self.assertEqual(r.seen_unmatched, [])

    def test_wall_has_no_detection_and_is_reported_unseen(self):
        r = cf.fuse([S(1, 12, 0, 8.0, 0.4, 2.5, "truck")], [], self.m)
        self.assertEqual(r.matches, [])
        self.assertEqual(r.seen_unmatched, [1])

    def test_small_and_far_and_hidden_objects_are_not_judged(self):
        far = S(1, 58, 0, 0.6, 0.6, 1.75, "pedestrian")  # about 30 px tall: below what the detector can see
        out = S(2, 8, 12.0)  # outside the picture
        behind = S(3, -10, 0)
        r = cf.fuse([far, out, behind], [], self.m)
        self.assertEqual(r.seen_unmatched, [])
        near, hidden = S(4, 8, 0, 8.0, 2.5, 3.3, "truck"), S(5, 25, 0)
        r = cf.fuse([near, hidden], [], self.m)
        self.assertEqual(r.seen_unmatched, [4])  # the car behind the truck is hidden, not 'missed'

    def test_low_scores_and_unrelated_boxes_do_not_match(self):
        states = [S(1, 15, 0)]
        weak = det_for(self.m, "car", 15, 0, 0, 4.6, 1.9, 1.5, score=0.2)
        elsewhere = det_for(self.m, "car", 15, 6.0, 0, 4.6, 1.9, 1.5)
        r = cf.fuse(states, [weak, elsewhere], self.m)
        self.assertEqual(r.matches, [])

    def test_person_rectangle_inside_a_car_is_not_a_match_for_the_car(self):
        # a car's LiDAR box and a pedestrian detection standing in front of it: IoU is small, nothing matches
        car = S(1, 20, 0)
        ped = det_for(self.m, "person", 14, 0.2, 0, 0.6, 0.6, 1.75)
        r = cf.fuse([car], [ped], self.m)
        self.assertEqual(r.matches, [])

    def test_one_to_one_best_score_wins(self):
        a, b = S(1, 15, 0.0), S(2, 15, 2.2)  # side by side
        d = [det_for(self.m, "car", 15, 0.0, 0, 4.6, 1.9, 1.5), det_for(self.m, "car", 15, 2.2, 0, 4.6, 1.9, 1.5)]
        r = cf.fuse([a, b], d, self.m)
        self.assertEqual(len(r.matches), 2)
        self.assertEqual(sorted(g for g, *_ in r.matches), [1, 2])

    def test_split_car_second_piece_shares_the_detection(self):
        whole = det_for(self.m, "car", 15, 0, 0, 4.6, 1.9, 1.5)
        front, rear = S(1, 16.5, 0, 1.6, 1.9, 1.5), S(2, 13.5, 0, 1.6, 1.9, 1.5)
        r = cf.fuse([front, rear], [whole], self.m)
        self.assertEqual(sorted(g for g, *_ in r.matches), [1, 2])

    def test_sharing_never_relabels_a_person_as_a_car(self):
        car = det_for(self.m, "car", 15, 0, 0, 4.6, 1.9, 1.5)
        ped = S(2, 14.5, 0.3, 0.6, 0.6, 1.75, "pedestrian")
        r = cf.fuse([S(1, 15, 0), ped], [car], self.m)
        self.assertEqual([g for g, *_ in r.matches], [1])

    def test_rider_and_bicycle_become_one(self):
        bike = det_for(self.m, "bicycle", 12, -2, math.pi / 2, 1.8, 0.6, 1.0, shrink=1.0)
        rider = det_for(self.m, "person", 12, -2, math.pi / 2, 0.6, 0.6, 1.8, shrink=1.0)
        # bring them into the shape a real image gives: the person's box above the bicycle's, overlapping it
        rider.box = (bike.box[0] + 5, bike.box[1] - 0.45 * (bike.box[3] - bike.box[1]), bike.box[2] - 5, bike.box[1] + 0.6 * (bike.box[3] - bike.box[1]))
        merged = cf.merge_riders([bike, rider], cf.FusionCfg())
        self.assertEqual([d.name for d in merged], ["bicycle"])
        self.assertLess(merged[0].box[1], bike.box[1])
        self.assertEqual(bike.box[1] > merged[0].box[1], True)  # the caller's detection is untouched
        # a pedestrian walking beside a parked bike is not a rider
        beside = cf.Det2D("person", 0.9, (bike.box[2] + 10, bike.box[1], bike.box[2] + 40, bike.box[3]))
        self.assertEqual(sorted(d.name for d in cf.merge_riders([bike, beside], cf.FusionCfg())), ["bicycle", "person"])

    def test_other_detector_classes_confirm_without_a_class(self):
        r = cf.fuse([S(1, 10, 3, 0.5, 0.5, 0.6, "unknown")], [det_for(self.m, "dog", 10, 3, 0, 0.5, 0.5, 0.6)], self.m)
        self.assertEqual([(g, c) for g, c, *_ in r.matches], [(1, None)])

    def test_bench_is_named_by_the_camera(self):
        r = cf.fuse([S(1, 10, 3, 1.6, 0.5, 0.8, "unknown")], [det_for(self.m, "bench", 10, 3, 0, 1.6, 0.5, 0.8)], self.m)
        self.assertEqual([(g, c) for g, c, *_ in r.matches], [(1, "bench")])
        r = cf.fuse([S(1, 12, 3, 1.0, 1.0, 1.0, "planter")], [det_for(self.m, "potted plant", 12, 3, 0, 1.0, 1.0, 1.0)], self.m)
        self.assertEqual([(g, c) for g, c, *_ in r.matches], [(1, "planter")])

    def test_mount_error_is_measured_and_corrected(self):
        truth = cam((0.0, 0.0, 1.0, 0.0, 3.0, 4.0))  # what the camera really does
        wrong = cam((0.0, 0.0, 1.0, 0.0, 0.0, 0.0))  # what the config says
        check = cf.MountCheck()
        rng = np.random.default_rng(1)
        for k in range(70):
            x, y = rng.uniform(8, 20), rng.uniform(-4, 4)
            r = cf.fuse([S(k % 8 + 1, x, y)], [det_for(truth, "car", x, y, 0, 4.6, 1.9, 1.5, shrink=1.0)], wrong)
            check.add(r.offsets)
        yaw, pitch = check.suggestion()
        self.assertAlmostEqual(yaw, 4.0, delta=0.7)
        self.assertAlmostEqual(pitch, 3.0, delta=0.7)
        self.assertIsNone(cf.MountCheck().suggestion())

    # ---- regressions found by the independent review
    def test_a_small_object_next_to_a_car_does_not_share_its_label(self):
        car = det_for(self.m, "car", 15, 0, 0, 4.6, 1.9, 1.5)
        bin_ = S(2, 14.0, 0.2, 0.8, 0.8, 1.0, "unknown")
        r = cf.fuse([S(1, 15, 0), bin_], [car], self.m)
        self.assertEqual([g for g, *_ in r.matches], [1])

    def test_loose_paired_track_is_not_called_undetected(self):
        truth, wrong = cam((0.0, 0.0, 1.0, 0.0, 0.0, 6.0)), cam()  # a 6 degree yaw error: IoU alone no longer matches
        r = cf.fuse([S(1, 15, 0)], [det_for(truth, "car", 15, 0, 0, 4.6, 1.9, 1.5, shrink=1.0)], wrong)
        self.assertEqual(r.matches, [])
        self.assertTrue(r.offsets)  # the pair was found for the mount check ...
        self.assertEqual(r.seen_unmatched, [])  # ... so the car is not reported as 'clearly visible but undetected'

    def test_faint_bicycle_on_a_pedestrian_is_not_a_rider(self):
        ped = det_for(self.m, "person", 10, 0, 0, 0.6, 0.6, 1.75, shrink=1.0, score=0.9)
        b = ped.box
        h = b[3] - b[1]
        bike = cf.Det2D("bicycle", 0.31, (b[0] - 2, b[1] + 0.45 * h, b[2] + 2, b[3]))
        merged = cf.merge_riders([ped, bike], cf.FusionCfg())
        self.assertEqual(sorted(d.name for d in merged), ["bicycle", "person"])
        bike.score = 0.8
        merged = cf.merge_riders([ped, bike], cf.FusionCfg())
        self.assertEqual([d.name for d in merged], ["bicycle"])
        self.assertAlmostEqual(merged[0].score, 0.8)  # min of the pair

    def test_one_object_seen_for_a_long_time_does_not_decide_the_mount_check(self):
        rad = math.radians
        check = cf.MountCheck()
        check.add([(0.0, 0.0, 1)] * 200)  # a lead car that sits on the axis and reads zero, frame after frame
        self.assertIsNone(check.suggestion())  # one object is not enough to say anything
        for gid in range(2, 7):
            check.add([(rad(3.0) + 0.0001 * i, 0.0, gid) for i in range(8)])
        self.assertAlmostEqual(check.suggestion()[0], 3.0, delta=0.2)  # five objects say +3; the long-lived one is one vote
        few = cf.MountCheck()
        for gid in (1, 2, 3):
            few.add([(rad(3.0), 0.0, gid)] * 10)
        self.assertIsNone(few.suggestion())  # three objects: still too few

    def test_long_boxes_are_not_used_for_the_mount_check(self):
        # a bus or truck seen in part has a box whose centre is not where its detection is: it is matched and labelled, but
        # says nothing about the mount
        truth, wrong = cam((0.0, 0.0, 1.0, 0.0, 0.0, 3.0)), cam((0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
        bus = cf.fuse([S(1, 20, 0, 11.5, 2.5, 3.3, "bus")], [det_for(truth, "bus", 20, 0, 0, 11.5, 2.5, 3.3, shrink=1.0)], wrong)
        self.assertEqual([c for _, c, *_ in bus.matches], ["bus"])
        self.assertEqual(bus.offsets, [])
        car = cf.fuse([S(1, 15, 0)], [det_for(truth, "car", 15, 0, 0, 4.6, 1.9, 1.5, shrink=1.0)], wrong)
        self.assertTrue(car.offsets)

    def test_mount_suggestion_is_right_on_a_wide_lens(self):
        wide = Intrinsics(480.0, 480.0, 480.0, 300.0, 960, 600)
        truth = CameraModel(wide, core.Mount.from_list([0, 0, 1.0, 0, 0, 5.0]))
        wrong = CameraModel(wide, core.Mount.from_list([0, 0, 1.0, 0, 0, 0.0]))
        check = cf.MountCheck(min_samples=1)
        for i, (x, y) in enumerate(((10, 6.0), (10, -6.0), (14, 8.0), (14, -8.0), (12, 0.0), (18, 3.0), (18, -3.0), (22, 5.0), (22, -5.0))):
            check.add(cf.fuse([S(i + 1, x, y)], [det_for(truth, "car", x, y, 0, 4.6, 1.9, 1.5, shrink=1.0)], wrong).offsets)
        # objects far off the axis read a degree or so high or low; the median over a spread of them is close
        self.assertAlmostEqual(check.suggestion()[0], 5.0, delta=0.7)


class TrackerWithCamera(unittest.TestCase):
    def feed(self, tr, n=6, cls_dets=(("car", 15.0, 0.0),), t0=0.0):
        t = t0
        for _ in range(n):
            dets = [core.Det(-1, c, x, y, 0.0, 4.6, 1.9, 1.5, noisy=True) for c, x, y in cls_dets]
            tr.update("lidar", dets, t, 0.0)
            t += 0.1
        return t

    def test_camera_class_overrides_and_survives(self):
        tr = core.Tracker()
        t = self.feed(tr, cls_dets=(("unknown", 15.0, 0.0),))
        gid = next(iter(tr.tracks))
        self.assertEqual(tr.snapshot(t, 0.0)[0]["cls"], "unknown")
        tr.apply_camera([(gid, "car", 0.8)], [], t)
        self.assertEqual(tr.snapshot(t, 0.0)[0]["cls"], "unknown")  # one weak match is not enough yet
        tr.apply_camera([(gid, "car", 0.8)], [], t + 0.1)
        self.assertEqual(tr.snapshot(t + 0.1, 0.0)[0]["cls"], "car")
        t = self.feed(tr, cls_dets=(("unknown", 15.0, 0.0),), t0=t + 0.1)  # LiDAR keeps saying unknown
        self.assertEqual(tr.snapshot(t, 0.0)[0]["cls"], "car")

    def test_lidar_subtype_is_kept_within_a_kind(self):
        tr = core.Tracker()
        t = self.feed(tr, cls_dets=(("suv", 15.0, 0.0),))
        gid = next(iter(tr.tracks))
        for k in range(3):
            tr.apply_camera([(gid, "car", 0.8)], [], t + 0.1 * k)
        self.assertEqual(tr.snapshot(t + 0.3, 0.0)[0]["cls"], "suv")

    def test_unconfirmed_policies(self):
        for policy, expect in (("keep", "truck"), ("unknown", "unknown"), ("drop", None)):
            tr = core.Tracker(unconfirmed=policy, miss_limit=3)
            t = self.feed(tr, cls_dets=(("truck", 15.0, 0.0),))
            gid = next(iter(tr.tracks))
            for k in range(3):
                tr.apply_camera([], [gid], t + 0.1 * k)
            snap = tr.snapshot(t + 0.3, 0.0)
            self.assertEqual(snap[0]["cls"] if snap else None, expect, policy)
            tr.apply_camera([(gid, "truck", 0.8)], [], t + 0.4)  # the camera then does see it: back to normal
            tr.apply_camera([(gid, "truck", 0.8)], [], t + 0.5)
            self.assertEqual(tr.snapshot(t + 0.5, 0.0)[0]["cls"], "truck")
        with self.assertRaises(ValueError):
            core.Tracker(unconfirmed="maybe")

    def test_named_kinds_are_not_erased_by_the_unconfirmed_policy(self):
        # a COCO detector cannot name a tree, pole or wall: not being matched says nothing about them
        for policy in ("unknown", "drop"):
            tr = core.Tracker(unconfirmed=policy, miss_limit=3)
            t = self.feed(tr, n=14, cls_dets=(("tree", 15.0, 3.0), ("structure", 15.0, -3.0), ("pole", 25.0, 0.0), ("truck", 30.0, 6.0)))   # n=14: a tree is shown after 12 detections (foliage tidy)
            gids = list(tr.tracks)
            for k in range(5):
                tr.apply_camera([], gids, t + 0.1 * k)
            got = sorted(o["cls"] for o in tr.snapshot(t + 0.5, 0.0))
            self.assertEqual(got, ["pole", "structure", "tree"] if policy == "drop" else ["pole", "structure", "tree", "unknown"], (policy, got))

    def test_round_things_have_no_axis_to_jitter(self):
        for cls in ("tree", "bush", "pole"):
            tr = core.Tracker()
            for k in range(12):   # the rectangle fit flips between the two axes of a squat cluster
                tr.update("lidar", [core.Det(-1, cls, 15.0, 3.0, 0.0 if k % 2 else 1.5, 3.0, 3.0, 4.0, noisy=True)], 0.1 * k, 0.0)
            self.assertEqual(tr.snapshot(1.2, 0.0)[0]["yaw"], 0.0, cls)

    def test_a_camera_planter_does_not_rename_a_tree(self):
        tr = core.Tracker()
        t = self.feed(tr, n=14, cls_dets=(("tree", 15.0, 0.0),))   # n=14: a tree is shown after 12 detections (foliage tidy)
        gid = next(iter(tr.tracks))
        for k in range(4):
            tr.apply_camera([(gid, "planter", 0.9)], [], t + 0.1 * k)
        self.assertEqual(tr.snapshot(t + 0.4, 0.0)[0]["cls"], "tree")

    def test_a_confirmed_label_fades_if_the_camera_stops_confirming(self):
        tr = core.Tracker(miss_limit=3)
        t = self.feed(tr, cls_dets=(("unknown", 15.0, 0.0),))
        gid = next(iter(tr.tracks))
        for k in range(3):
            tr.apply_camera([(gid, "pedestrian", 0.9)], [], t + 0.1 * k)
        self.assertEqual(tr.snapshot(t + 0.3, 0.0)[0]["cls"], "pedestrian")
        for k in range(40):
            tr.apply_camera([], [gid], t + 0.3 + 0.1 * k)
        self.assertEqual(tr.snapshot(t + 0.3, 0.0)[0]["cls"], "unknown")

    def test_states_are_rewound_to_the_image_time(self):
        tr = core.Tracker()
        t = 0.0
        for k in range(10):  # an object moving at -3 m/s relative to us (an oncoming/slower car)
            tr.update("lidar", [core.Det(-1, "car", 30.0 - 3.0 * t, 0.0, 0.0, 4.6, 1.9, 1.5, noisy=True)], t, 0.0)
            t += 0.1
        last = t - 0.1
        (_, x_now, *_), = tr.states_at(last)
        (_, x_then, *_), = tr.states_at(last - 0.2)
        self.assertAlmostEqual(x_then - x_now, 0.6, delta=0.25)  # it was 0.6 m farther away 0.2 s earlier
        self.assertEqual(len(tr.states_at(last)[0]), 8)

    def test_zed_tracks_are_not_camera_labelled(self):
        tr = core.Tracker()
        for k in range(4):
            tr.update("zed", [core.Det(7, "car", 15.0, 0.0, 0.0, 4.6, 1.9, 1.5)], 0.1 * k, 0.0)
        self.assertEqual(tr.states_at(0.3), [])

    def test_camera_class_does_not_change_the_heading_rule(self):
        # a small LiDAR 'pedestrian' box has an arbitrary axis; labelling it 'bicycle' must not make the heading follow the axis
        tr = core.Tracker()
        t = 0.0
        for k in range(12):
            tr.update("lidar", [core.Det(-1, "pedestrian", 10.0 + 1.5 * t, 0.0, math.pi / 2, 0.7, 0.6, 1.7, noisy=True)], t, 0.0)
            t += 0.1
        gid = next(iter(tr.tracks))
        for k in range(3):
            tr.apply_camera([(gid, "bicycle", 0.9)], [], t)
        for k in range(6):
            tr.update("lidar", [core.Det(-1, "pedestrian", 10.0 + 1.5 * t, 0.0, math.pi / 2, 0.7, 0.6, 1.7, noisy=True)], t, 0.0)
            t += 0.1
        snap = tr.snapshot(t, 0.0)[0]
        self.assertEqual(snap["cls"], "bicycle")
        self.assertLess(abs(snap["yaw"]), 0.4, snap)  # along the motion (+x), not along the box axis (pi/2)

    def test_labelled_then_unseen_becomes_unconfirmed_after_the_label_fades(self):
        tr = core.Tracker(unconfirmed="unknown", miss_limit=8)
        t = self.feed(tr, cls_dets=(("truck", 15.0, 0.0),))
        gid = next(iter(tr.tracks))
        for k in range(4):
            tr.apply_camera([(gid, "truck", 0.9)], [], t)
        for k in range(45):
            tr.apply_camera([], [gid], t)
        self.assertEqual(tr.snapshot(t, 0.0)[0]["cls"], "unknown")

    def test_states_can_be_rewound_a_second(self):
        tr = core.Tracker()
        t = 0.0
        for k in range(10):
            tr.update("lidar", [core.Det(-1, "car", 30.0 - 3.0 * t, 0.0, 0.0, 4.6, 1.9, 1.5, noisy=True)], t, 0.0)
            t += 0.1
        (_, x_now, *_), = tr.states_at(t - 0.1)
        (_, x_then, *_), = tr.states_at(t - 1.1)
        self.assertAlmostEqual(x_then - x_now, 3.0, delta=0.6)


if __name__ == "__main__":
    unittest.main()
