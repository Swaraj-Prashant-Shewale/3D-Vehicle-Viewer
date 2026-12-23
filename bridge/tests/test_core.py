import math
import os
import sys
import unittest
from types import SimpleNamespace as NS

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import bridge_core as core  # noqa: E402


def box_corners(cx, cy, l, w, h, yaw, z0=0.0, shuffle=True):
    """8 corners of an oriented box in some arbitrary-but-fixed order."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for dz in (h, 0.0):
        for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
            lx, ly = sx * l / 2, sy * w / 2
            pts.append([cx + c * lx - s * ly, cy + s * lx + c * ly, z0 + dz])
    pts = np.array(pts)
    return pts[[5, 0, 7, 2, 1, 6, 3, 4]] if shuffle else pts


def zed_obj(label, sub, lid, corners, vel=(0, 0, 0), conf=80, state=1):
    return NS(label=label, sublabel=sub, label_id=lid, confidence=conf, position=list(np.mean(corners, axis=0)),
              velocity=list(vel), tracking_state=state, dimensions_3d=[1, 1, 1],
              bounding_box_3d=NS(corners=[NS(kp=list(c)) for c in corners]))


class Geometry(unittest.TestCase):
    def test_mount_roundtrip(self):
        m = core.Mount.from_list([0.3, -0.1, 0.6, 2.0, -3.0, 25.0])
        self.assertTrue(np.allclose(core.Mount.from_list(m.to_list()).R, m.R, atol=1e-3))
        # sensor yawed +90 deg (facing the ego's left): a point straight ahead of the sensor is to the left of the ego
        left = core.Mount.from_list([0, 0, 0, 0, 0, 90]).pts(np.array([[5.0, 0, 0]]))[0]
        self.assertTrue(np.allclose(left, [0, 5, 0], atol=1e-9))

    def test_box_recovers_size_and_axis(self):
        for yaw in (0.0, 0.4, 1.2, -0.9, 2.5):
            cx, cy, l, w, h, ax = core.box_from_corners(box_corners(12, -3, 4.6, 1.9, 1.5, yaw))
            self.assertAlmostEqual(cx, 12, 5); self.assertAlmostEqual(cy, -3, 5)
            self.assertAlmostEqual(l, 4.6, 5); self.assertAlmostEqual(w, 1.9, 5); self.assertAlmostEqual(h, 1.5, 5)
            self.assertAlmostEqual(abs(core.wrap(ax - yaw)) % math.pi, 0, 4)  # equal modulo pi

    def test_box_degenerate(self):
        self.assertIsNone(core.box_from_corners(np.zeros((8, 3))))
        self.assertIsNone(core.box_from_corners(np.full((8, 3), np.nan)))

    def test_labels(self):
        m = core.map_label
        self.assertEqual(m("Person", ""), "pedestrian")
        self.assertEqual(m("PERSON", "PERSON"), "pedestrian")
        self.assertEqual(m("Vehicle", "CAR"), "car")
        self.assertEqual(m("Vehicle", "Motorbike"), "motorcycle")
        self.assertEqual(m("Vehicle", "BICYCLE"), "bicycle")
        self.assertEqual(m("Vehicle", "TRUCK"), "truck")
        self.assertEqual(m("Vehicle", ""), "car")
        self.assertEqual(m("motorcycle", "3"), "motorcycle")  # custom COCO model
        self.assertIsNone(m("Bag", "BACKPACK"))
        self.assertIsNone(m("FruitVegetable", ""))
        self.assertIsNone(m("traffic light", "9"))
        self.assertEqual(m("Animal", "DOG"), "unknown")


class ZedParsing(unittest.TestCase):
    def test_mount_applied_to_boxes_and_velocity(self):
        # camera 0.6 m up, yawed 90 deg left: an object 10 m in front of the camera is 10 m to the ego's left
        mount = core.Mount.from_list([0.5, 0.0, 0.6, 0, 0, 90])
        cors = box_corners(10, 0, 4.5, 1.8, 1.5, 0.0, z0=-0.6)  # camera frame, ground is at z=-0.6
        msg = NS(objects=[zed_obj("Vehicle", "CAR", 7, cors, vel=(3, 0, 0))])
        d = core.detections_from_zed(msg, mount, velocity_source="zed_absolute")[0]
        self.assertAlmostEqual(d.x, 0.5, 4); self.assertAlmostEqual(d.y, 10, 4)
        self.assertAlmostEqual(d.l, 4.5, 4); self.assertAlmostEqual(d.h, 1.5, 4)
        self.assertTrue(np.allclose(d.vel, [0, 3], atol=1e-6))
        self.assertAlmostEqual(abs(core.wrap(d.axis - math.pi / 2)) % math.pi, 0, 4)

    def test_filters(self):
        c = box_corners(10, 0, 4, 2, 1.5, 0)
        msg = NS(objects=[zed_obj("Vehicle", "CAR", 1, c, state=3), zed_obj("Bag", "BACKPACK", 2, c),
                          zed_obj("Vehicle", "CAR", 3, c, conf=20), zed_obj("Vehicle", "CAR", 4, c)])
        got = core.detections_from_zed(msg, core.Mount(), min_conf=50)
        self.assertEqual([d.local_id for d in got], [4])

    def test_fallback_when_corners_missing(self):
        o = NS(label="Person", sublabel="", label_id=1, confidence=90, position=[8.0, 1.0, 0.0], velocity=[0, 0, 0],
               tracking_state=1, dimensions_3d=[0.6, 1.8, 0.5], bounding_box_3d=NS(corners=[NS(kp=[0, 0, 0])] * 8))
        d = core.detections_from_zed(NS(objects=[o]), core.Mount())[0]
        self.assertIsNone(d.axis)
        self.assertAlmostEqual(d.x, 8.0); self.assertAlmostEqual(d.h, 1.8)

    def test_nan_position_skipped(self):
        o = NS(label="Person", sublabel="", label_id=1, confidence=90, position=[float("nan")] * 3, velocity=[0, 0, 0],
               tracking_state=1, dimensions_3d=[1, 1, 1], bounding_box_3d=NS(corners=[NS(kp=[0, 0, 0])] * 8))
        self.assertEqual(core.detections_from_zed(NS(objects=[o]), core.Mount()), [])


def feed(tr, t0, n, hz, ego, car, cams, noise=0.0, seed=1, cls=("Vehicle", "CAR")):
    """car: fn(t)->(x, y, yaw) in the ego frame; cams: {name: local id}. Returns last t."""
    rng = np.random.default_rng(seed)
    t = t0
    for _ in range(n):
        for name, lid in cams.items():
            x, y, yaw = car(t)
            x, y = x + rng.normal(0, noise), y + rng.normal(0, noise)
            msg = NS(objects=[zed_obj(cls[0], cls[1], lid, box_corners(x, y, 4.6, 1.9, 1.5, yaw))])
            tr.update(name, core.detections_from_zed(msg, core.Mount()), t, ego)
            t += 0.004  # second camera arrives a few ms later
        t += 1.0 / hz - 0.004 * len(cams)
    return t


class LidarTrackSteadiness(unittest.TestCase):
    """LiDAR boxes jitter (a centre moves metres as the ends of a long object come and go, a box flips between its axes): the tracker
    is the calm part, the viewer draws what it is given."""

    EGO = 1.5

    def run_track(self, cls_at, pos_at, axis_at, n=60, size=(4.0, 2.0, 2.0), ego=None):
        """pos_at(i) -> world x, y; the ego drives forward at EGO m/s. Returns the published objects, one per frame."""
        ego = self.EGO if ego is None else ego
        tr = core.Tracker()
        out = []
        for i in range(n):
            t = i * 0.1
            wx, wy = pos_at(i)
            d = core.Det(-1, cls_at(i), wx - ego * t, wy, axis_at(i), *size, 0.5, None, True)
            tr.update("lidar", [d], 1000.0 + t, ego)
            snap = tr.snapshot(1000.0 + t, ego)
            out.append(snap[0] if snap else None)
        return out

    @staticmethod
    def jitter(xs):   # median second difference: what shows as shaking
        xs = np.array(xs)
        return float(np.median(np.abs(xs[2:] - 2 * xs[1:-1] + xs[:-2])))

    def test_a_fixed_thing_with_a_jumpy_box_stays_put(self):
        rng = np.random.default_rng(1)
        noise = rng.normal(0, 0.25, (60, 2))
        out = self.run_track(lambda i: "structure", lambda i: (20.0 + noise[i, 0], 6.0 + noise[i, 1]), lambda i: 0.0)
        got = [o for o in out[10:] if o]
        self.assertEqual(len(got), 50)
        world_x = [o["x"] + self.EGO * (10 + k) * 0.1 for k, o in enumerate(got)]   # back to the ground frame
        self.assertLess(float(np.std(world_x)), 0.12, np.std(world_x))
        self.assertTrue(all(abs(o["vx"]) < 0.05 and abs(o["vy"]) < 0.05 for o in got), [(o["vx"], o["vy"]) for o in got][:5])

    def test_a_box_flipping_between_its_axes_does_not_swing(self):
        axis = lambda i: 0.0 if i % 3 else math.pi / 2     # every third frame the long side is the other one
        out = self.run_track(lambda i: "suv", lambda i: (18.0, 5.0), axis, size=(4.6, 1.9, 1.5))
        yaws = [o["yaw"] for o in out[8:] if o]
        steps = [abs(core.wrap(b - a)) for a, b in zip(yaws, yaws[1:])]
        self.assertLess(max(steps), math.radians(15), max(steps))

    def test_a_class_on_the_edge_does_not_flicker(self):
        out = self.run_track(lambda i: "tree" if i % 2 else "structure", lambda i: (20.0, 6.0), lambda i: 0.0)
        names = [o["cls"] for o in out if o]
        self.assertLessEqual(sum(a != b for a, b in zip(names, names[1:])), 1, names)

    def test_a_real_mover_is_followed(self):
        v = 6.0    # over the ground, in the ego direction; the ego drives at EGO
        out = self.run_track(lambda i: "suv", lambda i: (20.0 + v * i * 0.1, 3.0), lambda i: 0.0, size=(4.6, 1.9, 1.5))
        o = out[-1]
        self.assertAlmostEqual(o["x"] + self.EGO * 5.9, 20.0 + v * 5.9, delta=0.8)
        self.assertAlmostEqual(o["vx"], v, delta=1.0)

    def test_a_centre_that_jumps_for_a_moment_is_held_back_but_a_real_move_is_followed(self):
        pos = lambda i: (20.0 + (4.0 if i in (30, 31) else 0.0) + (4.0 if i >= 40 else 0.0), 6.0)
        out = self.run_track(lambda i: "structure", pos, lambda i: 0.0, size=(2.0, 2.0, 2.5))
        at = lambda i: out[i]["x"] + self.EGO * i * 0.1
        self.assertLess(abs(at(31) - 20.0), 0.5)     # two frames of 4 m jump: ignored
        self.assertGreater(at(52), 22.5)             # a move that stays is accepted (and slewed, not snapped)

    def test_things_that_stand_still_have_no_velocity(self):
        for cls in ("tree", "pole", "structure"):
            out = self.run_track(lambda i: cls, lambda i: (15.0 + 0.3 * math.sin(i), 4.0), lambda i: 0.0, size=(0.4, 0.4, 3.0))
            self.assertLess(max(math.hypot(o["vx"], o["vy"]) for o in out[5:] if o), 0.05, cls)


class LidarTrackLifetime(unittest.TestCase):
    """Which boxes are shown and for how long: a fixed box nobody sees for a moment stays where the ground carries it and keeps its id; two clusters of one
    thing are one box on screen."""

    EGO = 2.0
    T0 = 1000.0

    def det(self, cls, wx, wy, l, w, t, h=2.0):
        return core.Det(-1, cls, wx - self.EGO * t, wy, 0.0, l, w, h, 0.5, None, True)

    def scene(self, steps, tr=None):
        """steps: [(t, [(cls, world x, world y, l, w), ...])] -> (tracker, [snapshot at each step])"""
        tr = tr or core.Tracker()
        out = []
        for t, boxes in steps:
            tr.update("lidar", [self.det(c, x, y, l, w, t) for c, x, y, l, w in boxes], self.T0 + t, self.EGO)
            out.append(tr.snapshot(self.T0 + t, self.EGO))
        return tr, out

    def test_an_unseen_fixed_box_is_carried_along_with_the_ground(self):
        steps = [(0.1 * i, [("structure", 20.0, 6.0, 4.0, 2.0)]) for i in range(12)] + [(0.1 * i, []) for i in range(12, 17)]
        tr, out = self.scene(steps)
        o = out[-1][0]    # 0.5 s without a detection
        self.assertAlmostEqual(o["x"], 20.0 - self.EGO * 1.6, delta=0.1)   # it used to stop after 0.3 s and ride along with the car (0.4 m off here)
        self.assertAlmostEqual(o["y"], 6.0, delta=0.1)

    def turning(self, seen, lost, v=3.0, w=0.6, world=(20.0, 6.0)):
        """A fixed box (axis along the world x axis) seen from an ego that drives a circle (speed v, yaw rate w): `seen` scans with it, then `lost` without.
        Returns [(published x, y, yaw minus the truth), ...] per scan."""
        tr, out = core.Tracker(), []
        for i in range(seen + lost):
            t = 0.1 * i
            psi, ex, ey = w * t, (v / w) * math.sin(w * t), (v / w) * (1 - math.cos(w * t))
            dx, dy = world[0] - ex, world[1] - ey
            x, y, yaw = math.cos(psi) * dx + math.sin(psi) * dy, -math.sin(psi) * dx + math.cos(psi) * dy, core.wrap(-psi)
            dets = [core.Det(-1, "structure", x, y, yaw, 4.0, 2.0, 2.0, 0.5, None, True)] if i < seen else []
            tr.update("lidar", dets, self.T0 + t, v, w)
            snap = tr.snapshot(self.T0 + t, v, w)
            out.append((snap[0]["x"] - x, snap[0]["y"] - y, core.wrap(snap[0]["yaw"] - yaw)) if snap else None)
        return out

    def test_an_unseen_fixed_box_keeps_its_place_and_heading_while_the_ego_turns(self):
        out = self.turning(30, 11)
        self.assertTrue(all(o is not None for o in out[5:]), "it is still shown for 1.1 s")
        lost = out[30:]
        self.assertLess(max(abs(o[2]) for o in lost), 0.3, "the heading turns with the ground (it used to stay frozen in the ego frame: 0.8 rad off after 1 s)")
        self.assertLess(max(math.hypot(o[0], o[1]) for o in lost), 0.6)

    def test_a_fixed_box_seen_all_the_time_while_the_ego_turns_is_not_swung_around(self):
        out = [o for o in self.turning(60, 0)[5:]]
        self.assertLess(max(abs(o[2]) for o in out), 0.3, "published heading vs the truth over a 3.4 rad turn")
        self.assertLess(max(math.hypot(o[0], o[1]) for o in out), 0.7)

    def test_a_fixed_box_that_was_lost_for_a_second_comes_back_as_the_same_id(self):
        steps = [(0.1 * i, [("structure", 20.0, 6.0, 4.0, 2.0)]) for i in range(12)] + [(0.1 * i, []) for i in range(12, 22)] \
            + [(0.1 * i, [("structure", 20.0, 6.0, 4.0, 2.0)]) for i in range(22, 26)]
        tr, out = self.scene(steps)
        self.assertEqual(len(out[-1]), 1)
        self.assertEqual(out[-1][0]["id"], out[11][0]["id"])
        self.assertTrue(all(len(s) == 1 for s in out[12:22]))   # and it did not blink while nobody saw it

    def test_a_lost_mover_is_not_kept_for_a_second(self):
        steps = [(0.1 * i, [("suv", 20.0 + 6.0 * 0.1 * i, 3.0, 4.6, 1.9)]) for i in range(15)] + [(0.1 * i, []) for i in range(15, 25)]
        tr, out = self.scene(steps)
        self.assertEqual(out[-1], [])     # only things fixed to the ground coast for COAST_STATIC

    def test_a_second_cluster_inside_a_bigger_box_is_not_shown(self):
        steps = [(0.1 * i, [("structure", 20.0, 6.0, 6.0, 3.0), ("unknown", 20.4, 6.2, 1.5, 1.0)]) for i in range(30)]
        tr, out = self.scene(steps)
        self.assertEqual([o["cls"] for o in out[-1]], ["structure"])
        self.assertEqual(len(tr.tracks), 2)    # both are still tracked: only the display changes

    def test_the_overlap_must_persist_to_hide_and_stop_to_show_again(self):
        steps = [(0.1 * i, [("structure", 20.0, 6.0, 6.0, 3.0), ("unknown", 20.4 + (3.0 if i >= 25 else 0.0), 6.2, 1.5, 1.0)]) for i in range(40)]
        tr, out = self.scene(steps)
        self.assertEqual(len(out[20]), 1)
        self.assertEqual(len(out[-1]), 2)      # it moved out of the big box: shown again

    def test_a_person_walking_through_a_box_is_still_shown(self):
        steps = [(0.1 * i, [("structure", 20.0, 6.0, 8.0, 4.0), ("pedestrian", 17.0 + 1.8 * 0.1 * i * 3, 6.0, 0.6, 0.6)]) for i in range(20)]
        tr, out = self.scene(steps)
        mid = out[12]     # the pedestrian is inside the 8 x 4 box and walking at 5.4 m/s
        self.assertEqual(sorted(o["cls"] for o in mid), ["pedestrian", "structure"])


class LidarClassVote(unittest.TestCase):
    """The class of a LiDAR track: the detector's class of one object changes with the view, the shown class must not follow every change."""

    @staticmethod
    def shown(seq, conf=0.5):
        """seq: detector classes, one per update (or (class, conf) pairs) of one fixed object. Returns the class shown after each update."""
        tr = core.Tracker()
        out = []
        for i, c in enumerate(seq):
            c, cf = c if isinstance(c, tuple) else (c, conf)
            tr.update("lidar", [core.Det(-1, c, 20.0, 6.0, 0.0, 3.0, 2.0, 2.5, cf, None, True)], 1000.0 + i * 0.1, 0.0)
            snap = tr.snapshot(1000.0 + i * 0.1, 0.0)
            out.append(snap[0]["cls"] if snap else None)
        return out

    @staticmethod
    def changes(names):
        names = [n for n in names if n]
        return sum(a != b for a, b in zip(names, names[1:]))

    def test_a_tree_that_reads_as_structure_now_and_then_stays_a_tree(self):
        rng = np.random.default_rng(3)
        seq = ["tree" if rng.random() < 0.6 else "structure" for _ in range(120)]     # 60 / 40 with no regime behind it: noise
        self.assertLessEqual(self.changes(self.shown(seq)), 1)

    def test_a_slow_change_between_tree_and_structure_needs_a_clear_majority(self):
        seq = ["tree"] * 40 + ["structure", "tree"] * 8 + ["structure"] * 40       # a clear run of the other class is followed ...
        names = self.shown(seq)
        self.assertEqual(names[-1], "structure")
        self.assertEqual(names[45], "tree")                                      # ... a few frames of it are not
        self.assertLessEqual(self.changes(names), 1)

    def test_a_wall_that_reads_as_truck_for_40_percent_of_the_time_is_not_shown_as_truck(self):
        rng = np.random.default_rng(8)
        names = self.shown(["structure"] * 5 + ["truck" if rng.random() < 0.4 else "structure" for _ in range(100)])
        self.assertNotIn("truck", names)

    def test_a_real_truck_is_a_truck_within_a_second(self):
        names = self.shown(["unknown"] * 3 + ["truck"] * 17)
        self.assertEqual(names[3 + 10], "truck", names)       # ten updates (one second) after the first truck reading

    def test_a_car_seen_as_unknown_at_first_is_a_car_within_a_second(self):
        names = self.shown(["unknown"] * 6 + ["car"] * 14)
        self.assertEqual(names[6 + 10], "car", names)

    def test_a_named_thing_is_not_demoted_to_unknown_by_a_few_readings(self):
        seq = ["structure"] * 30 + ["unknown"] * 12 + ["structure"] * 20
        self.assertEqual(set(self.shown(seq)[3:]), {"structure"})

    def test_sparse_readings_count_less_than_dense_ones(self):
        seq = [("structure", 1.0)] * 6 + [("unknown", 0.05)] * 9
        names = self.shown(seq)
        self.assertEqual(names[-1], "structure", names)
        names = self.shown([("structure", 1.0)] * 6 + [("unknown", 1.0)] * 25)    # dense unknown readings do win in the end
        self.assertEqual(names[-1], "unknown", names)

    def test_camera_tracks_keep_the_old_vote(self):
        tr = core.Tracker()
        names = []
        for i, c in enumerate(["car", "car", "car", "bus", "bus", "bus", "bus"]):
            d = core.Det(1, c, 10.0, 2.0, 0.0, 4.0, 2.0, 1.5, 0.9, None, False)
            tr.update("cam", [d], 1000.0 + i * 0.1, 0.0)
            snap = tr.snapshot(1000.0 + i * 0.1, 0.0)
            names.append(snap[0]["cls"] if snap else None)
        self.assertEqual(names[-1], "bus", names)    # 0.92 decay and a 1.3 margin: four readings are enough


class PublishedOutputHysteresis(unittest.TestCase):
    """What the tracker publishes holds still until the estimate has really moved (a dead zone, then a follow with a lag of its width), glides when a
    fixed thing is re-placed, and does not hold back a mover. The tracker's own state is not what these look at."""

    EGO = 1.5

    def track(self, cls, pos_at, n=70, size=(2.0, 2.0, 2.5), ego=None, axis=0.0):
        """Feed one LiDAR box per 0.1 s (pos_at(i) = world x, y; the ego drives forward); returns (tracker, [published object or None per frame])."""
        ego = self.EGO if ego is None else ego
        tr, out = core.Tracker(), []
        for i in range(n):
            t = i * 0.1
            wx, wy = pos_at(i)
            tr.update("lidar", [core.Det(-1, cls, wx - ego * t, wy, axis, *size, 0.5, None, True)], 1000.0 + t, ego)
            snap = tr.snapshot(1000.0 + t, ego)
            out.append(snap[0] if snap else None)
        return tr, out

    def ground_x(self, out, first=0):
        return np.array([o["x"] + self.EGO * i * 0.1 for i, o in enumerate(out) if o and i >= first])

    def test_a_fixed_thing_with_a_jumpy_box_does_not_creep(self):
        noise = np.random.default_rng(3).normal(0, 0.3, (70, 2))
        _, out = self.track("structure", lambda i: (20.0 + noise[i, 0], 6.0 + noise[i, 1]), size=(4.0, 2.0, 2.0))
        gx = self.ground_x(out, 10)
        steps = np.abs(np.diff(gx))
        self.assertLess(float(steps.sum()), 1.5, steps.sum())          # the anchor alone wanders 3 m in this run; a dead zone leaves a few small moves
        self.assertLess(int((steps > 0.02).sum()), 30, (steps > 0.02).sum())

    def test_a_fixed_thing_that_is_put_somewhere_else_glides_there(self):
        _, out = self.track("structure", lambda i: (20.0 + (2.0 if i >= 40 else 0.0), 6.0))   # 2 m: held back for two updates, then accepted
        gx = self.ground_x(out, 5)
        self.assertLess(float(np.abs(np.diff(gx)).max()), 0.25, np.abs(np.diff(gx)).max())      # a snap would be 2 m in one message
        self.assertGreater(gx[-1], 21.5)                                                           # ... but it does get there

    def test_a_real_mover_is_not_held_back(self):
        for v, tol in ((10.0, 0.4), (1.2, 0.2)):   # a car, a walker (over the ground, along the ego direction)
            _, out = self.track("suv" if v > 5 else "pedestrian", lambda i: (20.0 + v * i * 0.1, 3.0), size=(4.6, 1.9, 1.5) if v > 5 else (0.7, 0.7, 1.75))
            self.assertAlmostEqual(self.ground_x(out)[-1], 20.0 + v * 6.9, delta=tol + v * 0.25)   # 0.25 s: the tracker's own lag, not the dead zone's
            self.assertAlmostEqual(out[-1]["vx"], v, delta=1.0)

    def test_small_size_changes_are_not_shown_but_real_ones_are(self):
        sizes = lambda i: (2.0 * (1 + 0.04 * (-1) ** i), 1.0, 1.0)
        tr = core.Tracker()
        shown = []
        for i in range(60):
            t = i * 0.1
            tr.update("lidar", [core.Det(-1, "structure", 20.0 - self.EGO * t, 6.0, 0.0, *sizes(i), 0.5, None, True)], 1000.0 + t, self.EGO)
            snap = tr.snapshot(1000.0 + t, self.EGO)
            shown.append(snap[0]["l"] if snap else None)
        self.assertLessEqual(len({v for v in shown[10:]}), 2, sorted({v for v in shown[10:]}))   # without a dead zone the 4 % flicker shows as ~10 values
        for i in range(60, 120):                                                                      # now it really grows to 3 m
            t = i * 0.1
            tr.update("lidar", [core.Det(-1, "structure", 20.0 - self.EGO * t, 6.0, 0.0, 3.0, 1.0, 1.0, 0.5, None, True)], 1000.0 + t, self.EGO)
            snap = tr.snapshot(1000.0 + t, self.EGO)
        self.assertGreater(snap[0]["l"], 2.75)

    def test_the_published_heading_of_a_fixed_thing_turns_slowly(self):
        for cls in ("suv", "unknown"):
            tr, out = self.track(cls, lambda i: (20.0, 6.0), n=20, size=(4.6, 1.9, 1.5), ego=0.0)
            t = tr.tracks[out[-1]["id"]]
            self.assertTrue(t.static)
            yaws = []
            for k in range(3):
                t.yaw = 1.2                                   # the tracker's estimate flips to 70 deg
                t.t = t.last = 1000.0 + 2.0 + 0.1 * k
                yaws.append(tr.snapshot(1000.0 + 2.0 + 0.1 * k, 0.0)[0]["yaw"])
            steps = np.abs(np.diff([out[-1]["yaw"]] + yaws))
            self.assertLess(float(steps.max()), 0.12, (cls, yaws))   # a snap would be 1.2 rad in one message
            self.assertGreater(yaws[-1], yaws[0])

    def test_a_place_far_away_is_not_glided_to(self):
        tr, out = self.track("structure", lambda i: (20.0, 6.0), n=20, ego=0.0)
        t = tr.tracks[out[-1]["id"]]
        t.x += 8.0                                    # the estimate is now 8 m away (not a jump the tracker would let through, so set it directly)
        t.t = t.last = 1000.0 + 2.0
        self.assertGreater(tr.snapshot(1000.0 + 2.0, 0.0)[0]["x"], 27.5)

    def test_a_held_heading_is_carried_along_when_the_ego_turns(self):
        tr, out = self.track("suv", lambda i: (20.0, 6.0), n=20, size=(4.6, 1.9, 1.5), ego=0.0)
        t = tr.tracks[out[-1]["id"]]
        w, yaws, want = 0.8, [], []
        for k in range(1, 15):                 # the ego turns left at 0.8 rad/s: a thing fixed to the ground turns right in the ego frame
            t.yaw = core.wrap(t.yaw - w * 0.1)
            t.t = t.last = 1000.0 + 2.0 + 0.1 * k
            yaws.append(tr.snapshot(1000.0 + 2.0 + 0.1 * k, 0.0, w)[0]["yaw"])
            want.append(t.yaw)
        self.assertLess(float(np.abs(np.array(yaws) - np.array(want)).max()), 0.04, (yaws[-1], want[-1]))

    def test_camera_tracks_are_published_as_they_are(self):
        tr = core.Tracker()
        tr.update("cam", [core.Det(7, "car", 12.0, 2.0, 0.0, 4.5, 1.9, 1.5, 0.9, None, False)], 1000.0, 0.0)
        tr.update("cam", [core.Det(7, "car", 12.03, 2.0, 0.0, 4.5, 1.9, 1.5, 0.9, None, False)], 1000.1, 0.0)
        tk = next(iter(tr.tracks.values()))
        o = tr.snapshot(1000.1, 0.0)[0]
        self.assertEqual((o["x"], o["y"], o["l"]), (round(tk.x, 2), round(tk.y, 2), round(tk.l, 2)))


class TrackerTests(unittest.TestCase):
    def test_same_car_two_cameras_one_id_and_velocity(self):
        tr = core.Tracker()
        ego = 10.0
        car = lambda t: (20 + (8.0 - ego) * t, 0.0, 0.0)  # drives at 8 m/s absolute; ego does 10
        feed(tr, 0, 40, 15, ego, car, {"A": 5, "B": 77}, noise=0.03)
        snap = tr.snapshot(2.66, ego)
        self.assertEqual(len(snap), 1)
        self.assertAlmostEqual(snap[0]["vx"], 8.0, delta=0.8)
        self.assertAlmostEqual(snap[0]["vy"], 0.0, delta=0.5)
        self.assertLess(abs(core.wrap(snap[0]["yaw"])), 0.15)
        self.assertEqual(snap[0]["cls"], "car")

    def test_id_survives_camera_handover_and_zed_reid(self):
        tr = core.Tracker()
        car = lambda t: (20 - 0.5 * t, 1.0, 0.0)
        t = feed(tr, 0, 10, 15, 0.0, car, {"A": 1})
        gid = tr.snapshot(t, 0.0)[0]["id"]
        t = feed(tr, t, 10, 15, 0.0, car, {"B": 9})   # now only camera B sees it
        t = feed(tr, t, 10, 15, 0.0, car, {"B": 42})  # and the ZED re-issues the id
        snap = tr.snapshot(t, 0.0)
        self.assertEqual([s["id"] for s in snap], [gid])

    def test_two_nearby_cars_stay_separate(self):
        tr = core.Tracker()
        t = 0.0
        for _ in range(20):
            objs = [zed_obj("Vehicle", "CAR", 1, box_corners(15, 0, 4.6, 1.9, 1.5, 0)),
                    zed_obj("Vehicle", "CAR", 2, box_corners(15, 3.6, 4.6, 1.9, 1.5, 0))]
            tr.update("A", core.detections_from_zed(NS(objects=objs), core.Mount()), t, 0.0)
            t += 0.066
        self.assertEqual(len(tr.snapshot(t, 0.0)), 2)

    def test_oncoming_car_heading_flips_to_match_velocity(self):
        tr = core.Tracker()
        ego = 10.0
        car = lambda t: (80 + (-10.0 - ego) * t, 3.6, 0.0)  # drives toward us at 10 m/s; box long axis is along x
        t = feed(tr, 0, 30, 15, ego, car, {"A": 1})
        yaw = tr.snapshot(t, ego)[0]["yaw"]
        self.assertAlmostEqual(abs(yaw), math.pi, delta=0.25)
        self.assertAlmostEqual(tr.snapshot(t, ego)[0]["vx"], -10.0, delta=1.2)

    def test_parked_car_has_zero_absolute_velocity(self):
        tr = core.Tracker()
        ego = 12.0
        car = lambda t: (40 - ego * t, -3.0, 0.0)
        t = feed(tr, 0, 25, 15, ego, car, {"A": 1}, noise=0.02)
        self.assertAlmostEqual(tr.snapshot(t, ego)[0]["vx"], 0.0, delta=0.8)

    def test_zed_velocity_modes(self):
        for mode, vel in (("zed_absolute", (8.0, 0, 0)), ("zed_relative", (-2.0, 0, 0))):
            tr = core.Tracker(velocity_source=mode)
            t = 0.0
            for i in range(20):
                x = 20 - 2.0 * t
                o = zed_obj("Vehicle", "CAR", 1, box_corners(x, 0, 4.6, 1.9, 1.5, 0), vel=vel)
                tr.update("A", core.detections_from_zed(NS(objects=[o]), core.Mount(), velocity_source=mode), t, 10.0)
                t += 0.066
            self.assertAlmostEqual(tr.snapshot(t, 10.0)[0]["vx"], 8.0, delta=0.3, msg=mode)

    def test_expiry_and_min_hits(self):
        tr = core.Tracker(min_hits=2)
        o = lambda: NS(objects=[zed_obj("Person", "", 1, box_corners(6, 1, 0.6, 0.6, 1.75, 0))])
        tr.update("A", core.detections_from_zed(o(), core.Mount()), 0.0, 0.0)
        self.assertEqual(tr.snapshot(0.0, 0.0), [])  # a single sighting is not shown
        tr.update("A", core.detections_from_zed(o(), core.Mount()), 0.07, 0.0)
        self.assertEqual(len(tr.snapshot(0.07, 0.0)), 1)
        tr.update("A", [], 1.2, 0.0)
        self.assertEqual(tr.snapshot(1.2, 0.0), [])

    def test_pedestrian_heading_from_motion(self):
        tr = core.Tracker()
        t = 0.0
        for _ in range(20):
            y = -4 + 1.4 * t  # walking left (+y) across the road
            o = zed_obj("Person", "", 1, box_corners(12, y, 0.6, 0.6, 1.75, 0))
            tr.update("A", core.detections_from_zed(NS(objects=[o]), core.Mount()), t, 0.0)
            t += 0.066
        self.assertAlmostEqual(tr.snapshot(t, 0.0)[0]["yaw"], math.pi / 2, delta=0.2)


class EgoTests(unittest.TestCase):
    def test_circle(self):
        e = core.EgoEstimator()
        r, v, hz = 20.0, 5.0, 20.0
        w = v / r
        for i in range(80):
            t = i / hz
            th = w * t
            e.update_odom(t, (r * math.sin(th), r - r * math.cos(th), 0.0), (0, 0, math.sin(th / 2), math.cos(th / 2)))
        self.assertAlmostEqual(e.speed(80 / hz), v, delta=0.1)
        self.assertAlmostEqual(e.yaw_rate(80 / hz), w, delta=0.02)

    def test_reverse_is_negative_and_stale_is_zero(self):
        e = core.EgoEstimator()
        for i in range(30):
            e.update_odom(i * 0.05, (-2.0 * i * 0.05, 0, 0), (0, 0, 0, 1))
        self.assertAlmostEqual(e.speed(1.45), -2.0, delta=0.1)
        self.assertEqual(e.speed(10.0), 0.0)

    def test_fixed_speed(self):
        self.assertEqual(core.EgoEstimator(fixed_speed=3.0).speed(1e6), 3.0)

    def test_predicted_path(self):
        self.assertEqual(core.predicted_path(0.2, 0.5)[1], [3.0, 0.0])  # nearly stopped -> straight
        p = core.predicted_path(10.0, 0.1)  # turning left at 0.1 rad/s -> y positive and growing
        self.assertGreater(p[-1][1], 5.0)
        self.assertAlmostEqual(math.hypot(p[-1][0], p[-1][1]), 2 * math.sin(0.01 * 60 / 2) / 0.01, delta=0.5)

    def test_world_state_carries_the_yaw_rate_for_the_viewer(self):
        # the viewer extrapolates a ground-fixed object between messages with (-v + w*y, -w*x); without w a turning car makes it slide sideways
        msg = core.build_world_state(1.0, 5.0, [], yaw_rate=0.2345678)
        self.assertEqual(msg["ego"]["yaw_rate"], 0.2346)
        self.assertEqual(msg["ego"]["speed"], 5.0)
        self.assertNotIn("yaw_rate", core.build_world_state(1.0, 5.0, [])["ego"])             # optional: the field is left out when not given
        self.assertNotIn("yaw_rate", core.build_world_state(1.0, 5.0, [], yaw_rate=float("nan"))["ego"])   # allow_nan=False downstream would drop the frame


class CloudTests(unittest.TestCase):
    LIVOX = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("tag", "u1"), ("line", "u1"), ("timestamp", "<f8")])

    def field(self, name, off):
        return NS(name=name, offset=off, datatype=7, count=1)

    def test_parse_livox_layout(self):
        self.assertEqual(self.LIVOX.itemsize, 26)
        a = np.zeros(5, self.LIVOX)
        a["x"], a["y"], a["z"] = [1, 2, 3, 4, 5], [-1, -2, -3, -4, -5], [0.1, 0.2, 0.3, 0.4, 0.5]
        a["tag"], a["timestamp"] = 7, 1.7e18
        fields = [self.field("x", 0), self.field("y", 4), self.field("z", 8), self.field("intensity", 12)]
        xyz = core.cloud_xyz(a.tobytes(), fields, 26, 5)
        self.assertTrue(np.allclose(xyz[:, 0], [1, 2, 3, 4, 5]) and np.allclose(xyz[:, 1], [-1, -2, -3, -4, -5]))
        with self.assertRaises(ValueError):
            core.cloud_xyz(a.tobytes(), fields, 26, 6)  # buffer too short
        with self.assertRaises(ValueError):
            core.cloud_xyz(a.tobytes(), fields[:2], 26, 5)  # no z

    def scene(self, true_mount, seed=3):
        rng = np.random.default_rng(seed)
        g = np.c_[rng.uniform(3, 30, 6000), rng.uniform(-10, 10, 6000), rng.normal(0, 0.012, 6000)]
        car = np.c_[rng.uniform(11, 15, 800), rng.uniform(-1, 1, 800), rng.uniform(0, 1.5, 800)]
        ego = np.vstack([g, car])
        sensor = (ego - true_mount.t) @ true_mount.R  # inverse of p_ego = R p + t
        return np.vstack([sensor, np.zeros((50, 3))]).astype(np.float32)  # plus 'no return' zeros

    def test_process_drops_zeros_and_limits(self):
        m = core.Mount.from_list([-0.2, 0, 0.6, 0, 0, 0])
        xyz = self.scene(m)
        p = core.process_cloud(xyz, m, max_points=2000)
        self.assertLessEqual(len(p), 2000)
        self.assertTrue((np.linalg.norm(core.Mount().pts(p) - m.t, axis=1) > 0.1).all())
        flat = core.flatten_points(p)
        self.assertEqual(len(flat), len(p) * 3)
        self.assertIsInstance(flat[0], float)
        self.assertLess(len(str(flat[0])), 8)  # rounded, not 1.2999999523162842

    def test_ground_check_recovers_a_wrong_mount(self):
        true = core.Mount.from_list([-0.2, 0.0, 0.66, -1.5, 3.0, 0.0])
        believed = core.Mount.from_list([-0.2, 0.0, 0.60, 0.0, 0.0, 0.0])  # the user's guess
        p = core.process_cloud(self.scene(true), believed, max_points=100000, voxel=0.0)
        fit = core.fit_ground(p)
        self.assertIsNotNone(fit)
        got = core.suggest_mount(believed, fit).to_list()
        self.assertAlmostEqual(got[2], 0.66, delta=0.03)
        self.assertAlmostEqual(got[3], -1.5, delta=0.4)
        self.assertAlmostEqual(got[4], 3.0, delta=0.4)

    def test_ground_check_none_without_ground(self):
        self.assertIsNone(core.fit_ground(np.random.default_rng(0).uniform(-1, 1, (500, 3)) + [10, 0, 5]))


class ReviewRegressions(unittest.TestCase):
    """Cases found by the independent review."""

    def test_turning_ego_parked_car_has_no_phantom_motion(self):
        v, w = 4.0, 0.3  # ego drives a left curve
        for (cx, cy, psi) in ((15.0, 4.0, 0.0), (30.0, 10.0, 0.0), (25.0, -6.0, math.pi / 2)):
            tr = core.Tracker()
            t = 0.0
            for _ in range(25):
                th = w * t
                ex, ey = (v / w) * math.sin(th), (v / w) * (1 - math.cos(th))
                dx, dy = cx - ex, cy - ey
                x, y = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy
                o = zed_obj("Vehicle", "CAR", 1, box_corners(x, y, 4.6, 1.9, 1.5, psi - th))
                tr.update("A", core.detections_from_zed(NS(objects=[o]), core.Mount()), t, v, w)
                t += 0.066
            s = tr.snapshot(t - 0.066, v, w)[0]
            self.assertLess(math.hypot(s["vx"], s["vy"]), 0.8, (cx, cy, s))
            self.assertLess(abs(core.wrap(s["yaw"] - (psi - w * (t - 0.066)))) % math.pi, 0.15)  # not flipped by 180
            self.assertLess(abs(core.wrap(s["yaw"] - (psi - w * (t - 0.066)))), 0.3)

    def test_invalid_zed_ids_do_not_teleport(self):
        tr = core.Tracker()
        t = 0.0
        for _ in range(8):
            objs = [zed_obj("Vehicle", "CAR", -1, box_corners(10, 5, 4.6, 1.9, 1.5, 0)),
                    zed_obj("Vehicle", "CAR", -1, box_corners(30, -5, 4.6, 1.9, 1.5, 0))]
            tr.update("A", core.detections_from_zed(NS(objects=objs), core.Mount()), t, 0.0)
            t += 0.1
        snap = tr.snapshot(t, 0.0)
        self.assertEqual(len(snap), 2)
        self.assertTrue(all(abs(o["vx"]) < 0.5 and abs(o["vy"]) < 0.5 for o in snap), snap)

    def test_reused_id_far_away_starts_a_new_track(self):
        tr = core.Tracker()
        for i, x in enumerate((10, 10, 10, 40, 40)):
            tr.update("A", core.detections_from_zed(NS(objects=[zed_obj("Vehicle", "CAR", 1, box_corners(x, 0, 4.6, 1.9, 1.5, 0))]), core.Mount()), i * 0.1, 0.0)
        snap = tr.snapshot(0.4, 0.0)
        self.assertEqual([round(o["x"]) for o in snap], [10, 40])
        self.assertTrue(all(abs(o["vx"]) < 1 for o in snap))

    def test_new_pedestrian_does_not_steal_neighbours_id(self):
        tr = core.Tracker()
        ped = lambda lid, y, c: zed_obj("Person", "", lid, box_corners(10, y, 0.6, 0.6, 1.75, 0), conf=c)
        for i in range(5):
            tr.update("A", core.detections_from_zed(NS(objects=[ped(1, 0.0, 50)]), core.Mount()), i * 0.07, 0.0)
        gid = tr.snapshot(0.28, 0.0)[0]["id"]
        for i in range(5, 12):
            tr.update("A", core.detections_from_zed(NS(objects=[ped(1, 0.0, 50), ped(2, 1.0, 90)]), core.Mount()), i * 0.07, 0.0)
        snap = {round(o["y"]): o["id"] for o in tr.snapshot(11 * 0.07, 0.0)}
        self.assertEqual(snap[0], gid)
        self.assertNotEqual(snap[1], gid)

    def test_silent_camera_tracks_expire_in_snapshot(self):
        tr = core.Tracker()
        feed(tr, 0, 5, 15, 0.0, lambda t: (20, 0, 0), {"A": 1})
        self.assertEqual(len(tr.snapshot(0.4, 0.0)), 1)
        self.assertEqual(tr.snapshot(100.0, 0.0), [])

    def test_bad_velocity_source_rejected(self):
        with self.assertRaises(ValueError):
            core.Tracker(velocity_source="absolute")

    def test_miss_limit_must_be_a_whole_number_of_one_or_more(self):
        for bad in (0, -3, 2.5, True, False, "x", "8", None, [8], float("nan"), float("inf"), -float("inf"), 10 ** 400, 1e20, 1_000_001):
            with self.assertRaises(ValueError, msg=repr(bad)):
                core.Tracker(miss_limit=bad)
            with self.assertRaises(ValueError, msg=repr(bad)):
                core.clean_miss_limit(bad)
        for ok in (1, 8, 8.0, np.int64(5), 1_000_000):
            self.assertEqual(core.Tracker(miss_limit=ok).miss_limit, ok)
            self.assertIsInstance(core.clean_miss_limit(ok), int)

    def test_absurd_sizes_clamped(self):
        o = zed_obj("Vehicle", "CAR", 1, box_corners(20, 0, 1e6, 1e6, 1e6, 0))
        d = core.detections_from_zed(NS(objects=[o]), core.Mount())[0]  # centre is plausible: keep it, clamp the box
        self.assertEqual((d.l, d.w, d.h), (25.0, 25.0, 25.0))
        o = zed_obj("Vehicle", "CAR", 1, box_corners(1e5, 0, 4, 2, 1.5, 0))
        self.assertEqual(core.detections_from_zed(NS(objects=[o]), core.Mount()), [])  # 100 km away: dropped
        o = zed_obj("Vehicle", "CAR", 1, box_corners(20, 0, 80, 3, 2, 0))
        d = core.detections_from_zed(NS(objects=[o]), core.Mount())[0]
        self.assertLessEqual(d.l, 25.0)

    def test_odometry_nan_and_jumps_are_rejected(self):
        e = core.EgoEstimator()
        for i in range(20):
            e.update_odom(i * 0.05, (5.0 * i * 0.05, 0, 0), (0, 0, 0, 1))
        self.assertFalse(e.update_odom(1.0, (float("nan"), 0, 0), (0, 0, 0, 1)))
        self.assertFalse(e.update_odom(1.0, (5.0, 0, 0), (0, 0, float("nan"), 1)))
        self.assertFalse(e.update_odom(1.05, (5.25 + 30, 0, 0), (0, 0, 0, 1)))  # relocalisation jump
        for i in range(22, 40):
            e.update_odom(i * 0.05, (35.0 + 5.0 * (i - 21) * 0.05, 0, 0), (0, 0, 0, 1))
        self.assertAlmostEqual(e.speed(39 * 0.05), 5.0, delta=0.2)
        self.assertTrue(math.isfinite(e.speed(0)) and math.isfinite(e.yaw_rate(0)))

    def test_odometry_uses_message_time_not_arrival_time(self):
        e = core.EgoEstimator()
        arrival = 0.0
        for i in range(60):  # stamps every 1/30 s, but delivered in bursts
            arrival += 0.0 if i % 3 else 0.1
            e.update_odom(i / 30, (10.0 * i / 30, 0, 0), (0, 0, 0, 1), now=arrival)
        self.assertAlmostEqual(e.speed(arrival), 10.0, delta=0.05)

    def test_path_limits(self):
        p = core.predicted_path(1.6, 0.3)  # tight turn: at most a quarter circle, no loop
        self.assertTrue(all(pt[0] >= -1e-6 for pt in p), p)
        self.assertEqual(core.predicted_path(-3.0, 0.3), [])

    def test_ground_check_none_when_far_off_and_keeps_xy(self):
        c = CloudTests()
        for true in ([-0.2, 0, 0.6, 0, 25.0, 0], [-0.2, 0, 2.6, 0, 0, 0]):
            p = core.process_cloud(c.scene(core.Mount.from_list(true)), core.Mount.from_list([-0.2, 0, 0.6, 0, 0, 0]), max_points=100000, voxel=0)
            self.assertIsNone(core.fit_ground(p), true)
        true = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 5.0, 0.0])
        believed = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
        got = core.suggest_mount(believed, core.fit_ground(core.process_cloud(c.scene(true), believed, max_points=100000, voxel=0))).to_list()
        self.assertEqual(got[:2], [-0.2, 0.0])
        self.assertAlmostEqual(got[4], 5.0, delta=0.3)
        self.assertEqual(got[5], 0.0)

    def test_cloud_rejects_float64_and_drops_ego_body(self):
        f = [NS(name=n, offset=o, datatype=8, count=1) for n, o in (("x", 0), ("y", 8), ("z", 16))]
        with self.assertRaises(ValueError):
            core.cloud_xyz(np.zeros(9).tobytes(), f, 24, 3)
        pts = np.array([[1.0, 0.2, -0.3], [12.0, 0.0, -0.5]], np.float32)  # bonnet return, then a real one
        p = core.process_cloud(pts, core.Mount.from_list([0, 0, 0.6, 0, 0, 0]), voxel=0, ego_box=(4.7, 1.95))
        self.assertEqual(len(p), 1)
        self.assertAlmostEqual(p[0][0], 12.0, 4)


class GroundLayerSupport(unittest.TestCase):
    """What the ground layer needs from the core: the intensity column, kept aligned through the filters, and the ego motion between two poses."""

    def test_cloud_intensity_reads_the_declared_field(self):
        a = np.zeros(4, CloudTests.LIVOX)
        a["x"], a["intensity"] = [1, 2, 3, 4], [10, 20, 30, 250]
        fields = [NS(name=n, offset=o, datatype=7, count=1) for n, o in (("x", 0), ("y", 4), ("z", 8), ("intensity", 12))]
        got = core.cloud_intensity(a.tobytes(), fields, 26, 4)
        self.assertEqual(got.dtype, np.float32)
        self.assertEqual(got.tolist(), [10, 20, 30, 250])
        self.assertIsNone(core.cloud_intensity(a.tobytes(), fields[:3], 26, 4))             # no intensity field
        self.assertIsNone(core.cloud_intensity(a.tobytes(), fields, 26, 5))                 # buffer too short
        self.assertIsNone(core.cloud_intensity(a.tobytes(), fields, 26, 4, big_endian=True))
        odd = fields[:3] + [NS(name="intensity", offset=12, datatype=3, count=1)]           # INT8: not a type the Livox driver uses
        self.assertIsNone(core.cloud_intensity(a.tobytes(), odd, 26, 4))
        u8 = np.zeros(3, np.dtype([("x", "<f4"), ("intensity", "u1"), ("pad", "u1", 3)]))
        u8["intensity"] = [0, 7, 255]
        self.assertEqual(core.cloud_intensity(u8.tobytes(), [NS(name="intensity", offset=4, datatype=2, count=1)], 8, 3).tolist(), [0, 7, 255])

    def test_to_ego_with_keeps_the_same_points_and_the_intensity_aligned(self):
        m = core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
        rng = np.random.default_rng(0)
        xyz = np.r_[rng.uniform(-30, 60, (400, 3)).astype(np.float32), np.zeros((5, 3), np.float32), [[np.nan, 1, 1], [np.inf, 0, 0], [2.0, 0.1, -0.5]]].astype(np.float32)
        inten = np.arange(len(xyz), dtype=np.float32)  # each point's intensity is its input index
        for box in (None, (4.7, 1.95)):
            p0 = core.to_ego(xyz, m, 40.0, ego_box=box)
            p, e = core.to_ego_with(xyz, inten, m, 40.0, ego_box=box)
            self.assertTrue(np.array_equal(p0, p))
            self.assertEqual(len(e), len(p))
            back = (xyz[e.astype(int)].astype(np.float64)) @ m.R.T + m.t  # the kept input rows, transformed again, must be the output rows
            self.assertTrue(np.allclose(back, p, atol=1e-5))
            self.assertIsNone(core.to_ego_with(xyz, None, m, 40.0, ego_box=box)[1])
        self.assertLess(len(p), len(xyz) - 8)  # something was dropped
        with self.assertRaises(ValueError):
            core.to_ego_with(xyz, inten[:-1], m)

    def test_ego_motion_between_two_poses(self):
        mount = core.Mount.from_list([-0.2, 0.1, 0.6, 3.0, -4.0, 25.0])  # a tilted, yawed sensor 20 cm behind the origin
        Rc, t = mount.R, mount.t

        def child_pose(x, y, yaw):  # the sensor's pose in the world for an ego at (x, y, yaw) (flat ground)
            Re = core.rot_rpy(0, 0, yaw)
            return np.array([x, y, 0.0]) + Re @ t, Re @ Rc

        a, b = (5.0, -2.0, 0.4), (7.1, -1.0, 0.55)
        dx, dy, dyaw = core.ego_motion(child_pose(*a), child_pose(*b), Rc, t)
        c, s = math.cos(a[2]), math.sin(a[2])
        self.assertAlmostEqual(dx, c * (b[0] - a[0]) + s * (b[1] - a[1]), 9)       # world step in the first ego frame
        self.assertAlmostEqual(dy, -s * (b[0] - a[0]) + c * (b[1] - a[1]), 9)
        self.assertAlmostEqual(dyaw, 0.15, 9)
        # a turn on the spot about the ego origin moves the (off-centre) sensor, but not the ego origin: no translation
        dx, dy, dyaw = core.ego_motion(child_pose(0, 0, 0), child_pose(0, 0, 0.3), Rc, t)
        self.assertAlmostEqual(dx, 0.0, 9)
        self.assertAlmostEqual(dy, 0.0, 9)
        self.assertAlmostEqual(dyaw, 0.3, 9)
        self.assertGreater(abs(core.ego_motion(child_pose(0, 0, 0), child_pose(0, 0, 0.3), Rc)[0]) + abs(core.ego_motion(child_pose(0, 0, 0), child_pose(0, 0, 0.3), Rc)[1]), 0.01)
        # driving straight ahead: forward only
        dx, dy, dyaw = core.ego_motion(child_pose(0, 0, 0), child_pose(1.5, 0, 0), Rc, t)
        self.assertAlmostEqual(dx, 1.5, 9)
        self.assertAlmostEqual(dy, 0.0, 9)
        self.assertAlmostEqual(dyaw, 0.0, 9)
        self.assertEqual(core.ego_motion((np.zeros(3), np.eye(3)), (np.zeros(3), np.eye(3))), (0.0, 0.0, 0.0))
        # ego origin = sensor origin when no offset is given: the plain pose difference in the first frame
        self.assertEqual(core.ego_motion((np.zeros(3), np.eye(3)), (np.array([2.0, 1.0, 0]), core.rot_rpy(0, 0, 0.2)))[:2], (2.0, 1.0))

    def test_ego_estimator_keeps_its_last_pose_and_counts_jumps(self):
        e = core.EgoEstimator()
        self.assertIsNone(e.pose)
        e.update_pose(0.0, np.zeros(3), np.eye(3), now=0.0)
        e.update_pose(0.1, np.array([0.5, 0, 0]), np.eye(3), now=0.1)
        self.assertEqual((e.pose_count, e.pose_jumps), (2, 0))
        self.assertTrue(np.allclose(e.pose[0], [0.5, 0, 0]))
        e.update_pose(0.2, np.array([50.5, 0, 0]), np.eye(3), now=0.2)  # 500 m/s: rejected as a jump, but the pose is the new reference
        self.assertEqual((e.pose_count, e.pose_jumps), (3, 1))
        self.assertTrue(np.allclose(e.pose[0], [50.5, 0, 0]))
        e.update_pose(0.2, np.array([60.0, 0, 0]), np.eye(3), now=0.2)  # duplicate stamp: ignored altogether
        self.assertEqual(e.pose_count, 3)

    def test_ego_estimator_recovers_when_the_clock_steps_back(self):
        e = core.EgoEstimator()
        for k in range(5):
            e.update_pose(100.0 + 0.1 * k, np.array([0.1 * k, 0, 0]), np.eye(3), now=float(k) * 0.1)
        # a bag loop / restart / time sync: stamps jump back by 95 s. The estimator must start again, not freeze.
        self.assertFalse(e.update_pose(5.0, np.array([0.0, 0, 0]), np.eye(3), now=0.5))
        self.assertEqual(e.pose_jumps, 1)
        for k in range(1, 6):
            self.assertTrue(e.update_pose(5.0 + 0.1 * k, np.array([0.1 * k, 0, 0]), np.eye(3), now=0.5 + 0.1 * k))
        self.assertEqual(e.pose_count, 11)
        self.assertAlmostEqual(e.speed(1.0), 1.0, delta=0.15)


if __name__ == "__main__":
    unittest.main()
