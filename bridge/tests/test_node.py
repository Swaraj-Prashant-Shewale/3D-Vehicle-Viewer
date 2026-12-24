"""Drives the real Bridge node class with stub ROS modules and the real WebSocket server."""
import asyncio
import json
import math
import os
import sys
import time
import unittest
from types import SimpleNamespace as NS

import numpy as np

HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
import ros_stubs  # noqa: E402

ros_stubs.install()
import ros2_bridge  # noqa: E402
from test_core import CloudTests, box_corners, zed_obj  # noqa: E402

PORT = 38765


def livox_msg(xyz, stamp=None, intensity=None):
    stamp = time.time() if stamp is None else stamp
    a = np.zeros(len(xyz), CloudTests.LIVOX)
    a["x"], a["y"], a["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    if intensity is not None:
        a["intensity"] = intensity  # the Livox reflectivity, 0..255 (default 0 everywhere = no data)
    a["tag"] = 1
    a["timestamp"] = stamp * 1e9 + np.linspace(0, 1e8, len(a))  # absolute ns, spread over the 100 ms frame
    names = (("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7), ("timestamp", 18, 8))  # 7 = FLOAT32, 8 = FLOAT64
    fields = [NS(name=n, offset=o, datatype=d, count=1) for n, o, d in names]
    return NS(header=NS(stamp=NS(sec=int(stamp), nanosec=int((stamp % 1) * 1e9))), data=a.tobytes(), fields=fields, point_step=26,
              width=len(a), height=1, is_bigendian=False)


def odom(x, yaw=0.0, stamp=None):
    stamp = time.time() if stamp is None else stamp
    return NS(header=NS(stamp=NS(sec=int(stamp), nanosec=int((stamp % 1) * 1e9))), pose=NS(pose=NS(position=NS(x=x, y=0.0, z=0.0), orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))))


async def receive(n, tick=None, port=PORT):
    import websockets
    async with websockets.connect(f"ws://127.0.0.1:{port}") as ws:
        await asyncio.sleep(0.2)  # let the server register the client; the bridge skips work when nobody watches
        if tick:
            tick()
        return [json.loads(await asyncio.wait_for(ws.recv(), 5)) for _ in range(n)]


class NodeTest(unittest.TestCase):
    def test_end_to_end(self):
        ros_stubs.FakeNode.overrides = {
            "ws_host": "127.0.0.1", "ws_port": PORT, "ui_port": 0, "cameras": ["left", "right"], "zed.objects_enabled": True,
            "ego.odom_source": "topic", "ego.odom_topic": "/zed/zed_node/odom", "ego.odom_frame": "camera", "ego.odom_camera": "left",
            "lidar_objects.enabled": False,
            "camera.left.mount": [0.0, 0.15, 0.6, 0.0, 0.0, 10.0], "camera.right.mount": [0.0, -0.15, 0.6, 0.0, 0.0, -10.0],
            "lidar.mount": [-0.2, 0.0, 0.6, 0.0, 0.0, 0.0], "lidar.ground_check_period": 0.0,
        }
        node = ros2_bridge.Bridge()
        try:
            topics = {t for _, t, _, _ in node.subs}
            self.assertEqual(topics, {"/livox/lidar", "/left/zed_node/obj_det/objects", "/right/zed_node/obj_det/objects",
                                      "/zed/zed_node/odom"})
            cb = {t: c for _, t, c, _ in node.subs}
            tick = [c for p, c in node.timers if abs(p - 0.1) < 1e-9][0]

            # a lidar frame (ground + a car) and ego odometry at ~6 m/s
            rng = np.random.default_rng(1)
            ground = np.c_[rng.uniform(3, 30, 4000), rng.uniform(-8, 8, 4000), rng.normal(0, 0.01, 4000) - 0.6]  # sensor frame
            for i in range(8):
                cb["/zed/zed_node/odom"](odom(0.6 * i)); time.sleep(0.1)

            # the same car seen by both cameras (each camera frame is yawed +-10 deg), ZED ids differ
            x, y = 18.0, 0.0
            for i in range(6):
                for name in ("left", "right"):
                    # express the ego-frame car in this camera's frame by inverting its mount
                    m = node.cam_mounts[name]
                    cors_ego = box_corners(x, y, 4.6, 1.9, 1.5, 0.0)
                    cors_cam = (cors_ego - m.t) @ m.R
                    msg = NS(objects=[zed_obj("Vehicle", "CAR", 5 if name == "left" else 99, cors_cam)])
                    cb[f"/{name}/zed_node/obj_det/objects"](msg)
                time.sleep(0.07)

            cb["/livox/lidar"](livox_msg(ground.astype(np.float32)))  # LiDAR streams, so the newest frame is fresh
            got = asyncio.run(receive(1, tick))[0]
            self.assertEqual(set(got), {"t", "ego", "objects", "lanes", "path", "points"})
            self.assertEqual(len(got["objects"]), 1)
            o = got["objects"][0]
            self.assertAlmostEqual(o["x"], 18.0, delta=0.15); self.assertAlmostEqual(o["y"], 0.0, delta=0.15)
            self.assertAlmostEqual(o["l"], 4.6, delta=0.3); self.assertEqual(o["cls"], "car")
            self.assertGreater(got["ego"]["speed"], 3.0)
            self.assertEqual(len(got["points"]) % 3, 0)
            self.assertGreater(len(got["points"]), 300)
            zs = got["points"][2::3]
            self.assertAlmostEqual(float(np.median(zs)), 0.0, delta=0.05)  # ground ends up at z = 0 in the ego frame
            self.assertTrue(all(isinstance(v, (int, float)) for v in got["points"][:30]))
            self.assertGreater(len(got["path"]), 5)
            node.status()
            self.assertFalse([l for l in node.get_logger().lines if l[0] == "error"], node.get_logger().lines)
        finally:
            node.server.stop()

    def test_bad_input_does_not_raise(self):
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 1, "ui_port": 0, "lidar.ground_check_period": 0.0,
                                        "zed.objects_enabled": True, "ego.odom_source": "topic", "ego.odom_topic": "/zed/zed_node/odom"}
        node = ros2_bridge.Bridge()
        try:
            cb = {t: c for _, t, c, _ in node.subs}
            cb["/livox/lidar"](NS(data=b"\x00" * 10, fields=[], point_step=26, width=5, height=1, is_bigendian=False))
            cb["/zed/zed_node/obj_det/objects"](NS(objects=[NS()]))
            cb["/zed/zed_node/odom"](NS())
            node.tick()
            self.assertEqual(len([l for l in node.get_logger().lines if l[0] == "error"]), 3)
        finally:
            node.server.stop()


class LidarOnlyTest(unittest.TestCase):
    """One MID-360, no usable camera: objects, speed and path all come from the LiDAR."""

    def run_drive(self, overrides, seconds=5.0, speed=8.0):
        from drive_sim import drive
        base = {"ws_host": "127.0.0.1", "ws_port": PORT + 2, "ui_port": 0, "lidar.ground_check_period": 0.0}
        ros_stubs.FakeNode.overrides = {**base, **overrides}
        node = ros2_bridge.Bridge()
        try:
            cb = {t: c for _, t, c, _ in node.subs}
            tick = [c for p, c in node.timers if abs(p - 0.1) < 1e-9][0]
            self.assertEqual({t for _, t, _, _ in node.subs}, {"/livox/lidar"})  # nothing else needed
            mount = ros2_bridge.core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
            frames = list(drive(mount, speed, 0.0, seconds))
            clock = [1000.0]
            node._now = lambda: clock[0]  # run on simulated time: the tracker sees the same dt as the simulated world
            last = None

            async def go():
                import websockets
                async with websockets.connect(f"ws://127.0.0.1:{PORT + 2}") as ws:
                    await asyncio.sleep(0.2)
                    msg = None
                    for t, _, _, pts in frames:
                        clock[0] = 1000.0 + t
                        cb["/livox/lidar"](livox_msg(pts, stamp=clock[0]))
                        tick()
                        msg = json.loads(await asyncio.wait_for(ws.recv(), 5))
                    return msg
            last = asyncio.run(go())
            self.assertFalse([l for l in node.get_logger().lines if l[0] == "error"], node.get_logger().lines)
            return node, last
        finally:
            node.server.stop()

    def check_scene(self, last, ego_speed):
        self.assertAlmostEqual(last["ego"]["speed"], ego_speed, delta=1.0)
        cars = [o for o in last["objects"] if o["cls"] in ("car", "suv") and 4 < o["x"] < 22 and 3 < abs(o["y"]) < 7]  # beyond ~25 m only part of a car is seen and its box centre drifts
        self.assertGreaterEqual(len(cars), 2, last["objects"])
        for o in cars:  # parked cars: over-ground velocity must be ~0 once the ego speed is subtracted
            self.assertLess(abs(o["vx"]), 2.0, o)
            self.assertLess(abs(o["vy"]), 1.5, o)
        self.assertGreater(len(last["points"]), 600)
        self.assertGreater(len(last["path"]), 5)

    def test_fixed_speed_source(self):
        node, last = self.run_drive({"ego.fixed_speed": 8.0})
        self.check_scene(last, 8.0)

    def test_kiss_icp_source(self):
        try:
            import kiss_icp  # noqa: F401
        except ImportError:
            self.skipTest("kiss-icp not installed")
        node, last = self.run_drive({})
        self.check_scene(last, 8.0)

    def test_missing_kiss_icp_is_reported_not_fatal(self):
        import builtins
        real = builtins.__import__

        def fake(name, *a, **k):
            if name.startswith("kiss_icp"):
                raise ImportError("no kiss_icp")
            return real(name, *a, **k)
        builtins.__import__ = fake
        sys.modules.pop("lidar_odometry", None)
        try:
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 3, "ui_port": 0}
            node = ros2_bridge.Bridge()
            node.server.stop()
        finally:
            builtins.__import__ = real
        self.assertTrue(any("kiss-icp" in m for lvl, m in node.get_logger().lines if lvl == "error"), node.get_logger().lines)
        self.assertEqual(node.ego.speed(time.monotonic()), 0.0)


class CameraLabelsTest(unittest.TestCase):
    """One MID-360 plus a mono camera: a fake detector that 'sees' the parked cars of the simulated world (what a good 2D
    detector would report; the real network is checked separately) labels the LiDAR boxes. Walls and poles are not
    detected, so they must not end up labelled as vehicles."""

    W, H = 960, 600
    LAT = 0.12  # the picture is this much older than the LiDAR frame it is processed with

    def run_drive(self, labels, seconds=6.0, speed=8.0, port_off=10, **extra):
        import tempfile
        from unittest import mock
        from drive_sim import drive, world_boxes, to_ego_frame
        from camera_geometry import CameraModel, Intrinsics, box_corners as gbox, overlap_frac
        import camera_fusion as cf
        K = Intrinsics(480.0, 480.0, 480.0, 300.0, self.W, self.H)
        cam_mount = [0.0, 0.0, 0.6, 0.0, 0.0, 0.0]
        model = CameraModel(K, ros2_bridge.core.Mount.from_list(cam_mount))
        boxes = world_boxes()
        state = {"ex": 0.0}

        class FakeYolox:
            size = 416

            def __init__(self, *a, **k):
                pass

            def detect(self, img):
                ego = to_ego_frame(boxes, state["ex"], 0.0, 0.0)
                projs = []
                for cx, cy, yaw, l, w, h in ego:
                    if abs(l - 4.6) > 0.01 or cx < 1.0:
                        continue  # only the parked cars (poles and walls are not something a COCO detector reports)
                    pr = model.project_box(gbox(cx, cy, yaw, l, w, h))
                    if pr is not None and pr.visible > 0.5:
                        projs.append((pr.depth, pr))
                dets = []
                for depth, pr in sorted(projs, key=lambda q: q[0]):
                    if any(overlap_frac(pr.box, o.box) > 0.6 for _, o in projs if o.depth < depth - 0.5):
                        continue
                    x1, y1, x2, y2 = pr.box
                    cxm, cym, hw, hh = (x1 + x2) / 2, (y1 + y2) / 2, (x2 - x1) / 2 * 0.93, (y2 - y1) / 2 * 0.93
                    dets.append(cf.Det2D("car", 0.85, (cxm - hw, cym - hh, cxm + hw, cym + hh)))
                return dets

        model_file = os.path.join(tempfile.mkdtemp(), "fake.onnx")
        with open(model_file, "wb") as fh:
            fh.write(b"x")
        base = {"ws_host": "127.0.0.1", "ws_port": PORT + port_off, "ui_port": 0, "lidar.ground_check_period": 0.0, "ego.fixed_speed": speed}
        ros_stubs.FakeNode.overrides = {**base, **extra, **({"labels.enabled": True, "labels.model": model_file, "labels.mount": cam_mount,
                                                              "labels.max_fps": 20.0, "labels.miss_limit": 6} if labels else {})}
        with mock.patch("importlib.util.find_spec", return_value=object()), mock.patch.object(ros2_bridge.camera_detector, "YoloxOnnx", FakeYolox):
            node = ros2_bridge.Bridge()
        try:
            cb = {t: c for _, t, c, _ in node.subs}
            tick = [c for p, c in node.timers if abs(p - 0.1) < 1e-9][0]
            poll = [c for p, c in node.timers if abs(p - 0.05) < 1e-9]
            mount = ros2_bridge.core.Mount.from_list([-0.2, 0.0, 0.6, 0.0, 0.0, 0.0])
            clock = [1000.0]
            node._now = lambda: clock[0]
            node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=int(clock[0] * 1e9)))
            if labels:
                self.assertEqual({t for _, t, _, _ in node.subs}, {"/livox/lidar", "/zed/zed_node/rgb/color/rect/image",
                                                                   "/zed/zed_node/rgb/color/rect/camera_info"})
                cb["/zed/zed_node/rgb/color/rect/camera_info"](NS(k=[480.0, 0, 480.0, 0, 480.0, 300.0, 0, 0, 1.0], d=[0.0] * 5, width=self.W, height=self.H))
                for _ in range(200):
                    if node.worker.ready.is_set():
                        break
                    time.sleep(0.01)
                self.assertTrue(node.worker.ready.is_set(), node.worker.error)
            image = bytes(self.W * self.H * 3)

            async def go():
                import websockets
                async with websockets.connect(f"ws://127.0.0.1:{PORT + port_off}") as ws:
                    await asyncio.sleep(0.2)
                    msg = None
                    for t, _, _, pts in drive(mount, speed, 0.0, seconds):
                        clock[0] = 1000.0 + t
                        if labels:
                            t_img = clock[0] - self.LAT
                            state["ex"] = speed * (t - self.LAT)
                            before = node.worker.frames
                            cb["/zed/zed_node/rgb/color/rect/image"](NS(
                                header=NS(stamp=NS(sec=int(t_img), nanosec=int((t_img % 1) * 1e9))), encoding="bgr8",
                                height=self.H, width=self.W, step=self.W * 3, data=image))
                            for _ in range(500):  # let the detector thread finish this frame
                                if node.worker.frames > before:
                                    break
                                await asyncio.sleep(0.002)
                        cb["/livox/lidar"](livox_msg(pts, stamp=clock[0]))
                        if labels:
                            poll[0]()
                        tick()
                        msg = json.loads(await asyncio.wait_for(ws.recv(), 5))
                    return msg
            last = asyncio.run(go())
            errors = [l for l in node.get_logger().lines if l[0] == "error"]
            self.assertFalse(errors, errors)
            return node, last
        finally:
            node.server.stop()
            if getattr(node, "worker", None) is not None:
                node.worker.stop()

    @staticmethod
    def parked(last):
        return [o for o in last["objects"] if 4 < o["x"] < 22 and 3 < abs(o["y"]) < 7]

    def test_cars_are_labelled_and_walls_are_not_vehicles(self):
        gate_off = {"lidar_objects.vehicle_gate": False, "lidar_objects.vehicle_evidence": False}  # the gate and the evidence rules already remove most wall 'trucks'; this test is about the camera doing it
        # 7 s: a track must be seen for ~0.6 s of camera frames before the policy acts, and the steadier tracker keeps a track's age honest
        _, base = self.run_drive(False, seconds=7.0, **gate_off)
        node, lab = self.run_drive(True, seconds=7.0, port_off=19, **{"labels.unconfirmed": "unknown"}, **gate_off)
        cars = [o for o in self.parked(lab) if o["cls"] in ("car", "suv", "van")]
        self.assertGreaterEqual(len(cars), 2, lab["objects"])
        for o in cars:
            self.assertLess(abs(o["vx"]), 2.0, o)
        # walls and far-side clutter: every big vehicle-class box in view that the camera does not see falls back to 'unknown'
        heavy = lambda msg: [o for o in msg["objects"] if o["cls"] in ("truck", "bus") and o["x"] > 5]
        self.assertGreater(len(heavy(base)), 0, "the scene should produce wall-like 'trucks' without the camera")
        # (a wall behind parked cars, or at the very edge of the picture, gets no verdict, so not every one of them changes)
        self.assertLess(len(heavy(lab)), len(heavy(base)), (heavy(base), heavy(lab)))
        node.status()
        info = " ".join(m for lvl, m in node.get_logger().lines if lvl == "info")
        self.assertIn("camera labels:", info)

    def test_vehicle_gate_removes_wall_trucks_without_a_camera(self):
        heavy = lambda msg: [o for o in msg["objects"] if o["cls"] in ("truck", "bus") and o["x"] > 5]
        _, gated = self.run_drive(False, port_off=20, **{"lidar_objects.vehicle_evidence": False})      # the gate alone: the evidence rules have their own tests
        _, raw = self.run_drive(False, port_off=21, **{"lidar_objects.vehicle_gate": False, "lidar_objects.vehicle_evidence": False})
        self.assertGreater(len(heavy(raw)), len(heavy(gated)), (heavy(raw), heavy(gated)))

    def test_unconfirmed_keep_leaves_lidar_classes_alone(self):
        _, base = self.run_drive(False, port_off=11)
        _, lab = self.run_drive(True, port_off=12)  # default policy: keep
        heavy = lambda msg: sorted(o["cls"] for o in msg["objects"] if o["x"] > 5 and o["cls"] in ("truck", "bus"))
        self.assertGreaterEqual(len(heavy(lab)), len(heavy(base)) - 2)

    def test_missing_model_or_runtime_is_reported_not_fatal(self):
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 13, "ui_port": 0, "labels.enabled": True,
                                        "labels.model": "/nonexistent/yolox.onnx"}
        node = ros2_bridge.Bridge()
        node.server.stop()
        self.assertFalse(node.labels_on)
        self.assertTrue(any("camera labels are off" in m for lvl, m in node.get_logger().lines if lvl == "error"), node.get_logger().lines)
        self.assertEqual({t for _, t, _, _ in node.subs}, {"/livox/lidar"})

    def test_bad_label_settings_with_labels_off_do_not_stop_the_node(self):
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 15, "ui_port": 0, "labels.unconfirmed": "Maybe", "labels.miss_limit": "x"}
        node = ros2_bridge.Bridge()
        node.server.stop()
        self.assertEqual(node.tracker.unconfirmed, "keep")
        self.assertEqual([l for l in node.get_logger().lines if l[0] == "error" and "labels" in l[1]], [])  # the feature is off: nothing to complain about
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 16, "ui_port": 0, "labels.unconfirmed": " DROP "}
        node = ros2_bridge.Bridge()
        node.server.stop()
        self.assertEqual(node.tracker.unconfirmed, "drop")  # case and spaces are forgiven

    def test_mistyped_choice_settings_stop_the_node_with_a_clear_message(self):
        base = {"ws_host": "127.0.0.1", "ws_port": PORT + 20, "ui_port": 0}
        for key, bad in (("ego.odom_source", "kiss-icp"), ("ego.odom_source", "odom"), ("ego.odom_frame", "cam"),
                         ("lidar.msg_type", "pointcloud"), ("lidar.msg_type", "livox"), ("zed.velocity_source", "absolute")):
            ros_stubs.FakeNode.overrides = {**base, key: bad}
            with self.assertRaises(ros2_bridge.ConfigError, msg=f"{key}={bad}") as cm:
                ros2_bridge.Bridge()
            self.assertIn(key, str(cm.exception))
            self.assertIn(repr(bad), str(cm.exception))
        # the check runs before the servers start: the port was never opened, so a correct run can still use it
        ros_stubs.FakeNode.overrides = {**base, "ego.odom_source": " Topic ", "ego.odom_frame": "CAMERA", "lidar.msg_type": "Custom"}
        node = ros2_bridge.Bridge()  # case and spaces are forgiven
        node.server.stop()
        self.assertIn("/Odometry", {t for _, t, _, _ in node.subs})  # " Topic " was understood as topic
        self.assertTrue(any("lidar.msg_type=custom" in m for lvl, m in node.get_logger().lines if lvl == "error"))  # "Custom" as custom

    def _node_with(self, port_off, **extra):
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + port_off, "ui_port": 0, **extra}
        node = ros2_bridge.Bridge()
        node.server.stop()
        return node

    def test_the_tracker_settings_reach_the_tracker_and_a_bad_one_never_stops_the_node(self):
        node = self._node_with(53)
        self.assertTrue(node.tracker.foliage_tidy, "on by default")
        self.assertEqual((node.tracker.FOL_CAP, node.tracker.FOL_MIN_HITS, node.tracker.FOL_COAST, node.tracker.MAX_OBJECTS), (5.0, 12, 8.0, 150))
        node = self._node_with(54, **{"tracker.foliage_tidy": False, "tracker.foliage_max_size": 4.5, "tracker.foliage_min_hits": 3, "tracker.foliage_coast": 0.0,
                                      "tracker.max_objects": 0})
        self.assertFalse(node.tracker.foliage_tidy)
        self.assertEqual((node.tracker.FOL_CAP, node.tracker.FOL_MIN_HITS, node.tracker.FOL_COAST, node.tracker.MAX_OBJECTS), (4.5, 3, 0.0, 0))
        for off, (key, bad) in enumerate((("tracker.foliage_tidy", "maybe"), ("tracker.foliage_max_size", "big"), ("tracker.foliage_max_size", 99.0),
                                          ("tracker.foliage_min_hits", 2.5), ("tracker.foliage_coast", -1.0), ("tracker.max_objects", True),
                                          ("tracker.max_objects", float("nan")))):
            node = self._node_with(55 + off, **{key: bad})
            errs = [m for lvl, m in node.get_logger().lines if lvl == "error" and key in m]
            self.assertEqual(len(errs), 1, (key, bad, errs))
            self.assertEqual(node.tracker.foliage_tidy, key != "tracker.foliage_tidy", (key, bad))   # a bad flag leaves the tidy off, a bad number its default
            self.assertEqual(node.tracker.FOL_CAP, 5.0)
            self.assertEqual(node.tracker.MAX_OBJECTS, 150)

    def test_the_grey_gate_settings_reach_the_tracker_and_a_bad_one_never_stops_the_node(self):
        node = self._node_with(76)
        self.assertTrue(node.tracker.grey_gate, "on by default")
        self.assertEqual(node.tracker.grey_cfg.age, 1.5)
        self.assertIsNotNone(node.tracker.grey_context, "the layers are on by default: the gate asks them")
        node = self._node_with(77, **{"tracker.grey_gate": False, "tracker.grey_age": 3.0})
        self.assertFalse(node.tracker.grey_gate)
        self.assertEqual(node.tracker.grey_cfg.age, 3.0)
        self.assertIsNone(node.tracker.grey_context)
        for off, (key, bad) in enumerate((("tracker.grey_gate", "maybe"), ("tracker.grey_age", "slow"), ("tracker.grey_age", 99.0), ("tracker.grey_age", -1.0),
                                          ("tracker.grey_age", float("nan")), ("tracker.grey_age", True))):
            node = self._node_with(78 + off, **{key: bad})
            errs = [m for lvl, m in node.get_logger().lines if lvl == "error" and key in m]
            self.assertEqual(len(errs), 1, (key, bad, errs))
            self.assertTrue(node.tracker.grey_gate, (key, bad))             # a bad flag leaves the gate ON, a bad number its default
            self.assertEqual(node.tracker.grey_cfg.age, 1.5, (key, bad))

    def test_the_context_the_node_gives_the_grey_gate_never_raises(self):
        node = self._node_with(84)
        od, fol, wd = node._grey_context(5.0, 1.0, 1.0)
        self.assertEqual((od, fol, wd), (None, 0.0, None))                   # nothing seen yet
        node._structs.outline_distance = lambda x, y: 1 / 0
        self.assertEqual(node._grey_context(5.0, 1.0, 1.0), (None, 0.0, None))

    def test_the_grey_context_asks_each_layer_for_the_right_thing_at_the_right_place(self):
        node = self._node_with(85)
        self.assertTrue(node.structs_on and node.crowns_on)
        node._structs.outline_distance = lambda x, y: 1.25 if (x, y) == (10.0, 3.0) else None   # (x, y) of the ego frame, in this order
        node._structs.pose = [0.0, 0.0, 0.0]
        node._structs._tall = (np.array([10.0, 10.1]), np.array([3.0, 3.1]))                      # the box's own column, at world (10, 3)
        node._crowns.pose = [0.0, 0.0, 0.0]
        c = node._crowns.cfg.cell
        node._crowns._fol = (np.full((6, 6), 5.0, np.float32), int(math.floor(10.0 / c)) - 3, int(math.floor(3.0 / c)) - 3)     # a patch of 6 x 6 cells around (10, 3)
        od, fol, wd = node._grey_context(10.0, 3.0, 1.0)
        self.assertEqual(od, 1.25)                                          # the outline layer, to its own question
        self.assertGreater(fol, 5.0)                                        # the crown layer: foliage evidence at the place
        self.assertEqual(fol, node._crowns.foliage_near(10.0, 3.0, 1.0))    # ... within the radius the gate asked for
        self.assertLess(node._crowns.foliage_near(10.0, 3.0, 0.1), fol)
        self.assertAlmostEqual(wd, 0.0, places=6)                           # the tall column of the structure layer, as a point ...
        od, fol, wd = node._grey_context(3.0, 10.0, 1.0)                    # the mirrored place knows nothing (x and y are not swapped)
        self.assertEqual((od, fol), (None, 0.0))
        self.assertIsNone(wd)
        node.structs_on = False
        self.assertEqual(node._grey_context(10.0, 3.0, 1.0)[0::2], (None, None))        # a layer that is off says nothing, the other one still does
        self.assertGreater(node._grey_context(10.0, 3.0, 1.0)[1], 5.0)
        node.structs_on, node.crowns_on = True, False
        self.assertEqual(node._grey_context(10.0, 3.0, 1.0)[1], 0.0)
        self.assertEqual(node._grey_context(10.0, 3.0, 1.0)[0], 1.25)

    def test_unknown_setting_names_are_reported_with_a_suggestion_and_the_bridge_runs(self):
        node = self._node_with(22, **{"ego.odom_sorce": "topic", "lidar.mout": [0.0] * 6, "labels.unconfirmd": "drop", "completely_made_up": 1})
        errs = [m for lvl, m in node.get_logger().lines if lvl == "error" and "unknown setting" in m]
        self.assertEqual(len(errs), 4, errs)
        self.assertTrue(any("'ego.odom_sorce'" in m and "did you mean 'ego.odom_source'?" in m for m in errs), errs)
        self.assertTrue(any("'lidar.mout'" in m and "did you mean 'lidar.mount'?" in m for m in errs), errs)
        self.assertTrue(any("'completely_made_up'" in m and "did you mean" not in m for m in errs), errs)
        self.assertTrue(all("strict_settings" in m for m in errs))

    def test_known_names_are_not_reported(self):
        node = self._node_with(23, **{"use_sim_time": False, "qos_overrides./x.publisher.depth": 5, "cameras": ["zed_left", "zed_right"],
                                      "camera.zed_left.topic": "/a", "camera.zed_right.mount": [0.0] * 6, "ego.odom_camera": "front",
                                      "camera.front.mount": [0.0] * 6, "strict_settings": True, "labels.trt_cache": "/x",
                                      "ego.odom_source": "topic", "ego.odom_frame": "camera"})
        self.assertEqual([l for l in node.get_logger().lines if "unknown setting" in l[1] or "cannot list" in l[1]], [])
        # a leftover camera.zed.mount next to cameras: [zed_left, zed_right] is a typo-in-waiting and is reported
        node = self._node_with(31, **{"cameras": ["zed_left"], "camera.zed.mount": [0.0] * 6})
        self.assertEqual(len([m for lvl, m in node.get_logger().lines if "unknown setting 'camera.zed.mount'" in m]), 1)

    def test_camera_settings_for_a_camera_not_in_the_list_are_reported(self):
        node = self._node_with(24, **{"cameras": ["zed"], "camera.zedd.mount": [0.0] * 6})
        errs = [m for lvl, m in node.get_logger().lines if lvl == "error" and "unknown setting" in m]
        self.assertEqual(len(errs), 1, errs)
        self.assertIn("'zedd' is not listed in `cameras`", errs[0])

    def test_strict_settings_stops_the_node_before_any_port_opens(self):
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 25, "ui_port": 0, "strict_settings": True,
                                        "ego.odom_sorce": "topic", "rate_hzz": 5.0}
        with self.assertRaises(ros2_bridge.ConfigError) as cm:
            ros2_bridge.Bridge()
        self.assertIn("'ego.odom_sorce'", str(cm.exception))
        self.assertIn("'rate_hzz'", str(cm.exception))
        node = self._node_with(25)  # the port was never opened, so this one can use it

    def test_missing_override_list_is_said_once_not_silent(self):
        from unittest import mock
        with mock.patch.object(ros_stubs.FakeNode, "_parameter_overrides", None):
            node = self._node_with(26, **{"ego.odom_sorce": "topic"})
            warns = [m for lvl, m in node.get_logger().lines if lvl == "warn" and "cannot list the given settings" in m]
            self.assertEqual(len(warns), 1, node.get_logger().lines)
            self.assertEqual([m for lvl, m in node.get_logger().lines if "unknown setting" in m], [])
            with self.assertRaises(ros2_bridge.ConfigError) as cm:  # strict cannot be honoured: say so instead of ignoring it
                self._node_with(26, **{"strict_settings": True})
            self.assertIn("strict_settings", str(cm.exception))

    def test_newer_rclpy_with_a_public_getter_is_used(self):
        from unittest import mock
        with mock.patch.object(ros_stubs.FakeNode, "_parameter_overrides", None), \
                mock.patch.object(ros_stubs.FakeNode, "get_parameter_overrides", lambda self: {"ego.odom_sorce": NS(value=1), "rate_hz": NS(value=10.0)}, create=True):
            node = self._node_with(32, **{"ego.odom_sorce": 1})
        errs = [m for lvl, m in node.get_logger().lines if "unknown setting" in m]
        self.assertEqual(len(errs), 1, errs)
        self.assertIn("'ego.odom_sorce'", errs[0])

    def test_no_settings_at_all_is_said(self):
        from unittest import mock
        with mock.patch.object(ros2_bridge.Bridge, "_given_settings", lambda self: {}):
            node = self._node_with(33)
        self.assertTrue(any(lvl == "warn" and "no settings were given" in m for lvl, m in node.get_logger().lines))

    def test_strict_settings_must_be_a_real_true_or_false(self):
        node = self._node_with(34, **{"strict_settings": "false", "ego.odom_sorce": 1})  # quoted false is false, not truthy text
        self.assertTrue(any("unknown setting" in m for _, m in node.get_logger().lines))
        with self.assertRaises(ros2_bridge.ConfigError) as cm:
            self._node_with(34, **{"strict_settings": "maybe"})
        self.assertIn("true or false", str(cm.exception))

    def test_duplicate_camera_names_are_declared_once(self):
        # the stub now raises like real rclpy when a name is declared twice
        node = self._node_with(35, **{"zed.objects_enabled": True, "cameras": ["zed", "zed", "other"]})
        self.assertEqual(sorted(node.cam_mounts), ["other", "zed"])
        node = self._node_with(36, **{"zed.objects_enabled": True, "cameras": "front"})  # a bare name is one camera, not f-r-o-n-t
        self.assertEqual(list(node.cam_mounts), ["front"])

    def test_impossible_port_numbers_are_config_errors(self):
        for kw, text in (({"ui_port": 70000}, "ui_port: 70000"), ({"ws_port": -1}, "ws_port: -1"), ({"ws_port": 70000}, "ws_port: 70000"),
                         ({"ui_port": PORT + 37, "ws_port": PORT + 37}, "both")):
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 37, "ui_port": 0, **kw}
            with self.assertRaises(ros2_bridge.ConfigError, msg=str(kw)) as cm:
                ros2_bridge.Bridge()
            self.assertIn(text, str(cm.exception))

    def test_main_prints_one_line_and_exits_2_for_a_bad_setting(self):
        import contextlib
        import io
        for extra, text in (({"ego.odom_source": "kiss"}, "ego.odom_source: 'kiss' is not valid"), ({"ui_port": 70000}, "ui_port: 70000"),
                            ({"strict_settings": True, "rate_hzz": 5}, "unknown setting 'rate_hzz'")):
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 38, "ui_port": 0, **extra}
            err = io.StringIO()
            old = sys.argv
            sys.argv = ["ros2_bridge.py"]
            try:
                with contextlib.redirect_stderr(err), self.assertRaises(SystemExit) as cm:
                    ros2_bridge.main()
            finally:
                sys.argv = old
            self.assertEqual(cm.exception.code, 2)
            self.assertTrue(err.getvalue().startswith("av_viz_bridge: cannot start: "), err.getvalue())
            self.assertIn(text, err.getvalue())
            self.assertEqual(err.getvalue().count("\n"), 1, err.getvalue())  # one line, no traceback

    @staticmethod
    def _wait_port_free(port, seconds=3.0):
        import socket
        end = time.monotonic() + seconds
        while True:
            s = socket.socket()
            try:
                s.bind(("127.0.0.1", port))
                return True
            except OSError:
                if time.monotonic() > end:
                    return False
                time.sleep(0.05)
            finally:
                s.close()

    ZED_ON = {"zed.objects_enabled": True, "cameras": ["zed"]}

    def test_wrong_kind_of_value_is_a_one_line_config_error_and_leaves_no_port_open(self):
        nan, ZED_ON = float("nan"), self.ZED_ON
        cases = [  # (setting, bad value, extra settings it needs)
            ("rate_hz", "fast", {}), ("rate_hz", 0, {}), ("rate_hz", -5, {}), ("rate_hz", True, {}), ("rate_hz", nan, {}),
            ("rate_hz", [10.0], {}), ("rate_hz", 1e9, {}),
            ("ws_port", "8765", {}), ("ws_port", 2.5, {}), ("ui_port", "x", {}), ("ws_host", "", {}), ("ws_host", 5, {}),
            ("ui_dir", 7, {}), ("ego.length", [4.7], {}), ("ego.width", 0, {}),
            ("lidar.max_points", 0, {}), ("lidar.max_points", 2.5, {}), ("lidar.max_range", "far", {}), ("lidar.voxel", -1.0, {}),
            ("lidar.ground_check_period", "15", {}), ("lidar.ground_check_period", -1.0, {}),
            ("lidar.mount", [0.0] * 5, {}), ("lidar.mount", "1,2,3,4,5,6", {}), ("lidar.mount", [0.0, 0.0, nan, 0.0, 0.0, 0.0], {}),
            ("lidar.mount", [0.0, 0.0, "a", 0.0, 0.0, 0.0], {}), ("lidar.mount", [True] * 6, {}), ("lidar.mount", 3.0, {}),
            ("lidar.topic", "", {}), ("lidar.topic", "/my topic", {}), ("lidar.topic", "/a//b", {}), ("lidar.topic", "/a/", {}),
            ("lidar.topic", "/1abc", {}), ("lidar.topic", 5, {}),
            ("lidar_objects.enabled", "yes", {}), ("lidar_objects.enabled", 1, {}), ("lidar_objects.keep_unknown", "", {}),
            ("lidar_objects.max_range", 0, {}),
            ("labels.enabled", "maybe", {}), ("ego.predict_path", 2, {}), ("ego.kiss_deskew", "no", {}),
            ("ego.fixed_speed", "fast", {}), ("ego.kiss_threads", 0, {}), ("ego.kiss_voxel", 0.0, {}), ("ego.kiss_max_range", nan, {}),
            ("ego.odom_topic", "bad topic", {"ego.odom_source": "topic"}),
            ("ego.odom_camera", "a b", {"ego.odom_source": "topic", "ego.odom_frame": "camera"}),
            ("zed.objects_enabled", "no", {}), ("ws_port", 0, {}), ("lidar.mount", [0.0, 0.0, 2000.0, 0.0, 0.0, 0.0], {}),
            ("lidar.topic", "~foo", {}), ("lidar.topic", "/a{b", {}), ("lidar.topic", "/{foo}/x", {}), ("lidar.topic", "/a{node}", {}),
            ("cameras", ["2front"], ZED_ON), ("cameras", ["zed\n"], ZED_ON),
            ("zed.min_confidence", 500.0, ZED_ON), ("zed.drop_classes", "bag", ZED_ON), ("zed.drop_classes", [1, 2], ZED_ON),
            ("cameras", ["a b"], ZED_ON), ("cameras", 5, ZED_ON), ("cameras", [1], ZED_ON),
            ("camera.zed.topic", "bad topic", ZED_ON), ("camera.zed.mount", [1.0, 2.0], ZED_ON),
        ]
        from unittest import mock
        before_servers = {"rate_hz", "ws_port", "ui_port", "ws_host", "ui_dir", "ego.length", "ego.width"}  # refused before anything opens
        real_start = ros2_bridge.FeedServer.start
        for key, bad, needs in cases:
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 40, "ui_port": 0, **needs, key: bad}
            with mock.patch.object(ros2_bridge.FeedServer, "start", autospec=True, side_effect=real_start) as started:
                with self.assertRaises(ros2_bridge.ConfigError, msg=f"{key}={bad!r}") as cm:
                    ros2_bridge.Bridge()
            msg = str(cm.exception)
            self.assertTrue(msg.startswith(f"{key}: "), f"{key}={bad!r}: {msg}")
            self.assertNotIn("\n", msg)
            self.assertLess(len(msg), 250, msg)
            self.assertEqual(started.called, key not in before_servers, f"{key}={bad!r}: servers started or not as expected")
            self.assertTrue(self._wait_port_free(PORT + 40), f"port still open after {key}={bad!r}")  # a refusal after the servers opened closes them again

    def test_the_messages_say_what_to_write(self):
        def msg(**kw):
            self.assertTrue(self._wait_port_free(PORT + 46))  # an earlier refusal may still be closing its port
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 46, "ui_port": 0, **kw}
            with self.assertRaises(ros2_bridge.ConfigError) as cm:
                ros2_bridge.Bridge()
            return str(cm.exception)
        self.assertEqual(msg(rate_hz="fast"), "rate_hz: 'fast' is not valid; use a number from 0.1 to 1000")
        self.assertEqual(msg(ws_port=0), "ws_port: 0 is not valid; use a whole number from 1 to 65535")
        self.assertEqual(msg(**{"lidar.max_points": 2.5}), "lidar.max_points: 2.5 is not valid; use a whole number from 1 to 500000")
        self.assertEqual(msg(**{"lidar_objects.enabled": "yes"}), "lidar_objects.enabled: 'yes' is not valid; use true or false")
        self.assertIn("e.g. [x, y, z, roll, pitch, yaw]", msg(**{"lidar.mount": "1,2,3,4,5,6"}))
        self.assertIn("between -1000 and 1000", msg(**{"lidar.mount": [0.0, 0.0, 2000.0, 0.0, 0.0, 0.0]}))
        self.assertIn('e.g. ["bag", "sport"]', msg(**{"zed.objects_enabled": True, "zed.drop_classes": "bag"}))
        self.assertIn("no / at the end", msg(**{"lidar.topic": "/a/"}))
        self.assertLess(len(msg(rate_hz=10 ** 400)), 120)  # a huge value is cut short in the message

    def test_every_limit_is_enforced_at_both_ends(self):
        # (setting, lowest allowed, highest allowed, extra settings needed). Just outside either end is refused, the ends themselves work.
        limits = [("rate_hz", 0.1, 1000.0, {}), ("ego.length", 0.5, 30.0, {}), ("ego.width", 0.3, 10.0, {}),
                  ("lidar.max_points", 1, 500000, {}), ("lidar.max_range", 1.0, 500.0, {}), ("lidar.voxel", 0.0, 5.0, {}),
                  ("lidar.ground_check_period", 0.0, 1e6, {}), ("lidar_objects.max_range", 1.0, 500.0, {}),
                  ("ego.fixed_speed", -1000.0, 1000.0, {}), ("ego.kiss_max_range", 1.0, 1000.0, {}), ("ego.kiss_voxel", 0.01, 10.0, {}),
                  ("ego.kiss_threads", 1, 256, {}), ("zed.min_confidence", 0.0, 100.0, self.ZED_ON)]
        for key, lo, hi, needs in limits:
            step = 1 if isinstance(lo, int) else 1e-6 * max(1.0, abs(hi))
            for bad in (lo - step, hi + step):
                self.assertTrue(self._wait_port_free(PORT + 47))
                ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 47, "ui_port": 0, **needs, key: bad}
                with self.assertRaises(ros2_bridge.ConfigError, msg=f"{key}={bad}") as cm:
                    ros2_bridge.Bridge()
                self.assertTrue(str(cm.exception).startswith(f"{key}: "), str(cm.exception))
            for ok in (lo, hi):
                self.assertTrue(self._wait_port_free(PORT + 52), f"{key}: port still held")
                self._node_with(52, **needs, **{key: ok})  # raises if the end of the range is refused
        self.assertTrue(self._wait_port_free(PORT + 47))
        self.assertTrue(self._wait_port_free(PORT + 52))

    def test_topic_names_follow_the_ros_rules(self):
        rx = ros2_bridge._TOPIC_RE
        for good in ("/livox/lidar", "livox/lidar", "~", "~/odom", "/a1/b2", "/__x", "{node}/x", "/{ns}/img", "/zed/zed_node/rgb/color/rect/image"):
            self.assertTrue(rx.fullmatch(good), good)
        for bad in ("", "/", "//a", "/a//b", "/a/", "~foo", "~/", "/1a", "/a-b", "/a b", "/a}b", "/a{b", "/{", "/{foo}", "/a{node}", "/{{}}", "/a\n"):
            self.assertFalse(rx.fullmatch(bad), repr(bad))

    def test_failed_start_after_the_label_worker_started_stops_it_and_the_node(self):
        import tempfile
        from unittest import mock
        model_file = os.path.join(tempfile.mkdtemp(), "fake.onnx")
        with open(model_file, "wb") as fh:
            fh.write(b"x")
        made, orig_worker, orig_abort, aborted = [], ros2_bridge.camera_detector.DetectorWorker, ros2_bridge.Bridge._abort, []

        class Recording(orig_worker):
            def __init__(self, *a, **k):
                super().__init__(*a, **k)
                made.append(self)

        def abort(self):
            aborted.append(self)
            return orig_abort(self)
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 48, "ui_port": 0, "labels.enabled": True,
                                        "labels.model": model_file, "ego.fixed_speed": "fast"}  # the bad value is read AFTER the worker starts
        with mock.patch("importlib.util.find_spec", return_value=object()), mock.patch.object(ros2_bridge.camera_detector, "DetectorWorker", Recording), \
                mock.patch.object(ros2_bridge.Bridge, "_abort", abort):
            with self.assertRaises(ros2_bridge.ConfigError) as cm:
                ros2_bridge.Bridge()
        self.assertTrue(str(cm.exception).startswith("ego.fixed_speed: "), str(cm.exception))
        self.assertEqual(len(made), 1)
        self.assertTrue(made[0]._thread.ident is not None, "the label worker had not even started: the test proves nothing")
        self.assertTrue(made[0]._stop)
        made[0]._thread.join(5)
        self.assertFalse(made[0]._thread.is_alive())
        self.assertTrue(getattr(aborted[0], "destroyed", False), "the node was not destroyed")
        self.assertTrue(self._wait_port_free(PORT + 48))

    def test_ros_refusing_a_label_topic_turns_labels_off_not_the_bridge(self):
        import tempfile
        from unittest import mock
        model_file = os.path.join(tempfile.mkdtemp(), "fake.onnx")
        with open(model_file, "wb") as fh:
            fh.write(b"x")
        real = ros_stubs.FakeNode.create_subscription

        def refuse(self, typ, topic, cb, qos):
            if topic.endswith("camera_info"):
                raise ValueError("unknown substitution\nsecond line")
            return real(self, typ, topic, cb, qos)
        with mock.patch("importlib.util.find_spec", return_value=object()), mock.patch.object(ros_stubs.FakeNode, "create_subscription", refuse):
            node = self._node_with(49, **{"labels.enabled": True, "labels.model": model_file})
        self.assertFalse(node.labels_on)
        self.assertIsNone(node.worker)
        self.assertEqual({t for _, t, _, _ in node.subs}, {"/livox/lidar"})  # the image subscription made before the failure was removed
        errs = [m for lvl, m in node.get_logger().lines if lvl == "error" and "camera labels are off" in m]
        self.assertEqual(len(errs), 1)
        self.assertIn("labels.info_topic", errs[0])
        self.assertNotIn("\n", errs[0])
        self.assertNotIn("camera", node.counts)

    def test_ros_refusing_the_lidar_topic_is_a_one_line_config_error(self):
        from unittest import mock

        def refuse(self, typ, topic, cb, qos):
            raise ValueError("bad\ntopic")
        with mock.patch.object(ros_stubs.FakeNode, "create_subscription", refuse):
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 50, "ui_port": 0}
            with self.assertRaises(ros2_bridge.ConfigError) as cm:
                ros2_bridge.Bridge()
        self.assertEqual(str(cm.exception), "lidar.topic: could not subscribe to '/livox/lidar': ValueError: bad topic")
        self.assertTrue(self._wait_port_free(PORT + 50))

    def test_main_reports_ros_start_up_failures_without_a_traceback(self):
        import contextlib
        import io
        from unittest import mock
        cases = [("rclpy.init", mock.patch.object(ros2_bridge.rclpy, "init", side_effect=RuntimeError("bad -p\nvalue"))),
                 ("node", mock.patch.object(ros_stubs.FakeNode, "__init__", side_effect=RuntimeError("cannot parse parameters file")))]
        for what, patch in cases:
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 51, "ui_port": 0}
            err = io.StringIO()
            old, sys.argv = sys.argv, ["ros2_bridge.py"]
            try:
                with patch, contextlib.redirect_stderr(err), self.assertRaises(SystemExit) as cm:
                    ros2_bridge.main()
            finally:
                sys.argv = old
            self.assertEqual(cm.exception.code, 2, what)
            self.assertEqual(err.getvalue().count("\n"), 1, err.getvalue())
            self.assertTrue(err.getvalue().startswith("av_viz_bridge: cannot start: "), err.getvalue())
            self.assertNotIn("Traceback", err.getvalue())
        self.assertIn("--params-file", err.getvalue())
        for exc in (KeyboardInterrupt, ros2_bridge.ExternalShutdownException):  # Ctrl-C while starting: quiet exit 130
            with mock.patch.object(ros2_bridge.core, "EgoEstimator", side_effect=exc()), self.assertRaises(SystemExit) as cm:
                ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 51, "ui_port": 0}
                old, sys.argv = sys.argv, ["ros2_bridge.py"]
                try:
                    ros2_bridge.main()
                finally:
                    sys.argv = old
            self.assertEqual(cm.exception.code, 130)
        self.assertTrue(self._wait_port_free(PORT + 51))

    def test_numbers_lists_and_flags_in_the_forms_ros_hands_over_are_accepted(self):
        import array
        node = self._node_with(41, **{"rate_hz": 10, "lidar.max_points": 8000.0, "lidar.max_range": 40, "ego.length": 5,
                                      "lidar.mount": array.array("d", [-0.2, 0.0, 0.6, 0.0, 0.0, 0.0]), "lidar_objects.enabled": "false",
                                      "lidar_objects.keep_unknown": "TRUE", "zed.objects_enabled": True, "zed.drop_classes": ("bag", "sport"),
                                      "cameras": ("front", "rear"), "camera.front.mount": array.array("d", [0.0, 0.0, 0.6, 0.0, 0.0, 0.0])})
        self.assertEqual((node.rate, node.max_points, node.max_range, node.ego_dims), (10.0, 8000, 40.0, (5.0, 1.95)))
        self.assertIsInstance(node.max_points, int)
        self.assertFalse(node.lidar_objects_on)
        self.assertTrue(node.det_cfg.keep_unknown)
        self.assertEqual(node.zed_cfg["drop"], ("bag", "sport"))
        self.assertEqual(list(node.cam_mounts), ["front", "rear"])
        self.assertAlmostEqual(node.lidar_mount.t[0], -0.2)

    def test_bad_camera_label_settings_turn_labels_off_with_the_setting_named(self):
        import tempfile
        from unittest import mock
        model_file = os.path.join(tempfile.mkdtemp(), "fake.onnx")
        with open(model_file, "wb") as fh:
            fh.write(b"x")
        cases = (("labels.image_topic", "bad topic", "labels.image_topic"), ("labels.info_topic", "", "labels.info_topic"),
                 ("labels.model", 5, "labels.model"), ("labels.mount", [1.0], "labels.mount"), ("labels.min_score", 3.0, "labels.min_score"),
                 ("labels.iou_min", "x", "labels.iou_min"), ("labels.max_depth", 0, "labels.max_depth"), ("labels.threads", 0, "labels.threads"),
                 ("labels.provider", "gpu", "gpu"), ("labels.max_fps", "fast", "labels.max_fps"),
                 ("labels.latency", float("inf"), "labels.latency"), ("labels.trt_cache", 5, "labels.trt_cache"))
        for key, bad, shown in cases:
            with mock.patch("importlib.util.find_spec", return_value=object()):
                node = self._node_with(42, **{"labels.enabled": True, "labels.model": model_file, key: bad})
            self.assertFalse(node.labels_on, key)
            errs = [m for lvl, m in node.get_logger().lines if lvl == "error" and "camera labels are off" in m]
            self.assertEqual(len(errs), 1, (key, node.get_logger().lines))
            self.assertIn(shown, errs[0])
            self.assertEqual({t for _, t, _, _ in node.subs}, {"/livox/lidar"})  # no half-made label subscriptions
        with mock.patch("importlib.util.find_spec", return_value=object()):  # labels.intrinsics is only a fallback: ignored, labels stay on
            node = self._node_with(42, **{"labels.enabled": True, "labels.model": model_file, "labels.intrinsics": "abc"})
        try:
            self.assertTrue(node.labels_on)
            self.assertTrue(any(lvl == "error" and m.startswith("labels.intrinsics: 'abc' is not valid; use a list, e.g. [fx, fy, cx, cy, width, height]")
                                and m.endswith("(ignored)") for lvl, m in node.get_logger().lines), node.get_logger().lines)
        finally:
            node.worker.stop()

    def test_unexpected_start_up_error_is_one_line_plus_traceback_exit_1_and_closes_the_servers(self):
        import contextlib
        import io
        from unittest import mock
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 43, "ui_port": 0}
        err = io.StringIO()
        old = sys.argv
        sys.argv = ["ros2_bridge.py"]
        try:
            with mock.patch.object(ros2_bridge.core, "EgoEstimator", side_effect=RuntimeError("boom")):
                with contextlib.redirect_stderr(err), self.assertRaises(SystemExit) as cm:
                    ros2_bridge.main()
        finally:
            sys.argv = old
        self.assertEqual(cm.exception.code, 1)
        first = err.getvalue().splitlines()[0]
        self.assertTrue(first.startswith("av_viz_bridge: cannot start: unexpected RuntimeError: boom"), first)
        self.assertIn("Traceback", err.getvalue())  # a bug is not hidden
        self.assertTrue(self._wait_port_free(PORT + 43), "the WebSocket server was left running")

    def test_odometry_that_will_not_start_is_reported_and_the_bridge_runs(self):
        import types
        from unittest import mock
        fake = types.ModuleType("lidar_odometry")

        class Broken:
            def __init__(self, **kw):
                raise ValueError("bad config")
        fake.KissOdometry = Broken
        with mock.patch.dict(sys.modules, {"lidar_odometry": fake}):
            node = self._node_with(44)
        self.assertIsNone(node.kiss)
        self.assertTrue(any(lvl == "error" and "LiDAR odometry could not start (ValueError: bad config)" in m
                            for lvl, m in node.get_logger().lines), node.get_logger().lines)

    def test_ui_dir_without_an_index_is_warned_about(self):
        import socket
        import tempfile
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            free = probe.getsockname()[1]
        node = self._node_with(45, ui_port=free, ui_dir=tempfile.mkdtemp())
        self.assertTrue(any(lvl == "warn" and "has no index.html" in m for lvl, m in node.get_logger().lines), node.get_logger().lines)
        for off, extra in ((46, {"ui_port": free}), (47, {"ui_port": 0, "ui_dir": tempfile.mkdtemp()})):  # right folder / no UI: no warning
            node = self._node_with(off + 10, **extra)
            self.assertEqual([m for lvl, m in node.get_logger().lines if "index.html" in m], [], extra)

    def test_known_names_match_the_code_and_the_shipped_yaml(self):
        import re
        with open(ros2_bridge.__file__, encoding="utf-8") as f:
            src = f.read()
        readers = "P|_choice|_num|_text|_topic|_ident|_seq|_strings|_mount|_camera_list|_flag"
        used = set(re.findall(r'self\.(?:%s)\("([a-z_][a-z0-9_.]*)"' % readers, src))
        self.assertEqual(sorted(used - ros2_bridge.KNOWN_SETTINGS), [], "setting read by the code but missing from KNOWN_SETTINGS")
        self.assertEqual(sorted(ros2_bridge.KNOWN_SETTINGS - used), [], "name in KNOWN_SETTINGS that no code reads")
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML not installed")

        def flat(d, pre=""):
            for k, v in d.items():
                if isinstance(v, dict):
                    yield from flat(v, f"{pre}{k}.")
                else:
                    yield f"{pre}{k}", v
        with open(os.path.join(HERE, "..", "bridge_params.yaml"), encoding="utf-8") as f:
            given = dict(flat(yaml.safe_load(f)["av_viz_bridge"]["ros__parameters"]))
        given.pop("ws_port"), given.pop("ui_port"), given.pop("ws_host")  # the test supplies its own
        given["ego.odom_sorce"] = "topic"  # one deliberate typo next to the shipped file: proves the check ran, and only it is reported
        node = self._node_with(27, **given)
        errs = [m for lvl, m in node.get_logger().lines if "unknown setting" in m]
        self.assertEqual(len(errs), 1, errs)
        self.assertIn("'ego.odom_sorce'", errs[0])

    def test_miss_limit_zero_or_less_falls_back_to_8_and_is_reported_with_labels_on(self):
        for bad in (0, -3, 2.5, "x", True, float("nan"), float("inf"), 10 ** 400, "8"):
            node = self._node_with(28, **{"labels.enabled": True, "labels.model": "/nonexistent/m.onnx", "labels.miss_limit": bad,
                                          "labels.unconfirmed": "drop"})
            self.assertEqual(node.tracker.miss_limit, 8, bad)
            self.assertEqual(node.tracker.unconfirmed, "drop", bad)  # the valid setting is kept
            self.assertTrue(any(lvl == "error" and "labels.miss_limit" in m and "using 8" in m for lvl, m in node.get_logger().lines), bad)
        node = self._node_with(29, **{"labels.miss_limit": 0})  # labels off: nothing uses it, nothing to report
        self.assertEqual([l for l in node.get_logger().lines if l[0] == "error" and "labels" in l[1]], [])
        for good in (5, 8.0):
            node = self._node_with(30, **{"labels.enabled": True, "labels.model": "/nonexistent/m.onnx", "labels.miss_limit": good})
            self.assertEqual(node.tracker.miss_limit, int(good))
            self.assertEqual([l for l in node.get_logger().lines if "labels.miss_limit" in l[1]], [])

    def test_ui_port_in_use_is_a_clear_config_error(self):
        import socket
        held = socket.socket()
        held.bind(("127.0.0.1", 0))
        held.listen(1)
        try:
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 21, "ui_port": held.getsockname()[1]}
            with self.assertRaises(ros2_bridge.ConfigError) as cm:
                ros2_bridge.Bridge()
            self.assertIn("ui_port", str(cm.exception))
            self.assertIn("UI web server", str(cm.exception))
        finally:
            held.close()

    def test_status_reports_a_failed_detector_once_and_logs_the_provider(self):
        import tempfile
        from unittest import mock
        f = os.path.join(tempfile.mkdtemp(), "m.onnx")
        with open(f, "wb") as fh:
            fh.write(b"x")

        class Boom:
            def __init__(self, *a, **k):
                raise RuntimeError("cannot load")

        class Ok:
            size = 416
            providers = ["CPUExecutionProvider"]

            def __init__(self, *a, **k):
                pass

            def detect(self, img):
                return []

        for cls, port in ((Boom, 17), (Ok, 18)):
            ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + port, "ui_port": 0, "labels.enabled": True, "labels.model": f,
                                            "labels.intrinsics": [1.0, 2.0]}
            with mock.patch("importlib.util.find_spec", return_value=object()), mock.patch.object(ros2_bridge.camera_detector, "YoloxOnnx", cls):
                node = ros2_bridge.Bridge()
            try:
                self.assertTrue(any("labels.intrinsics ignored" in m for lvl, m in node.get_logger().lines))
                time.sleep(0.3)
                node.get_logger().lines.clear()
                for _ in range(3):
                    node.status()
                lines = node.get_logger().lines
                if cls is Boom:
                    self.assertEqual(len([m for lvl, m in lines if "could not start" in m]), 1)
                    self.assertFalse([m for lvl, m in lines if "still loading" in m], lines)
                else:
                    self.assertEqual(len([m for lvl, m in lines if "providers" in m]), 1, lines)
                    self.assertTrue(any("CPUExecutionProvider" in m for lvl, m in lines))
            finally:
                node.server.stop()
                node.worker.stop()

    def test_bad_provider_name_is_rejected_at_start(self):
        import tempfile
        f = os.path.join(tempfile.mkdtemp(), "m.onnx")
        with open(f, "wb") as fh:
            fh.write(b"x")
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + 14, "ui_port": 0, "labels.enabled": True,
                                        "labels.model": f, "labels.provider": "gpu"}
        from unittest import mock
        with mock.patch("importlib.util.find_spec", return_value=object()):
            node = ros2_bridge.Bridge()
        node.server.stop()
        self.assertFalse(node.labels_on)
        self.assertTrue(any("provider" in m for lvl, m in node.get_logger().lines if lvl == "error"), node.get_logger().lines)


class GroundLayerTest(unittest.TestCase):
    """The experimental ground layer (ground.enabled): intensity from the Livox cloud -> SurfaceMap -> the optional "ground" field."""

    MOUNT = [-0.2, 0.0, 0.6, 0.0, 0.0, 0.0]
    FIELDS = {"t", "ego", "objects", "lanes", "path", "points"}

    def sensor_cloud(self, seed, pose=(0.0, 0.0, 0.0), grass=((14.0, 22.0, -4.0, 4.0),), n=12000):
        """(sensor-frame xyz, intensity): flat ground with asphalt (dark) and a grass patch (bright), seen from the ego pose in the world."""
        from test_ground_surface import frame
        pts, inten = frame(np.random.default_rng(seed), pose, n=n, grass=grass)
        m = ros2_bridge.core.Mount.from_list(self.MOUNT)
        return ((pts - m.t) @ m.R).astype(np.float32), inten.astype(np.float32)

    def node(self, port_off, **overrides):
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + port_off, "ui_port": 0, "lidar.ground_check_period": 0.0,
                                        "lidar.mount": self.MOUNT, "lidar_objects.enabled": False, **overrides}
        return ros2_bridge.Bridge()

    def stream(self, node, port_off, frames, odometry=None):
        """frames: list of (livox message, clock seconds); one tick per frame; returns the JSON messages received. odometry: {frame index: msg}"""
        cb = {t: c for _, t, c, _ in node.subs}
        tick = [c for p, c in node.timers if abs(p - 0.1) < 1e-9][0]
        clock = [1000.0]
        node._now = lambda: clock[0]

        async def go():
            import websockets
            async with websockets.connect(f"ws://127.0.0.1:{PORT + port_off}") as ws:
                await asyncio.sleep(0.2)
                out = []
                for i, (msg, t) in enumerate(frames):
                    clock[0] = t
                    if odometry and i in odometry:
                        cb["/Odometry"](odometry[i])
                    cb["/livox/lidar"](msg)
                    tick()
                    out.append(json.loads(await asyncio.wait_for(ws.recv(), 5)))
                return out
        return asyncio.run(go())

    def frames(self, n, seed=0, intensity=True, **kw):
        out = []
        for i in range(n):
            xyz, inten = self.sensor_cloud(seed + i, **kw)
            out.append((livox_msg(xyz, stamp=1000.0 + 0.1 * i, intensity=inten if intensity else None), 1000.0 + 0.1 * i))
        return out

    def check_contract(self, g):
        self.assertEqual(set(g), {"seq", "x0", "y0", "cell", "nx", "ny", "rows"})
        self.assertIsInstance(g["seq"], int)
        self.assertTrue(all(math.isfinite(g[k]) for k in ("x0", "y0", "cell")) and abs(g["x0"]) <= 200 and abs(g["y0"]) <= 200 and 0.1 <= g["cell"] <= 5)
        self.assertTrue(isinstance(g["nx"], int) and isinstance(g["ny"], int) and 1 <= g["nx"] <= 400 and 1 <= g["ny"] <= 400 and g["nx"] * g["ny"] <= 40000)
        self.assertIsInstance(g["rows"], str)
        self.assertEqual(len(g["rows"]), g["nx"] * g["ny"])
        self.assertTrue(all(48 <= ord(c) <= 63 for c in g["rows"]))

    def test_ground_field_at_about_2_hz_follows_the_contract_and_is_right(self):
        node = self.node(60, **{"ground.enabled": True, "ego.fixed_speed": 0.0})
        try:
            msgs = self.stream(node, 60, self.frames(31))
        finally:
            node.server.stop()
        self.assertFalse([l for l in node.get_logger().lines if l[0] == "error"], node.get_logger().lines)
        with_g = [m for m in msgs if "ground" in m]
        self.assertIn(len(with_g), (6, 7), [i for i, m in enumerate(msgs) if "ground" in m])  # 3 s at 2 Hz
        for m in msgs:
            self.assertEqual(set(m) - {"ground"}, self.FIELDS)  # nothing else changed
        gaps = [i for i, m in enumerate(msgs) if "ground" in m]
        self.assertTrue(all(b - a == 5 for a, b in zip(gaps, gaps[1:])), gaps)  # every 5th tick = 0.5 s
        self.assertEqual([m["ground"]["seq"] for m in with_g], list(range(1, len(with_g) + 1)))
        for m in with_g:
            self.check_contract(m["ground"])
        # the content: asphalt everywhere except a grass patch 14..22 m ahead (|y| < 4)
        from ground_surface import decode_ground
        g = with_g[-1]["ground"]
        code, ob, low = decode_ground(g)
        gx = g["x0"] + (np.arange(g["nx"])[:, None] + 0.5) * g["cell"] + 0 * np.arange(g["ny"])[None, :]
        gy = g["y0"] + (np.arange(g["ny"])[None, :] + 0.5) * g["cell"] + 0 * np.arange(g["nx"])[:, None]
        deep = (gx > 16.5) & (gx < 19.5) & (np.abs(gy) < 2.0)
        asphalt = (gx > 4) & (gx < 10) & (np.abs(gy) < 8)
        self.assertGreater((code[deep] == 2).mean(), 0.7)
        self.assertGreater((code[asphalt] == 1).mean(), 0.9)
        self.assertEqual(int(low[asphalt].max()), 0)  # near, dense, dark: confident
        info = [m for lvl, m in node.get_logger().lines if "ground layer" in m and lvl == "info"]
        self.assertEqual(len(info), 1, info)
        self.assertIn("EXPERIMENTAL", info[0])

    def test_the_plane_check_timer_does_not_disturb_the_ground_layer(self):
        node = self.node(61, **{"ground.enabled": True, "ego.fixed_speed": 0.0, "lidar.ground_check_period": 15.0})  # the other 'ground' feature
        try:
            msgs = self.stream(node, 61, self.frames(21))
        finally:
            node.server.stop()
        self.assertIn(len([m for m in msgs if "ground" in m]), (4, 5))
        self.assertTrue(any("ground check:" in m for lvl, m in node.get_logger().lines))  # and the plane check still ran

    def test_rate_setting_changes_the_ground_message_rate(self):
        node = self.node(61, **{"ground.enabled": True, "ground.rate_hz": 5.0, "ego.fixed_speed": 0.0})
        try:
            msgs = self.stream(node, 61, self.frames(20))
        finally:
            node.server.stop()
        self.assertEqual(len([m for m in msgs if "ground" in m]), 10)  # every 2nd tick

    def test_off_by_default_and_no_other_field_changes(self):
        for port, extra in ((62, {}), (63, {"ground.enabled": False})):
            node = self.node(port, **{"ego.fixed_speed": 0.0}, **extra)
            try:
                self.assertFalse(node.ground_on)
                msgs = self.stream(node, port, self.frames(8))
            finally:
                node.server.stop()
            self.assertTrue(all(set(m) == self.FIELDS for m in msgs), [sorted(m) for m in msgs])
            self.assertEqual([m for lvl, m in node.get_logger().lines if "ground" in m.lower() and lvl != "info"], [])
            self.assertEqual([m for lvl, m in node.get_logger().lines if "ground layer" in m], [])
            node.status()
            self.assertNotIn("ground layer", node.get_logger().lines[-1][1])

    def test_no_intensity_keeps_the_field_off_and_warns_once(self):
        node = self.node(64, **{"ground.enabled": True, "ego.fixed_speed": 0.0})
        try:
            all_zero = self.stream(node, 64, self.frames(12, intensity=False))  # the field exists but is 0 everywhere
            no_field = []
            for msg, t in self.frames(12, seed=50):
                msg.fields = [f for f in msg.fields if f.name != "intensity"]  # the field is not in the message at all
                no_field.append((msg, t))
            more = self.stream(node, 64, no_field)
        finally:
            node.server.stop()
        for m in all_zero + more:
            self.assertEqual(set(m), self.FIELDS)
        warns = [m for lvl, m in node.get_logger().lines if lvl == "warn" and "intensity" in m]
        self.assertEqual(len(warns), 1, warns)
        self.assertFalse([l for l in node.get_logger().lines if l[0] == "error"], node.get_logger().lines)

    def test_the_layer_comes_back_when_intensity_returns(self):
        node = self.node(65, **{"ground.enabled": True, "ego.fixed_speed": 0.0})
        try:
            msgs = self.stream(node, 65, self.frames(6, intensity=False) + self.frames(14, seed=20))
        finally:
            node.server.stop()
        self.assertFalse(any("ground" in m for m in msgs[:6]))
        self.assertTrue(any("ground" in m for m in msgs[6:]))

    def test_other_outputs_are_the_same_with_the_layer_on(self):
        res = {}
        for on, port in ((False, 66), (True, 67)):
            node = self.node(port, **{"ground.enabled": on, "ego.fixed_speed": 3.0, "lidar_objects.enabled": True})
            try:
                res[on] = self.stream(node, port, self.frames(6, seed=7))
            finally:
                node.server.stop()
        for a, b in zip(res[False], res[True]):
            b = {k: v for k, v in b.items() if k != "ground"}
            self.assertEqual(a["points"], b["points"])  # voxel thinning still happens after the ground layer took the full cloud
            self.assertEqual(a["objects"], b["objects"])
            self.assertEqual(a["ego"], b["ego"])
        self.assertGreater(len(res[True][-1]["points"]), 300)

    def test_customMsg_reflectivity_reaches_the_layer(self):
        node = self.node(68, **{"ground.enabled": True, "ego.fixed_speed": 0.0})
        try:
            for i in range(6):
                xyz, inten = self.sensor_cloud(30 + i, n=9000)
                msg = NS(header=NS(stamp=NS(sec=1000, nanosec=i * 100_000_000)),
                         points=[NS(x=float(p[0]), y=float(p[1]), z=float(p[2]), reflectivity=int(r), offset_time=0) for p, r in zip(xyz, inten)])
                node._now = lambda i=i: 1000.0 + 0.1 * i
                node.on_livox_custom(msg)
            self.assertIsNotNone(node._ground_grid)
            self.assertGreater(int((node._ground_grid["code"] == 2).sum()), 20)
            self.assertGreater(int((node._ground_grid["code"] == 1).sum()), 500)
            self.assertFalse([l for l in node.get_logger().lines if l[0] == "error"], node.get_logger().lines)
            node._now = lambda: 1001.0
            node.on_livox_custom(NS(header=NS(stamp=NS(sec=1001, nanosec=0)), points=[NS(x=3.0, y=1.0, z=-0.6, offset_time=0)] * 50))  # no reflectivity attribute
            self.assertIsNone(node._ground_grid)
            self.assertTrue(any("intensity" in m for lvl, m in node.get_logger().lines if lvl == "warn"))
        finally:
            node.server.stop()

    def node_when_free(self, offset, **kw):
        """A node on PORT + offset, started only once the port is really free: a server stopped a moment ago can still hold its socket (a busy machine)."""
        self.assertTrue(self._free(PORT + offset), f"port {PORT + offset} did not become free")
        return self.node(offset, **kw)

    def test_bad_settings_never_stop_the_node(self):
        nan = float("nan")
        for i, (key, bad) in enumerate((("ground.enabled", "maybe"), ("ground.enabled", 1), ("ground.enabled", [True]), ("ground.enabled", nan))):
            node = self.node_when_free(69, **{key: bad})
            node.server.stop()
            self.assertFalse(node.ground_on, (key, bad))
            self.assertTrue(any(lvl == "error" and "ground.enabled" in m for lvl, m in node.get_logger().lines), node.get_logger().lines)
        for bad in ("fast", 0.0, 0.1, 0.2, 0.49, 10.5, -2, nan, True, [2.0], 1e9):
            node = self.node_when_free(69, **{"ground.enabled": True, "ground.rate_hz": bad})
            node.server.stop()
            self.assertTrue(node.ground_on, bad)
            self.assertEqual(node.ground_rate, 2.0, bad)
            self.assertTrue(any(lvl == "error" and "ground.rate_hz" in m and "using 2.0" in m for lvl, m in node.get_logger().lines), bad)
            node = self.node_when_free(69, **{"ground.rate_hz": bad})  # layer off: a bad rate is nothing to report
            node.server.stop()
            self.assertEqual([l for l in node.get_logger().lines if l[0] == "error" and "ground" in l[1]], [], bad)
        for ok in (0.5, 10, 3):
            node = self.node_when_free(69, **{"ground.enabled": "true", "ground.rate_hz": ok})  # a quoted true works like every other flag
            node.server.stop()
            self.assertTrue(node.ground_on)
            self.assertEqual(node.ground_rate, float(ok))
            self.assertEqual([l for l in node.get_logger().lines if l[0] == "error" and "ground" in l[1]], [])

    @staticmethod
    def _free(port):
        import socket
        for _ in range(60):
            s = socket.socket()
            try:
                s.bind(("127.0.0.1", port))
                return True
            except OSError:
                time.sleep(0.05)
            finally:
                s.close()
        return False

    def test_ground_failure_is_contained(self):
        from unittest import mock
        node = self.node(60 + 9, **{"ground.enabled": True, "ego.fixed_speed": 0.0})
        try:
            with mock.patch.object(ros2_bridge.ground_surface.SurfaceMap, "update", side_effect=RuntimeError("boom")):
                msgs = self.stream(node, 69, self.frames(6))
        finally:
            node.server.stop()
        self.assertTrue(all(set(m) == self.FIELDS for m in msgs))
        self.assertEqual(len([m for lvl, m in node.get_logger().lines if lvl == "error" and "ground layer skipped" in m]), 1)  # throttled

    def test_status_line_shows_the_cost(self):
        node = self.node(70, **{"ground.enabled": True, "ego.fixed_speed": 0.0})
        try:
            self.stream(node, 70, self.frames(8))
            node.get_logger().lines.clear()
            node.status()
        finally:
            node.server.stop()
        line = [m for lvl, m in node.get_logger().lines if "cloud processing" in m][0]
        self.assertRegex(line, r"cloud processing \d+ ms/frame \(budget 100\), of which the ground layer \d+\.\d ms")
        self.assertGreater(node.ground_ms, 0.0)
        self.assertGreaterEqual(node.cloud_ms, node.ground_ms)

    # ---- ego motion handed to the map
    def test_motion_from_odometry_poses(self):
        node = self.node(71, **{"ground.enabled": True, "ego.odom_source": "topic", "ego.odom_topic": "/Odometry"})
        try:
            cb = {t: c for _, t, c, _ in node.subs}
            clock = [1000.0]
            node._now = lambda: clock[0]
            cb["/Odometry"](odom(0.0, 0.0, stamp=1000.0))
            self.assertEqual(node._ground_motion(1000.0, 1000.0), (0.0, 0.0, 0.0, 0.1))  # first frame: nothing before it
            clock[0] = 1000.1
            cb["/Odometry"](odom(1.0, 0.2, stamp=1000.1))  # the lidar moved 1 m along x and turned 0.2 rad left
            dx, dy, dyaw, dt = node._ground_motion(1000.1, 1000.1)
            # ego origin = lidar - R(yaw) @ (-0.2, 0): it moved from (0.2, 0) to (1.0 + 0.2cos(.2), 0.2 sin(.2)) in the odometry frame
            self.assertAlmostEqual(dx, 1.0 + 0.2 * math.cos(0.2) - 0.2, 4)
            self.assertAlmostEqual(dy, 0.2 * math.sin(0.2), 4)
            self.assertAlmostEqual(dyaw, 0.2, 4)
            self.assertAlmostEqual(dt, 0.1, 6)
            # no new odometry sample before the next cloud: no motion
            clock[0] = 1000.2
            self.assertTrue(all(abs(v) < 1e-9 for v in node._ground_motion(1000.2, 1000.2)[:3]))
            # driving on in the frame of the NEW heading: the step is expressed in the previous ego frame
            clock[0] = 1000.3
            cb["/Odometry"](odom(1.0 + math.cos(0.2) * 0.5, 0.2, stamp=1000.3))  # (the odom helper only moves along x: dy stays 0 in the world)
            dx, dy, dyaw, _ = node._ground_motion(1000.3, 1000.3)
            self.assertAlmostEqual(dx, 0.5 * math.cos(0.2) * math.cos(0.2), 3)   # x step 0.5cos(.2) rotated by -0.2 into the ego frame
            self.assertAlmostEqual(dy, -0.5 * math.cos(0.2) * math.sin(0.2), 3)
            self.assertAlmostEqual(dyaw, 0.0, 4)
        finally:
            node.server.stop()

    def test_motion_without_odometry_is_not_compensated_and_says_so(self):
        node = self.node(72, **{"ground.enabled": True, "ego.odom_source": "topic"})  # no odometry message ever arrives
        try:
            node._now = lambda: 1000.0
            for k in range(3):
                self.assertEqual(node._ground_motion(1000.0 + 0.1 * k, 1000.0 + 0.1 * k)[:3], (0.0, 0.0, 0.0))
            warns = [m for lvl, m in node.get_logger().lines if lvl == "warn" and "not motion-compensated" in m]
            self.assertEqual(len(warns), 1, warns)
            infos = [m for lvl, m in node.get_logger().lines if lvl == "info" and "EXPERIMENTAL" in m]
            self.assertIn("Ego motion: the odometry", infos[0])
        finally:
            node.server.stop()

    def test_motion_with_a_fixed_speed_is_forward_only(self):
        node = self.node(73, **{"ground.enabled": True, "ego.fixed_speed": 8.0})
        try:
            node._ground_motion(1000.0, 1000.0)
            self.assertEqual(node._ground_motion(1000.1, 1000.1)[1:3], (0.0, 0.0))
            dx, _, _, dt = node._ground_motion(1000.2, 1000.2)
            self.assertAlmostEqual(dx, 0.8, 6)
            self.assertAlmostEqual(dt, 0.1, 6)
            self.assertTrue(any("fixed speed" in m for lvl, m in node.get_logger().lines if lvl == "info"))
        finally:
            node.server.stop()

    def test_a_stall_or_an_odometry_jump_resets_the_map(self):
        node = self.node(74, **{"ground.enabled": True, "ego.odom_source": "topic"})
        try:
            cb = {t: c for _, t, c, _ in node.subs}
            clock = [1000.0]
            node._now = lambda: clock[0]
            xyz, inten = self.sensor_cloud(1)
            ego_pts, ego_i = ros2_bridge.core.to_ego_with(xyz, inten, node.lidar_mount, 40.0)
            cb["/Odometry"](odom(0.0, stamp=1000.0))
            node._ground_update(ego_pts, ego_i, 1000.0, 1000.0)
            self.assertGreater(int((node.ground.votes[..., :2].sum(-1) > 0).sum()), 500)
            clock[0] = 1000.1
            cb["/Odometry"](odom(0.5, stamp=1000.1))
            node._ground_update(ego_pts, ego_i, 1000.1, 1000.1)
            before = float(node.ground.votes[..., :2].sum())
            self.assertGreater(before, 0)
            clock[0] = 1000.2
            cb["/Odometry"](odom(500.0, stamp=1000.2))  # a 5 km/s step: rejected by the ego estimator as a reset
            node._ground_motion(1000.2, 1000.2)
            self.assertEqual(float(node.ground.votes.sum()), 0.0)
            node._ground_update(ego_pts, ego_i, 1000.2, 1000.2)
            self.assertGreater(float(node.ground.votes[..., :2].sum()), 0)
            node._ground_motion(1003.0, 1003.0)  # 2.8 s without a cloud: not connected to what was seen
            self.assertEqual(float(node.ground.votes.sum()), 0.0)
        finally:
            node.server.stop()


class StructuresLayerTest(unittest.TestCase):
    """The building / facade outline layer (structures.*) as the node wires it: settings, the ego motion handed to the map, the optional
    "structures" field, failure containment, the status line and the suppression of boxes that are only a piece of an outline. The map itself
    (StructureMap) is tested in test_structures.py; here walls come from lidar_sim (ray traced boxes) through the node's own cloud callback.
    Ports PORT + 75 .. 84 (the highest offset of the rest of the file is 74)."""

    MOUNT = GroundLayerTest.MOUNT
    FIELDS = GroundLayerTest.FIELDS
    node = GroundLayerTest.node
    stream = GroundLayerTest.stream
    node_when_free = GroundLayerTest.node_when_free
    _free = staticmethod(GroundLayerTest._free)
    WALL = [(10.0, 8.0, 0.0, 40.0, 0.6, 9.0)]      # world x -10 .. 30, its face towards the car at y = 7.7; the car drives along +x at y = 0
    _cache: dict = {}

    def frames(self, n, boxes=None, speed=3.0, points=6000):
        """n cloud messages (10 Hz from 1000.0 s) of the car driving at `speed` along a scene of boxes, as the Livox driver would send them."""
        from lidar_sim import mid360_frame
        from test_structures import to_ego
        boxes = self.WALL if boxes is None else boxes
        key = (n, tuple(boxes), speed, points)
        if key not in self._cache:
            mount = ros2_bridge.core.Mount.from_list(self.MOUNT)
            out = []
            for k in range(n):
                xyz = mid360_frame([to_ego(b, (speed * 0.1 * k, 0.0, 0.0)) for b in boxes], mount, n=points, seed=k)
                out.append((livox_msg(xyz.astype(np.float32), stamp=1000.0 + 0.1 * k), 1000.0 + 0.1 * k))
            self._cache[key] = out
        return self._cache[key]

    def errors(self, node, word="structures"):
        return [m for lvl, m in node.get_logger().lines if lvl == "error" and word in m]

    # ---- settings
    def test_bad_settings_never_stop_the_node(self):
        nan = float("nan")
        for key, bad in (("structures.enabled", "maybe"), ("structures.enabled", 1), ("structures.enabled", [True]), ("structures.enabled", nan)):
            node = self.node_when_free(75, **{key: bad})
            node.server.stop()
            self.assertFalse(node.structs_on, (key, bad))
            self.assertTrue(self.errors(node, "structures.enabled"), node.get_logger().lines)
        for key, default, text, table in (
                ("structures.max_range", 40.0, "using 40", ("far", 0.0, 4.9, 80.1, -2, nan, True, [40.0], 1e9)),
                ("structures.min_height", 3.4, "using 3.4", ("tall", 1.9, 5.6, 0.0, 20, nan, True, [3.0], -1))):
            for bad in table:
                node = self.node_when_free(75, **{key: bad})
                node.server.stop()
                self.assertTrue(node.structs_on, (key, bad))
                self.assertEqual(node._structs.cfg.max_range if "range" in key else node._structs.cfg.min_top, default, (key, bad))
                self.assertTrue([m for m in self.errors(node, key) if text in m], (key, bad, node.get_logger().lines))
                node = self.node_when_free(75, **{"structures.enabled": False, key: bad})      # layer off: a bad number is nothing to report
                node.server.stop()
                self.assertEqual(self.errors(node), [], (key, bad))
        for bad in ("maybe", 1, [True], nan):
            node = self.node_when_free(75, **{"structures.suppress": bad})
            node.server.stop()
            self.assertTrue(node.structs_on and node._struct_suppress, bad)
            self.assertTrue([m for m in self.errors(node, "structures.suppress") if "using true" in m], bad)
        for key, ok, attr in (("structures.max_range", 5, "max_range"), ("structures.max_range", 80.0, "max_range"), ("structures.min_height", 2.0, "min_top"),
                              ("structures.min_height", 5.5, "min_top"), ("structures.min_height", 3, "min_top")):
            node = self.node_when_free(75, **{key: ok})
            node.server.stop()
            self.assertEqual(getattr(node._structs.cfg, attr), float(ok))
            self.assertEqual(self.errors(node), [], (key, ok))
        node = self.node_when_free(75, **{"structures.suppress": "false", "structures.enabled": "true"})     # a quoted flag works like every other flag
        node.server.stop()
        self.assertTrue(node.structs_on and not node._struct_suppress)

    def test_vehicle_evidence_setting_and_a_failing_rule_never_stop_the_node(self):
        import vehicle_evidence
        from lidar_sim import mid360_frame
        nan = float("nan")
        for bad in ("maybe", 1, [True], nan):
            node = self.node_when_free(78, **{"lidar_objects.vehicle_evidence": bad})
            node.server.stop()
            self.assertTrue(node.det_cfg.evidence, bad)
            self.assertTrue([m for m in self.errors(node, "vehicle_evidence") if "using true" in m], (bad, node.get_logger().lines))
        for given, want in ((None, True), (True, True), ("true", True), (False, False), ("false", False)):
            node = self.node_when_free(78, **({} if given is None else {"lidar_objects.vehicle_evidence": given}))
            node.server.stop()
            self.assertEqual(node.det_cfg.evidence, want, given)
            self.assertEqual(self.errors(node, "vehicle_evidence"), [], given)
        # a rule that raises inside a frame: logged once, the frame is still processed and the car is still there
        node = self.node_when_free(78, **{"lidar_objects.enabled": True, "ego.fixed_speed": 0.0})
        node.server.stop()
        node._now = lambda: 1000.0
        mount = ros2_bridge.core.Mount.from_list(self.MOUNT)
        saved = vehicle_evidence.assess

        def broken(*a, **k):
            raise RuntimeError("boom")
        vehicle_evidence.assess = broken
        try:
            for i in range(3):
                xyz = mid360_frame([(15.0, 3.6, 0.0, 4.6, 1.9, 1.5)], mount, seed=i)
                {t: c for _, t, c, _ in node.subs}["/livox/lidar"](livox_msg(xyz, stamp=1000.0 + 0.1 * i))
        finally:
            vehicle_evidence.assess = saved
        errs = [m for m in self.errors(node, "vehicle-evidence")]
        self.assertEqual(len(errs), 1, node.get_logger().lines)      # throttled: once, with the reason and the switch
        self.assertIn("boom", errs[0])
        self.assertIn("lidar_objects.vehicle_evidence: false", errs[0])

    def test_the_log_says_what_is_on(self):
        node = self.node_when_free(75, **{"ego.fixed_speed": 5.0, "structures.max_range": 30.0, "structures.min_height": 2.5})
        node.server.stop()
        info = [m for lvl, m in node.get_logger().lines if lvl == "info" and "structures layer" in m]
        self.assertEqual(len(info), 1, info)
        self.assertIn("up to 30 m", info[0])
        self.assertIn("at least 2.5 m tall", info[0])
        self.assertIn("fixed speed", info[0])

    # ---- the ego motion handed to the map
    def reset_log(self, node):
        calls = []
        real = node._structs.reset
        node._structs.reset = lambda: (calls.append(1), real())[1]
        return calls

    def test_motion_with_a_fixed_speed_is_forward_only(self):
        node = self.node_when_free(76, **{"ego.fixed_speed": 8.0})
        try:
            self.assertEqual(node._struct_motion(1000.0, 1000.0)[:3], (0.0, 0.0, 0.0))        # the first frame: nothing before it
            dx, dy, dyaw, dt = node._struct_motion(1000.1, 1000.1)
            self.assertAlmostEqual(dx, 0.8, 6)
            self.assertEqual((dy, dyaw), (0.0, 0.0))
            self.assertAlmostEqual(dt, 0.1, 6)
            self.assertAlmostEqual(node._struct_motion(1000.25, 1000.25)[0], 8.0 * 0.15, 6)   # dt from the cloud stamps
        finally:
            node.server.stop()

    def test_motion_from_odometry_poses_and_pose_t_extrapolation(self):
        node = self.node_when_free(77, **{"ego.odom_source": "topic", "ego.odom_topic": "/Odometry"})
        try:
            cb = {t: c for _, t, c, _ in node.subs}
            clock = [1000.0]
            node._now = lambda: clock[0]
            cb["/Odometry"](odom(0.0, stamp=1000.0))
            self.assertEqual(node._struct_motion(1000.0, 1000.0), (0.0, 0.0, 0.0, 0.1))
            clock[0] = 1000.1
            cb["/Odometry"](odom(1.0, stamp=1000.1))
            dx, dy, dyaw, dt = node._struct_motion(1000.1, 1000.1)
            self.assertAlmostEqual(dx, 1.0, 4)
            self.assertAlmostEqual(dy, 0.0, 4)
            self.assertAlmostEqual(dyaw, 0.0, 4)
            self.assertAlmostEqual(dt, 0.1, 6)
            # no new pose before the next cloud (odometry arrives in bursts): the pose is moved on with the smoothed speed (half of the 10 m/s seen
            # so far) over the extra age of the newest sample, so the map is not smeared by speed x age
            clock[0] = 1000.2
            dx, dy, dyaw, _ = node._struct_motion(1000.2, 1000.2)
            self.assertAlmostEqual(dx, 0.5, 3)
            self.assertAlmostEqual(dy, 0.0, 4)
            # the next sample arrives: the jump is reduced by what was moved on already (1.5 m in all since the first sample, 1.0 + 0.5 so far)
            clock[0] = 1000.3
            cb["/Odometry"](odom(2.0, stamp=1000.3))
            dx = node._struct_motion(1000.3, 1000.3)[0]
            self.assertGreater(dx, 0.2)
            self.assertLess(dx, 1.2)
            # a yaw rate is extrapolated the same way
            clock[0] = 1000.4
            cb["/Odometry"](odom(2.0, 0.2, stamp=1000.4))
            self.assertAlmostEqual(node._struct_motion(1000.4, 1000.4)[2], 0.2, 3)
            clock[0] = 1000.5
            self.assertGreater(node._struct_motion(1000.5, 1000.5)[2], 0.0)
        finally:
            node.server.stop()

    def test_a_stall_or_an_odometry_jump_resets_the_map(self):
        node = self.node_when_free(78, **{"ego.odom_source": "topic", "ego.odom_topic": "/Odometry"})
        try:
            cb = {t: c for _, t, c, _ in node.subs}
            clock = [1000.0]
            node._now = lambda: clock[0]
            calls = self.reset_log(node)
            cb["/Odometry"](odom(0.0, stamp=1000.0))
            node._struct_motion(1000.0, 1000.0)
            clock[0] = 1000.1
            cb["/Odometry"](odom(0.5, stamp=1000.1))
            node._struct_motion(1000.1, 1000.1)
            self.assertEqual(calls, [], "a normal frame does not reset")
            clock[0] = 1000.2
            cb["/Odometry"](odom(500.0, stamp=1000.2))        # 5 km/s: rejected by the ego estimator as a reset of the odometry
            self.assertEqual(node._struct_motion(1000.2, 1000.2)[:3], (0.0, 0.0, 0.0))
            self.assertEqual(len(calls), 1, "an odometry jump clears the map")
            clock[0] = 1000.3
            cb["/Odometry"](odom(0.0, stamp=1000.3))
            node._struct_motion(1000.3, 1000.3)
            n = len(calls)
            clock[0] = 1003.0
            cb["/Odometry"](odom(0.2, stamp=1003.0))
            self.assertEqual(node._struct_motion(1003.0, 1003.0)[:3], (0.0, 0.0, 0.0))     # 2.7 s without a cloud: not connected to what was seen
            self.assertGreater(len(calls), n, "a gap over 1 s clears the map")
        finally:
            node.server.stop()

    def test_without_odometry_nothing_is_compensated_the_map_is_cleared_and_it_is_said_once(self):
        node = self.node_when_free(79, **{"ego.odom_source": "topic"})       # no odometry message ever arrives
        try:
            node._now = lambda: 1000.0
            calls = self.reset_log(node)
            for k in range(3):
                self.assertEqual(node._struct_motion(1000.0 + 0.1 * k, 1000.0 + 0.1 * k)[:3], (0.0, 0.0, 0.0))
            self.assertEqual(len(calls), 3, "nothing smeared is kept")
            warns = [m for lvl, m in node.get_logger().lines if lvl == "warn" and "no ego odometry" in m]
            self.assertEqual(len(warns), 1, warns)
            infos = [m for lvl, m in node.get_logger().lines if lvl == "info" and "structures layer" in m]
            self.assertIn("Ego motion: the odometry", infos[0])
        finally:
            node.server.stop()

    def test_the_first_frame_with_odometry_starts_the_map_again(self):
        # While the odometry is missing every frame goes into a freshly cleared map with zero motion. The first frame where a pose is back has no
        # pose of the frame before it, so that frame (still in the map) would sit speed x dt off against all that follow: the map is cleared once more.
        node = self.node_when_free(80, **{"ego.odom_source": "topic", "ego.odom_topic": "/Odometry"})
        try:
            cb = {t: c for _, t, c, _ in node.subs}
            clock = [1000.0]
            node._now = lambda: clock[0]
            calls = self.reset_log(node)
            per_frame = []
            for k in range(8):
                clock[0] = 1000.0 + 0.1 * k
                if k >= 4:
                    cb["/Odometry"](odom(0.8 * (k - 3), stamp=clock[0]))
                before = len(calls)
                node._struct_motion(clock[0], clock[0])
                per_frame.append(len(calls) - before)
            self.assertEqual(per_frame[:4], [1, 1, 1, 1], "no odometry: cleared every frame")
            self.assertEqual(per_frame[4], 1, "the first frame with a pose: the map from the frames before it is dropped")
            self.assertEqual(per_frame[5:], [0, 0, 0], "from then on it is followed")
        finally:
            node.server.stop()

    # ---- the optional field
    def test_the_structures_field_follows_the_contract_and_is_right(self):
        node = self.node_when_free(81, **{"ego.fixed_speed": 3.0})
        try:
            msgs = self.stream(node, 81, self.frames(45))
        finally:
            node.server.stop()
        self.assertFalse(self.errors(node, ""), node.get_logger().lines)
        self.assertNotIn("structures", msgs[0], "key absent while nothing is known")
        have = [m for m in msgs if "structures" in m]
        self.assertGreater(len(have), 15)
        for m in msgs:
            self.assertEqual(set(m) - {"structures"}, self.FIELDS)
            if "structures" not in m:
                continue
            items = m["structures"]
            self.assertTrue(items and len(items) <= 64)      # never an empty list: the key is left out instead
            ids = [it["id"] for it in items]
            self.assertEqual(len(ids), len(set(ids)))
            for it in items:
                self.assertEqual(set(it) - {"t"}, {"id", "h", "pts", "closed"})
                self.assertTrue(isinstance(it["id"], int) and it["id"] >= 0 and isinstance(it["closed"], bool))
                self.assertTrue(isinstance(it["h"], (int, float)) and 0.5 <= it["h"] <= 60.0)
                self.assertTrue(2 <= len(it["pts"]) <= 64)
                for q in it["pts"]:
                    self.assertTrue(len(q) == 2 and all(isinstance(v, (int, float)) and math.isfinite(v) and abs(v) < 1000 for v in q), q)
        last = have[-1]["structures"]
        self.assertEqual(len(last), 1)
        self.assertFalse(last[0]["closed"])
        ys = [q[1] for q in last[0]["pts"]]
        self.assertTrue(all(7.2 < y < 8.2 for y in ys), f"the outline lies on the facade (y = 7.7): {ys}")
        self.assertGreater(last[0]["pts"][-1][0] - last[0]["pts"][0][0], 20.0, "and it is long")
        self.assertAlmostEqual(last[0]["h"], 6.0, delta=1.0)    # the cloud is cut at 6 m: h is a lower bound
        self.assertEqual(len([m for lvl, m in node.get_logger().lines if "structures layer: on" in m]), 1)

    def test_nothing_is_added_when_nothing_is_seen_or_the_layer_is_off(self):
        low = [(10.0, 8.0, 0.0, 40.0, 0.6, 1.0)]       # a 1 m wall is not a building
        node = self.node_when_free(82, **{"ego.fixed_speed": 3.0})
        try:
            msgs = self.stream(node, 82, self.frames(30, boxes=low))
        finally:
            node.server.stop()
        self.assertTrue(all(set(m) == self.FIELDS for m in msgs), [sorted(m) for m in msgs][-1])
        node = self.node_when_free(82, **{"ego.fixed_speed": 3.0, "structures.enabled": False})
        try:
            self.assertFalse(node.structs_on)
            msgs = self.stream(node, 82, self.frames(40))
            node.status()
        finally:
            node.server.stop()
        self.assertTrue(all(set(m) == self.FIELDS for m in msgs))
        self.assertEqual([m for lvl, m in node.get_logger().lines if "structures" in m], [], "off: not a word in the log or the status line")

    def test_the_outlines_are_moved_to_the_time_of_the_message_and_not_sent_stale(self):
        from unittest import mock
        node = self.node_when_free(83, **{"ego.fixed_speed": 8.0})
        try:
            item = {"id": 4, "h": 7.0, "closed": False, "pts": [[10.0, 5.0], [20.0, 5.0]]}
            with mock.patch.object(ros2_bridge.structures.StructureMap, "structures", return_value=[item]):
                def sent(age):
                    msg = {}
                    node._struct_t = 1000.0
                    node._attach_structures(msg, 1000.0 + age)
                    return msg
                self.assertEqual(sent(0.0)["structures"][0]["pts"], [[10.0, 5.0], [20.0, 5.0]])
                self.assertEqual(sent(0.2)["structures"][0]["pts"], [[8.4, 5.0], [18.4, 5.0]], "8 m/s over 0.2 s")
                self.assertEqual(sent(0.45)["structures"][0]["pts"], [[7.6, 5.0], [17.6, 5.0]], "at most 0.3 s are moved on")
                self.assertEqual(sent(0.5), {"structures": [{**item, "pts": [[7.6, 5.0], [17.6, 5.0]]}]})
                self.assertEqual(sent(0.55), {}, "older than 0.5 s: the key is left out")
                self.assertEqual(item["pts"], [[10.0, 5.0], [20.0, 5.0]], "the map's own list is not changed")
                with mock.patch.object(node.ego, "yaw_rate", return_value=0.5):
                    got = sent(0.2)["structures"][0]["pts"]
                want = ros2_bridge.structures.advance([item], 1.6, 0.1)[0]["pts"]
                self.assertEqual(got, want, "the yaw rate turns them with the car")
            with mock.patch.object(ros2_bridge.structures.StructureMap, "structures", return_value=[]):
                self.assertEqual(sent(0.1), {}, "an empty list is not sent")
        finally:
            node.server.stop()

    def test_with_recorded_style_odometry_the_walls_are_followed(self):
        node = self.node_when_free(84, **{"ego.odom_source": "topic", "ego.odom_topic": "/Odometry"})
        try:
            fr = self.frames(45)
            msgs = self.stream(node, 84, fr, odometry={k: odom(3.0 * 0.1 * k, stamp=1000.0 + 0.1 * k) for k in range(45)})
        finally:
            node.server.stop()
        last = [m for m in msgs if "structures" in m][-1]["structures"]
        self.assertEqual(len(last), 1)
        self.assertTrue(all(7.0 < q[1] < 8.4 for q in last[0]["pts"]), last[0]["pts"])
        self.assertEqual(self.errors(node, ""), [])

    def test_min_height_changes_which_walls_are_outlined(self):
        wall = [(10.0, 8.0, 0.0, 40.0, 0.6, 2.9)]
        got = {}
        for min_height in (None, 2.0):
            kw = {} if min_height is None else {"structures.min_height": min_height}
            node = self.node_when_free(81, **{"ego.fixed_speed": 3.0}, **kw)
            try:
                msgs = self.stream(node, 81, self.frames(60, boxes=wall))
            finally:
                node.server.stop()
            got[min_height] = [m["structures"] for m in msgs if "structures" in m]
        self.assertEqual(got[None], [], "a 2.9 m wall is lower than the default 3.4 m")
        self.assertGreater(len(got[2.0]), 10, "structures.min_height: 2.0 outlines it")
        self.assertAlmostEqual(got[2.0][-1][0]["h"], 2.9, delta=0.5)

    # ---- failures stay inside the layer
    def test_a_failure_in_the_layer_is_contained(self):
        from unittest import mock
        car = [(12.0, -4.0, 0.0, 4.5, 1.9, 1.5)]
        res = {}
        for name, port, kw in (("off", 82, {"structures.enabled": False}), ("boom", 82, {})):
            node = self.node_when_free(port, **{"ego.fixed_speed": 3.0, "lidar_objects.enabled": True}, **kw)
            try:
                with mock.patch.object(ros2_bridge.structures.StructureMap, "update", side_effect=RuntimeError("boom")):
                    msgs = self.stream(node, port, self.frames(14, boxes=self.WALL + car))
            finally:
                node.server.stop()
            res[name] = (node, msgs)
        node, msgs = res["boom"]
        self.assertTrue(all("structures" not in m for m in msgs))
        self.assertEqual(len([m for lvl, m in node.get_logger().lines if lvl == "error" and "structures layer skipped" in m]), 1)      # throttled
        self.assertEqual([m["objects"] for m in msgs], [m["objects"] for m in res["off"][1]], "the objects are the same as without the layer")
        self.assertTrue(any(m["objects"] for m in msgs), "and there are some")
        self.assertEqual([m["points"] for m in msgs], [m["points"] for m in res["off"][1]])

    # ---- status line
    def test_status_line_shows_the_cost_of_both_layers_and_the_slow_warning_names_the_switch(self):
        node = self.node_when_free(83, **{"ego.fixed_speed": 0.0, "ground.enabled": True})
        try:
            self.stream(node, 83, self.frames(8))
            node.get_logger().lines.clear()
            node.status()
            line = [m for lvl, m in node.get_logger().lines if "cloud processing" in m][0]
            self.assertRegex(line, r"cloud processing \d+ ms/frame \(budget 100\), of which the ground layer \d+\.\d ms, the structures layer \d+\.\d ms")
            self.assertGreater(node.structure_ms, 0.0)
            self.assertGreaterEqual(node.cloud_ms, node.structure_ms)
            node.cloud_ms = 95.0
            node.get_logger().lines.clear()
            node.status()
            warn = [m for lvl, m in node.get_logger().lines if lvl == "warn" and "close to the frame interval" in m]
            self.assertEqual(len(warn), 1, node.get_logger().lines)
            self.assertIn("ground.enabled: false", warn[0])
            self.assertIn("structures.enabled: false", warn[0])
        finally:
            node.server.stop()
        node = self.node_when_free(83, **{"ego.fixed_speed": 0.0, "structures.enabled": False})
        try:
            node.cloud_ms = 95.0
            node.status()
            warn = [m for lvl, m in node.get_logger().lines if lvl == "warn" and "close to the frame interval" in m]
            self.assertEqual(len(warn), 1)
            self.assertNotIn("structures", warn[0])
            self.assertNotIn("structures", [m for lvl, m in node.get_logger().lines if "cloud processing" in m][0])
        finally:
            node.server.stop()
        node = self.node_when_free(83, **{"ego.fixed_speed": 0.0})        # only the structures layer: "of which" and no ground text
        try:
            node.status()
            self.assertRegex([m for lvl, m in node.get_logger().lines if "cloud processing" in m][0], r"budget 100\), of which the structures layer \d+\.\d ms clients=")
        finally:
            node.server.stop()

    # ---- boxes that are only a piece of an outline
    def test_boxes_that_are_a_piece_of_an_outline_are_not_tracked_people_and_cones_always_are(self):
        from unittest import mock
        from test_structures import _Det
        for suppress, port in ((True, 83), (False, 83)):
            node = self.node_when_free(port, **{"ego.fixed_speed": 3.0, "lidar_objects.enabled": True, "structures.suppress": suppress})
            try:
                cb = {t: c for _, t, c, _ in node.subs}
                clock = [1000.0]
                node._now = lambda: clock[0]
                fr = self.frames(46)
                for msg, t in fr[:45]:
                    clock[0] = t
                    cb["/livox/lidar"](msg)
                self.assertTrue(node._structs.structures(), "the wall is outlined")
                ex = 5.0       # the car is 13 m along the wall; the outline runs at y = 7.7 in the ego frame
                dets = [_Det("structure", ex, 7.7), _Det("wall", ex + 3, 7.7), _Det("unknown", ex - 3, 7.6), _Det("tree", ex, 7.6, 1.5, 1.5, None),
                        _Det("car", ex + 6, 7.6), _Det("pedestrian", ex, 7.6, 0.5, 0.5), _Det("bicycle", ex + 2, 7.6, 1.8, 0.6), _Det("cone", ex - 2, 7.6, 0.4, 0.4),
                        _Det("car", ex, 3.0), _Det("tree", ex + 4, 3.0, 1.5, 1.5, None), _Det("structure", ex, 2.0)]
                names = ["structure on the wall", "wall on the wall", "unknown on the wall", "tree on the wall", "car centred on the wall", "pedestrian", "bicycle",
                         "cone", "car 4.7 m off the wall", "tree 4.7 m off the wall", "structure 5.7 m off the wall"]
                clock[0] += 0.1
                with mock.patch.object(ros2_bridge.lidar_objects, "detect", return_value=dets), mock.patch.object(node.tracker, "update") as upd:
                    cb["/livox/lidar"](fr[45][0])
                passed = [d for d in upd.call_args[0][1]]
                kept = [names[dets.index(d)] for d in passed]
                if suppress:
                    self.assertEqual(kept, names[5:], "what is on the outline is not tracked; the rest, and people / bicycles / cones always, are")
                else:
                    self.assertEqual(kept, names, "structures.suppress: false keeps every box")
                self.assertEqual(self.errors(node, ""), [])
            finally:
                node.server.stop()


class OriginSettingsTest(unittest.TestCase):
    """ws_check_origin / ws_origins / ws_hosts as the node reads them and hands them to the WebSocket server.
    Ports PORT + 95 .. 104 (the highest offset of the rest of the file is 85)."""

    _free = staticmethod(GroundLayerTest._free)

    def node(self, offset, **kw):
        self.assertTrue(self._free(PORT + offset), f"port {PORT + offset} did not become free")
        ros_stubs.FakeNode.overrides = {"ws_host": "127.0.0.1", "ws_port": PORT + offset, "ui_port": 0, **kw}
        node = ros2_bridge.Bridge()
        self.addCleanup(node.server.stop)
        return node

    @staticmethod
    def lines(node, level, word):
        return [m for lvl, m in node.get_logger().lines if lvl == level and word in m]

    def info_line(self, node):
        return [m for lvl, m in node.get_logger().lines if lvl == "info" and m.startswith("WebSocket on")][0]

    def test_the_names_are_known_settings(self):
        for name in ("ws_check_origin", "ws_origins", "ws_hosts"):
            self.assertIn(name, ros2_bridge.KNOWN_SETTINGS)

    def test_defaults_mean_the_check_is_on_with_no_extras(self):
        node = self.node(95)
        s = node.server
        self.assertEqual((s.origin_check, s.origins, s.hosts), (True, (), ()))
        self.assertTrue(self.info_line(node).endswith("   origin check: on (extra origins 0, extra hosts 0)"), self.info_line(node))
        self.assertEqual([l for l in node.get_logger().lines if l[0] == "error" and ("ws_check_origin" in l[1] or "ws_origins" in l[1] or "ws_hosts" in l[1])], [])
        self.assertEqual([l for l in node.get_logger().lines if "WARNING" in l[1].upper() and "origin" in l[1]], [])

    def test_settings_reach_the_server_normalised(self):
        node = self.node(96, ws_origins=["http://192.168.1.20:8000", "HTTP://Viewer.Example.:80/", "http://192.168.1.20:8000"], ws_hosts=["Bridge.Example.", "car"])
        s = node.server
        self.assertEqual((s.origin_check, s.origins, s.hosts), (True, ("http://192.168.1.20:8000", "http://viewer.example"), ("bridge.example", "car")))
        self.assertIn("origin check: on (extra origins 2, extra hosts 2)", self.info_line(node))
        self.assertEqual(self.lines(node, "error", "ws_"), [])

    def test_the_check_can_be_switched_off_and_says_so(self):
        for value in (False, "false", " FALSE "):
            node = self.node(97, ws_check_origin=value)
            self.assertFalse(node.server.origin_check, value)
            self.assertTrue(self.info_line(node).endswith("   origin check: OFF"), self.info_line(node))
            self.assertTrue(self.lines(node, "error", "ws_check_origin is false"), node.get_logger().lines)  # the server's one start-up warning
            node.server.stop()
            self.assertTrue(self._free(PORT + 97))
        node = self.node(97, ws_check_origin=True)
        self.assertTrue(node.server.origin_check)
        self.assertEqual(self.lines(node, "error", "ws_check_origin"), [])

    def test_a_bad_ws_check_origin_keeps_the_check_on_and_is_reported(self):
        for i, bad in enumerate(("maybe", "off", "no", "0", "", 0, 1, 0.0, [False], ["false"], {"a": False}, float("nan"), "fals", "falsee")):
            node = self.node(98, ws_check_origin=bad)
            node.server.stop()
            self.assertTrue(node.server.origin_check, bad)
            self.assertTrue(self.info_line(node).endswith("   origin check: on (extra origins 0, extra hosts 0)"), (bad, self.info_line(node)))
            errs = self.lines(node, "error", "ws_check_origin")
            self.assertEqual(len(errs), 1, (bad, errs))
            self.assertIn("stays ON", errs[0])
            self.assertTrue(self._free(PORT + 98))

    def test_a_bad_list_is_reported_and_ignored(self):
        for name, key in (("ws_origins", "ws_origins"), ("ws_hosts", "ws_hosts")):
            for bad in ("http://192.168.1.20:8000", "jetson", 5, 1.5, True, {"a": 1}, float("nan")):
                node = self.node(99, **{name: bad})
                node.server.stop()
                self.assertEqual((node.server.origin_check, node.server.origins, node.server.hosts), (True, (), ()), (name, bad))
                errs = self.lines(node, "error", key)
                self.assertEqual(len(errs), 1, (name, bad, errs))
                self.assertIn("use a list", errs[0])
                self.assertTrue(self._free(PORT + 99))

    def test_a_bad_entry_is_reported_and_skipped_the_good_ones_stay(self):
        bad_origins = (5, None, True, 1.5, "", " ", "evil.example", "//evil.example", "http://evil.example/path", "http://localhost@evil.example", "*", "http://*.example",
                       "http://evil.example:99999", "ftp://evil.example", ["http://evil.example"], "http://evil.example http://other.example", "NULL", "file://",
                       "http\u017f://evil.example")   # U+017F folds to "s" in a case-insensitive Unicode match: still just a bad entry
        node = self.node(100, ws_origins=[*bad_origins[:9], "http://ok.example:81", *bad_origins[9:]], ws_hosts=["ok.example"])
        node.server.stop()
        self.assertEqual(node.server.origins, ("http://ok.example:81",))
        self.assertEqual(node.server.hosts, ("ok.example",))
        self.assertTrue(node.server.origin_check)
        errs = self.lines(node, "error", "ws_origins")
        self.assertEqual(len(errs), len(bad_origins), errs)
        self.assertTrue(all("not valid" in e and "skipped" in e for e in errs), errs)
        self.assertIn("origin check: on (extra origins 1, extra hosts 1)", self.info_line(node))
        self.assertTrue(self._free(PORT + 100))
        bad_hosts = (5, None, True, "", " ", "evil.example:8765", "http://evil.example", "http://evil.example/", "*.example", "evil.example/", "evil.example ", "::1", "[::1]:80",
                     "a b", "évil.example", ["x"])
        node = self.node(100, ws_hosts=[*bad_hosts[:5], "Ok.Example", "[::1]", *bad_hosts[5:]])
        node.server.stop()
        self.assertEqual(node.server.hosts, ("ok.example", "[::1]"))
        errs = self.lines(node, "error", "ws_hosts")
        self.assertEqual(len(errs), len(bad_hosts), errs)
        self.assertTrue(all("not valid" in e and "skipped" in e for e in errs), errs)

    def test_a_very_long_bad_entry_does_not_flood_the_log(self):
        node = self.node(101, ws_origins=["http://" + "a" * 50000], ws_hosts=["h" * 50000, "http://" + "b" * 50000])
        node.server.stop()
        for lvl, m in node.get_logger().lines:
            self.assertLess(len(m), 1200, m[:100])
        self.assertEqual(len(self.lines(node, "error", "ws_origins")), 1)
        self.assertEqual(len(self.lines(node, "error", "ws_hosts")), 2)
        self.assertEqual((node.server.origins, node.server.hosts), ((), ()))

    def test_listing_null_is_allowed_but_warned_about(self):
        node = self.node(102, ws_origins=["null", "http://ok.example"])
        node.server.stop()
        self.assertEqual(node.server.origins, ("null", "http://ok.example"))
        self.assertTrue(self.lines(node, "warn", "null"), node.get_logger().lines)
        self.assertEqual(self.lines(node, "error", "ws_origins"), [])

    def test_the_shipped_yaml_documents_the_three_settings_and_keeps_the_default_on(self):
        path = os.path.join(HERE, "..", "bridge_params.yaml")
        with open(path, "rb") as f:
            raw = f.read()
        self.assertEqual(raw.count(b"\r\n"), raw.count(b"\n"), "the file keeps its CRLF line endings")
        text = raw.decode("utf-8")
        for name in ("ws_check_origin", "ws_origins", "ws_hosts"):
            self.assertIn(name, text)
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML not installed")
        given = yaml.safe_load(text)["av_viz_bridge"]["ros__parameters"]
        self.assertIs(given["ws_check_origin"], True)
        self.assertNotIn("ws_origins", given)  # the list examples are comments
        self.assertNotIn("ws_hosts", given)
        self.assertEqual(given["ws_host"], "0.0.0.0")  # the bind address default is unchanged

    # ---- end to end: the node's own server, a real handshake
    def connect(self, offset, origin):
        import websockets

        async def go():
            async with websockets.connect(f"ws://127.0.0.1:{PORT + offset}", origin=origin) as ws:
                try:
                    return "frame", await asyncio.wait_for(ws.recv(), 3)
                except websockets.exceptions.ConnectionClosed as e:
                    return "closed", e.rcvd.code
        return asyncio.run(go())

    def test_a_page_from_another_origin_cannot_read_the_nodes_feed(self):
        node = self.node(103, ws_origins=["http://viewer.example:8080"])
        node.server.broadcast('{"t":1}')
        self.assertEqual(self.connect(103, None), ("frame", '{"t":1}'))  # a script
        self.assertEqual(self.connect(103, "http://localhost:8000"), ("frame", '{"t":1}'))  # this machine's own UI
        self.assertEqual(self.connect(103, "http://viewer.example:8080"), ("frame", '{"t":1}'))  # listed
        for origin in ("http://evil.example", "http://192.168.1.77:8000", "null", "http://viewer.example", "https://viewer.example:8080"):
            self.assertEqual(self.connect(103, origin), ("closed", 1008), origin)
        self.assertEqual(node.server.refused, 5)
        self.assertEqual(len(self.lines(node, "error", "refused a WebSocket connection")), 5)

    def test_with_the_check_off_every_page_can_read_the_feed(self):
        node = self.node(104, ws_check_origin=False)
        node.server.broadcast('{"t":2}')
        for origin in (None, "http://evil.example", "null", "file://"):
            self.assertEqual(self.connect(104, origin), ("frame", '{"t":2}'), origin)
        self.assertEqual(node.server.refused, 0)


if __name__ == "__main__":
    unittest.main()
