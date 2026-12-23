import os
import sys
import threading
import time
import unittest
from types import SimpleNamespace as NS

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import camera_detector as cd  # noqa: E402


def image_msg(img_rgb_or_bgr, encoding, pad=0):
    h, w, c = img_rgb_or_bgr.shape
    row = np.zeros((h, w * c + pad), np.uint8)
    row[:, : w * c] = img_rgb_or_bgr.reshape(h, w * c)
    return NS(encoding=encoding, height=h, width=w, step=w * c + pad, data=row.tobytes())


class Decode(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(0)
        self.bgr = rng.integers(0, 255, (6, 8, 3), dtype=np.uint8)

    def test_encodings(self):
        bgr = self.bgr
        np.testing.assert_array_equal(cd.decode_image(image_msg(bgr, "bgr8")), bgr)
        np.testing.assert_array_equal(cd.decode_image(image_msg(bgr[:, :, ::-1].copy(), "rgb8")), bgr)
        bgra = np.dstack([bgr, np.full(bgr.shape[:2], 255, np.uint8)])
        np.testing.assert_array_equal(cd.decode_image(image_msg(bgra, "bgra8")), bgr)  # the ZED's default
        rgba = np.dstack([bgr[:, :, ::-1], np.full(bgr.shape[:2], 255, np.uint8)])
        np.testing.assert_array_equal(cd.decode_image(image_msg(rgba, "rgba8")), bgr)
        g = cd.decode_image(image_msg(bgr[:, :, :1].copy(), "mono8"))
        self.assertEqual(g.shape, (6, 8, 3))

    def test_row_padding_is_skipped(self):
        bgra = np.dstack([self.bgr, np.full(self.bgr.shape[:2], 255, np.uint8)])
        np.testing.assert_array_equal(cd.decode_image(image_msg(bgra, "bgra8", pad=16)), self.bgr)

    def test_bad_messages(self):
        for bad in (NS(encoding="16UC1", height=2, width=2, step=4, data=bytes(8)),
                    NS(encoding="bgr8", height=4, width=4, step=12, data=bytes(10)),  # too short
                    NS(encoding="bgr8", height=4, width=4, step=8, data=bytes(64)),   # step < width * 3
                    NS(encoding="bgr8", height=0, width=4, step=12, data=b"")):
            with self.assertRaises(ValueError):
                cd.decode_image(bad)

    def test_accepts_array_module_buffers(self):
        import array
        m = image_msg(self.bgr, "bgr8")
        m.data = array.array("B", m.data)  # what rclpy gives
        np.testing.assert_array_equal(cd.decode_image(m), self.bgr)


class Yolox(unittest.TestCase):
    def raw_with(self, size, anchors):
        """A raw output [1,N,85] that is empty except for the given (index, raw cx, cy, w, h, obj, class, prob)."""
        n = sum((size // s) ** 2 for s in (8, 16, 32))
        raw = np.zeros((1, n, 85), np.float32)
        raw[..., 2:4] = -3.0
        for i, cx, cy, w, h, obj, c, pr in anchors:
            raw[0, i, :4] = (cx, cy, w, h)
            raw[0, i, 4] = obj
            raw[0, i, 5 + c] = pr
        return raw

    def test_decode_and_letterbox_mapping(self):
        size = 416
        # anchor at stride-8 grid cell (x=10, y=20): index 20*52+10. raw offsets (0.5, 0.5), size exp(ln 4) * 8 = 32 px
        i = 20 * 52 + 10
        raw = self.raw_with(size, [(i, 0.5, 0.5, np.log(4.0), np.log(2.0), 0.9, 2, 0.9)])
        out = cd.postprocess(raw, size, ratio=0.5)
        self.assertEqual(len(out), 1)
        x1, y1, x2, y2, s, c = out[0]
        self.assertEqual(c, 2)
        self.assertAlmostEqual(s, 0.81, places=4)
        # centre = (10.5, 20.5) * 8 = (84, 164) in the network; box 32 x 16; divided by the ratio 0.5 for the original image
        self.assertAlmostEqual((x1 + x2) / 2, 168.0, places=3)
        self.assertAlmostEqual((y1 + y2) / 2, 328.0, places=3)
        self.assertAlmostEqual(x2 - x1, 64.0, places=3)
        self.assertAlmostEqual(y2 - y1, 32.0, places=3)

    def test_second_and_third_stride_blocks_are_indexed_in_order(self):
        size = 416
        n8, n16 = 52 * 52, 26 * 26
        raw = self.raw_with(size, [(n8 + 3 * 26 + 4, 0.0, 0.0, np.log(2.0), np.log(2.0), 0.9, 0, 0.9),       # stride 16, cell (4, 3)
                                   (n8 + n16 + 2 * 13 + 5, 0.0, 0.0, np.log(1.0), np.log(1.0), 0.9, 7, 0.9)])  # stride 32, cell (5, 2)
        out = sorted(cd.postprocess(raw, size, 1.0), key=lambda o: o[5])
        self.assertEqual([o[5] for o in out], [0, 7])
        self.assertAlmostEqual((out[0][0] + out[0][2]) / 2, 4 * 16)
        self.assertAlmostEqual((out[0][1] + out[0][3]) / 2, 3 * 16)
        self.assertAlmostEqual(out[0][2] - out[0][0], 32.0)
        self.assertAlmostEqual((out[1][0] + out[1][2]) / 2, 5 * 32)
        self.assertAlmostEqual(out[1][3] - out[1][1], 32.0)

    def test_nms_groups(self):
        size = 416
        i, j = 20 * 52 + 10, 20 * 52 + 11  # neighbouring anchors on nearly the same box
        same = [(i, 0.5, 0.5, np.log(4.0), np.log(4.0), 0.9, 2, 0.9), (j, 0.0, 0.5, np.log(4.0), np.log(4.0), 0.9, 7, 0.7)]
        self.assertEqual(len(cd.postprocess(self.raw_with(size, same), size, 1.0)), 1)  # car and truck on one object: one box
        person_bike = [(i, 0.5, 0.5, np.log(4.0), np.log(4.0), 0.9, 0, 0.9), (j, 0.0, 0.5, np.log(4.0), np.log(4.0), 0.9, 1, 0.8)]
        self.assertEqual(len(cd.postprocess(self.raw_with(size, person_bike), size, 1.0)), 2)  # a rider and a bicycle both stay
        self.assertEqual(len(cd.postprocess(self.raw_with(size, person_bike), size, 1.0, class_aware=False)), 1)

    def test_one_broken_anchor_does_not_remove_the_others(self):
        size = 416
        raw = self.raw_with(size, [(20 * 52 + 10, 0.5, 0.5, np.log(4.0), np.log(4.0), 0.9, 2, 0.9),
                                   (30 * 52 + 20, 0.5, 0.5, np.log(4.0), np.log(4.0), 0.9, 0, 0.9),
                                   (5, np.nan, 0.5, 0.0, 0.0, 0.9, 16, 0.95)])
        out = cd.postprocess(raw, size, 1.0)
        self.assertEqual(sorted(o[5] for o in out), [0, 2])

    def test_empty_and_wrong_shapes(self):
        self.assertEqual(cd.postprocess(np.zeros((1, 3549, 85), np.float32), 416, 1.0), [])
        with self.assertRaises(ValueError):
            cd.postprocess(np.zeros((1, 100, 85), np.float32), 416, 1.0)
        raw = self.raw_with(416, [(5, 0, 0, 500.0, 500.0, 0.9, 0, 0.9)])  # exp overflow must not give inf boxes
        for o in cd.postprocess(raw, 416, 1.0):
            self.assertTrue(np.isfinite(o[:5]).all())

    def test_preprocess_letterbox(self):
        img = np.full((600, 960, 3), 200, np.uint8)
        chw, r = cd.preprocess(img, 640)
        self.assertEqual(chw.shape, (3, 640, 640))
        self.assertEqual(chw.dtype, np.float32)
        self.assertAlmostEqual(r, 640 / 960)
        self.assertEqual(chw[0, 10, 10], 200.0)  # picture at the top-left
        self.assertEqual(chw[0, 600, 10], 114.0)  # padding at the bottom
        self.assertEqual(chw[0, 10, 639], 200.0)

    def test_numpy_resize_agrees_with_opencv(self):
        if cd.cv2 is None:
            self.skipTest("no OpenCV")
        rng = np.random.default_rng(3)
        img = rng.integers(0, 255, (60, 96, 3), dtype=np.uint8)
        saved, cd.cv2 = cd.cv2, None
        try:
            mine = cd.resize(img, 64, 40)
        finally:
            cd.cv2 = saved
        ref = cd.cv2.resize(img, (64, 40), interpolation=cd.cv2.INTER_LINEAR)
        self.assertLess(np.abs(mine.astype(int) - ref.astype(int)).mean(), 2.0)

    def test_detector_with_a_fake_session(self):
        class Sess:
            def get_inputs(self): return [NS(name="images", shape=[1, 3, 416, 416])]
            def get_outputs(self): return [NS(name="output", shape=[1, 3549, 85])]
            def get_providers(self): return ["CPUExecutionProvider"]
            def run(self, _, feed):
                assert feed["images"].shape == (1, 3, 416, 416)
                i = 20 * 52 + 10
                return [Yolox.raw_with(Yolox, 416, [(i, 0.5, 0.5, np.log(4.0), np.log(4.0), 0.9, 2, 0.9)])]
        det = cd.YoloxOnnx("", session=Sess())
        out = det.detect(np.zeros((300, 600, 3), np.uint8))
        self.assertEqual([(d.name, round(d.score, 2)) for d in out], [("car", 0.81)])
        self.assertTrue(0 <= out[0].box[0] < out[0].box[2] <= 600 and 0 <= out[0].box[1] < out[0].box[3] <= 300)
        bad = NS(get_inputs=lambda: [NS(name="x", shape=[1, 3, 640, 480])], get_outputs=lambda: [NS(name="y", shape=[1, 8400, 85])], get_providers=lambda: [])
        with self.assertRaises(ValueError):
            cd.YoloxOnnx("", session=bad)
        decoded = NS(get_inputs=lambda: [NS(name="x", shape=[1, 3, 640, 640])], get_outputs=lambda: [NS(name="y", shape=[1, 100, 6])], get_providers=lambda: [])
        with self.assertRaises(ValueError):
            cd.YoloxOnnx("", session=decoded)

    def test_providers(self):
        avail = ["TensorrtExecutionProvider", "CUDAExecutionProvider", "CPUExecutionProvider"]
        self.assertEqual(cd.pick_providers("auto", avail), ["CUDAExecutionProvider", "CPUExecutionProvider"])
        self.assertEqual(cd.pick_providers("cpu", avail), ["CPUExecutionProvider"])
        t = cd.pick_providers("tensorrt", avail, "/tmp/trt")
        self.assertEqual(t[0][0], "TensorrtExecutionProvider")
        self.assertTrue(t[0][1]["trt_engine_cache_enable"] and t[0][1]["trt_engine_cache_path"] == "/tmp/trt")
        self.assertEqual(t[1:], ["CUDAExecutionProvider", "CPUExecutionProvider"])
        self.assertEqual(cd.pick_providers("cuda", ["CPUExecutionProvider"]), ["CPUExecutionProvider"])  # falls back
        with self.assertRaises(ValueError):
            cd.pick_providers("gpu", avail)


class Worker(unittest.TestCase):
    def test_repeated_errors_are_reported_once_in_a_while(self):
        errors = []

        class Det:
            def detect(self, img):
                raise RuntimeError("same every frame")

        w = cd.DetectorWorker(Det(), decode=lambda m: np.zeros((4, 4, 3), np.uint8), on_error=errors.append).start()
        try:
            for i in range(10):
                w.submit(i, float(i))
                time.sleep(0.03)
            time.sleep(0.2)
            self.assertEqual(len(errors), 1)
            self.assertGreaterEqual(w.errors, 3)
        finally:
            w.stop()

    def test_factory_failure_sets_error_and_stops(self):
        def boom():
            raise ImportError("no onnxruntime")
        w = cd.DetectorWorker(factory=boom).start()
        w._thread.join(3)
        self.assertIn("no onnxruntime", w.error or "")
        self.assertFalse(w.ready.is_set())
        with self.assertRaises(ValueError):
            cd.DetectorWorker()


    def test_latest_frame_wins_and_errors_do_not_kill_it(self):
        gate = threading.Event()
        seen, errors = [], []

        class Det:
            def detect(self, img):
                gate.wait(5)
                seen.append(int(img[0, 0, 0]))
                if img[0, 0, 0] == 99:
                    raise RuntimeError("boom")
                return []

        def decode(msg):
            return np.full((4, 4, 3), msg, np.uint8)

        w = cd.DetectorWorker(Det(), decode=decode, on_error=errors.append).start()
        try:
            w.submit(1, 10.0)
            time.sleep(0.1)  # the worker is now inside detect() on frame 1
            w.submit(2, 11.0)
            w.submit(3, 12.0)  # replaces 2
            gate.set()
            for _ in range(100):
                if len(seen) == 2:
                    break
                time.sleep(0.02)
            self.assertEqual(seen, [1, 3])
            r = w.take()
            self.assertEqual(r.t_img, 12.0)
            self.assertIsNone(w.take())
            self.assertGreaterEqual(w.dropped, 1)
            w.submit(99, 13.0)
            time.sleep(0.3)
            self.assertEqual(len(errors), 1)
            w.submit(4, 14.0)
            time.sleep(0.3)
            self.assertEqual(w.take().t_img, 14.0)  # still alive
        finally:
            w.stop()
        self.assertFalse(w._thread.is_alive())


if __name__ == "__main__":
    unittest.main()
