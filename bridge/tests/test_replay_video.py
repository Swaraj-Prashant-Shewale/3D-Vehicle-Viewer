"""replay_video.ReplayVideo: the camera picture that belongs to the replayed moment, served on this machine only."""
import os
import sys
import tempfile
import time
import unittest
import urllib.error
import urllib.request

import numpy as np

HERE = os.path.dirname(__file__)
sys.path.insert(0, HERE)
from replay_video import ReplayVideo  # noqa: E402


class ReplayVideoTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        d = os.path.join(cls.tmp.name, "zed_left")
        os.makedirs(d)
        cls.stamps = np.array([100.0, 100.2, 100.4, 101.0])
        names = [f"{i:06d}.jpg" for i in range(len(cls.stamps))]
        for i, n in enumerate(names):
            with open(os.path.join(d, n), "wb") as f:
                f.write(b"\xff\xd8fake-jpeg-%d\xff\xd9" % i)
        order = [2, 0, 3, 1]    # the index need not be sorted
        np.savez(os.path.join(d, "index.npz"), stamp=cls.stamps[order], filename=np.array(names)[order])
        cls.video = ReplayVideo(cls.tmp.name, "left", max_gap=0.5)
        cls.video.start(0, separate_process=False)    # any free port, in this process so that the tests can change lag and offset
        cls.url = f"http://127.0.0.1:{cls.video.port}/current.jpg"

    @classmethod
    def tearDownClass(cls):
        cls.video.stop()
        cls.tmp.cleanup()

    def test_nearest_picture(self):
        v = self.video
        v.lag = v.offset = 0.0
        for t, i in ((99.9, 0), (100.09, 0), (100.11, 1), (100.31, 2), (100.45, 2), (100.95, 3)):
            path, gap = v.frame_for(t)
            self.assertEqual(os.path.basename(path), f"{i:06d}.jpg", t)
            self.assertAlmostEqual(gap, abs(self.stamps[i] - t), places=6)

    def test_lag_and_offset(self):
        v = self.video
        try:
            v.lag, v.offset = 0.2, 0.0       # 3D view is drawn 0.2 s behind: the picture comes from 0.2 s before the replayed time
            self.assertEqual(os.path.basename(v.frame_for(100.6)[0]), "000002.jpg")     # wanted moment 100.4
            self.assertEqual(os.path.basename(v.frame_for(100.6, lag=0.4)[0]), "000001.jpg")   # per-request override: moment 100.2
            v.lag, v.offset = 0.0, 0.2       # a picture stamped t shows t + 0.2: for the moment 100.4 take the stamp 100.2
            self.assertEqual(os.path.basename(v.frame_for(100.4)[0]), "000001.jpg")
        finally:
            v.lag = v.offset = 0.0

    def test_no_picture_before_the_first_or_after_the_last(self):
        self.video.lag = self.video.offset = 0.0
        self.assertIsNone(self.video.frame_for(90.0))
        self.assertIsNone(self.video.frame_for(101.6))
        self.assertIsNone(self.video.frame_for(float("nan")))

    def test_a_gap_between_pictures_is_never_black(self):
        v = self.video
        v.lag = v.offset = 0.0
        # no picture within max_gap (0.5 s) of 100.7, but the camera was running: the nearest is shown (it used to be a 204 and a black panel)
        path, gap = v.frame_for(100.7)
        self.assertEqual(os.path.basename(path), "000002.jpg")
        self.assertAlmostEqual(gap, 0.3, places=6)
        self.assertEqual(os.path.basename(v.frame_for(100.71)[0]), "000003.jpg")
        self.assertIsNotNone(v.frame_for(100.0 - 0.4))     # the margin before the first and after the last picture is max_gap
        self.assertIsNotNone(v.frame_for(101.0 + 0.4))

    def test_the_clock_runs_on_between_calls(self):
        v = ReplayVideo(self.tmp.name, "left", lag=0.0, offset=0.0)
        try:
            v.now = 100.0
            time.sleep(0.05)
            self.assertEqual(v.now, 100.0)                   # a fixed moment stands still
            v.set_clock(100.0, 2.0)
            a = v.now
            time.sleep(0.2)
            b = v.now
            self.assertGreaterEqual(a, 100.0)
            self.assertGreater(b - a, 0.3)                   # about 0.4: it ran on at twice the speed
            self.assertLess(b - a, 1.0)
            v.now = 101.0                                    # a fixed moment again
            self.assertEqual(v.now, 101.0)
        finally:
            v.stop()

    def test_the_page_can_ask_for_another_lag(self):
        v = self.video
        v.lag = v.offset = 0.0
        v.now = 100.4
        got = lambda q: urllib.request.urlopen(self.url + q, timeout=5).read()
        self.assertEqual(got("?n=1&lag=0.2"), b"\xff\xd8fake-jpeg-1\xff\xd9")
        self.assertEqual(got("?n=1&lag=-0.6"), b"\xff\xd8fake-jpeg-3\xff\xd9")
        for bad in ("lag=nan", "lag=abc", "lag=99", "lag="):      # unusable values fall back to the default lag
            self.assertEqual(got("?" + bad), b"\xff\xd8fake-jpeg-2\xff\xd9", bad)

    def test_served_over_http_for_the_replayed_moment(self):
        self.video.lag = self.video.offset = 0.0
        self.video.now = 100.4
        r = urllib.request.urlopen(self.url, timeout=5)
        self.assertEqual((r.status, r.headers["Content-Type"], r.headers["Cache-Control"]), (200, "image/jpeg", "no-store"))
        self.assertEqual(r.read(), b"\xff\xd8fake-jpeg-2\xff\xd9")
        self.video.now = 101.0
        self.assertEqual(urllib.request.urlopen(self.url + "?n=7", timeout=5).read(), b"\xff\xd8fake-jpeg-3\xff\xd9")   # a cache-buster is fine

    def test_204_when_the_camera_was_not_running(self):
        self.video.lag = self.video.offset = 0.0
        self.video.now = 50.0
        r = urllib.request.urlopen(self.url, timeout=5)
        self.assertEqual((r.status, r.read()), (204, b""))

    def test_only_one_url_and_listens_on_this_machine_only(self):
        for path in ("/", "/index.npz", "/000000.jpg", "/../index.npz", "/current.jpg/../x"):
            with self.assertRaises(urllib.error.HTTPError, msg=path) as cm:
                urllib.request.urlopen(self.url.replace("/current.jpg", path), timeout=5)
            self.assertEqual(cm.exception.code, 404, path)
        self.assertEqual(self.video.server.server_address[0], "127.0.0.1")

    def test_a_separate_process_serves_the_same_thing_on_the_shared_clock(self):
        v = ReplayVideo(self.tmp.name, "left", lag=0.0, offset=0.0)
        try:
            v.start(0)
            self.assertIsNotNone(v.proc)
            self.assertIsNone(v.proc.poll())
            url = f"http://127.0.0.1:{v.port}/current.jpg"
            v.now = 100.2
            self.assertEqual(urllib.request.urlopen(url, timeout=10).read(), b"\xff\xd8fake-jpeg-1\xff\xd9")
            v.now = 101.0       # changed after start: the child sees it (shared memory)
            self.assertEqual(urllib.request.urlopen(url, timeout=10).read(), b"\xff\xd8fake-jpeg-3\xff\xd9")
        finally:
            proc = v.proc
            v.stop()
        self.assertIsNone(v.proc)
        self.assertIsNotNone(proc.poll(), "the server process must end when the replay stops it")

    def test_a_start_error_is_reported(self):
        with tempfile.TemporaryDirectory() as t:
            v = ReplayVideo(self.tmp.name, "left")
            v.export = t    # the child builds its own from export and side
            with self.assertRaises(FileNotFoundError):
                v.start(0)

    def test_bad_inputs(self):
        with self.assertRaises(FileNotFoundError):
            ReplayVideo(self.tmp.name, "right")
        with self.assertRaises(ValueError):
            ReplayVideo(self.tmp.name, "up")
        with tempfile.TemporaryDirectory() as t:     # an index that names a file with a path in it
            d = os.path.join(t, "zed_left")
            os.makedirs(d)
            np.savez(os.path.join(d, "index.npz"), stamp=np.array([1.0]), filename=np.array(["../secret.jpg"]))
            with self.assertRaises(ValueError):
                ReplayVideo(t, "left")


if __name__ == "__main__":
    unittest.main()
