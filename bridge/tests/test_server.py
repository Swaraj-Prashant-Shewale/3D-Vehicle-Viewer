"""FeedServer: only the UI files are served, stale frames are not replayed, viewers are capped."""
import asyncio
import os
import sys
import time
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from feed_server import FeedServer  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def status(url):
    try:
        return urllib.request.urlopen(url, timeout=5).status
    except urllib.error.HTTPError as e:
        return e.code


class ServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.s = FeedServer("127.0.0.1", 38770, ROOT, 38071, max_clients=2)
        cls.s.start()

    @classmethod
    def tearDownClass(cls):
        cls.s.stop()

    def test_allow_list(self):
        base = "http://127.0.0.1:38071"
        for ok in ("/", "/index.html", "/app.js", "/sim.js", "/sanitize.js", "/vendor/three.module.min.js", "/models/sedan.glb", "/index.html?ws=auto"):
            self.assertEqual(status(base + ok), 200, ok)
        for bad in ("/bridge/ros2_bridge.py", "/bridge/bridge_params.yaml", "/bridge/", "/models/", "/vendor/", "/README.md",
                    "/models/../bridge/ros2_bridge.py", "/models/%2e%2e/bridge/ros2_bridge.py", "/feed_example.py"):
            self.assertEqual(status(base + bad), 404, bad)

    def test_port_in_use_raises(self):
        with self.assertRaises(RuntimeError) as cm:
            FeedServer("127.0.0.1", 38770).start()
        msg = str(cm.exception)
        self.assertIn("WebSocket server could not start on 127.0.0.1:38770", msg)
        self.assertIn("Change ws_port", msg)
        self.assertNotIn("OSError(", msg)  # the plain operating-system text, not a Python repr

    def test_host_that_is_not_an_address_raises_the_same_clear_error(self):
        with self.assertRaises(RuntimeError) as cm:
            FeedServer("no such host.invalid", 38774).start()
        self.assertIn("WebSocket server could not start on no such host.invalid:38774", str(cm.exception))
        self.assertIn("is not an address of this machine", str(cm.exception))
        self.assertNotIn("Is another program", str(cm.exception))  # the port is not the problem here

    def test_ui_port_in_use_raises_and_leaves_no_websocket_server_behind(self):
        import socket
        held = socket.socket()
        held.bind(("127.0.0.1", 0))
        held.listen(1)
        try:
            s = FeedServer("127.0.0.1", 38772, ROOT, held.getsockname()[1])
            with self.assertRaises(RuntimeError) as cm:
                s.start()
            self.assertIn("UI web server could not start", str(cm.exception))
            self.assertIn("ui_port", str(cm.exception))
            for attempt in range(30):  # the half-started WebSocket server shuts down: its port is free again
                time.sleep(0.1)
                s2 = FeedServer("127.0.0.1", 38772)
                try:
                    s2.start()
                    break
                except RuntimeError:
                    if attempt == 29:
                        raise
            s2.stop()
            with self.assertRaises(RuntimeError) as cm2:  # a port number that does not exist is the same clear error
                FeedServer("127.0.0.1", 38773, ROOT, 70000).start()
            self.assertIn("UI web server could not start", str(cm2.exception))
        finally:
            held.close()

    def test_stale_frame_not_replayed_and_viewer_cap(self):
        import websockets
        self.s.broadcast('{"old":1}')
        time.sleep(1.2)

        async def go():
            async with websockets.connect("ws://127.0.0.1:38770") as a, websockets.connect("ws://127.0.0.1:38770") as b:
                with self.assertRaises(asyncio.TimeoutError):
                    await asyncio.wait_for(a.recv(), 0.5)  # 1.2 s old: not sent
                async with websockets.connect("ws://127.0.0.1:38770") as c:  # third viewer over the cap of 2
                    with self.assertRaises(websockets.exceptions.ConnectionClosed):
                        await asyncio.wait_for(c.recv(), 2)
                self.s.broadcast('{"new":1}')
                self.assertEqual(await asyncio.wait_for(a.recv(), 2), '{"new":1}')
                self.assertEqual(await asyncio.wait_for(b.recv(), 2), '{"new":1}')
        asyncio.run(go())


if __name__ == "__main__":
    unittest.main()
