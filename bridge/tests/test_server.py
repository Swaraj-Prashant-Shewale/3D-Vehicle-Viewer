"""FeedServer: only the UI files are served, stale frames are not replayed, viewers are capped, and a web page that is not
the bridge's own cannot read the feed (the Origin check).

Ports used here: 38770-38774 and 38071 (above), 38851-38855 (the Origin check; 38850 is PORT + 85 of test_node.py)."""
import asyncio
import base64
import os
import socket
import sys
import time
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from feed_server import FeedServer, check_origin, normalise_host, normalise_origin, _request_headers  # noqa: E402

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


# ---------------------------------------------------------------- the Origin check
def ws_frames(data):
    """[(opcode, payload)] of the unmasked frames a server sent."""
    out, i = [], 0
    while i + 2 <= len(data):
        op, n = data[i] & 0x0F, data[i + 1] & 0x7F
        i += 2
        if n == 126:
            n, i = int.from_bytes(data[i:i + 2], "big"), i + 2
        elif n == 127:
            n, i = int.from_bytes(data[i:i + 8], "big"), i + 8
        out.append((op, data[i:i + n]))
        i += n
    return out


def raw_handshake(port, origin=None, host="127.0.0.1", more=(), until="close", seconds=3.0):
    """A hand-made WebSocket handshake (so Host and Origin can be anything). Returns (status line, frames received after it).
    until="close": read until the server's close frame (plus a short grace period for anything after it); "text": until a text frame."""
    lines = ["GET / HTTP/1.1"] + ([f"Host: {host}"] if host is not None else []) + [
        "Upgrade: websocket", "Connection: Upgrade", "Sec-WebSocket-Version: 13",
        "Sec-WebSocket-Key: " + base64.b64encode(os.urandom(16)).decode()]
    lines += ([f"Origin: {origin}"] if origin is not None else []) + list(more)
    data, end, seen = b"", time.monotonic() + seconds, None
    with socket.create_connection(("127.0.0.1", port), timeout=5) as sock:
        sock.sendall(("\r\n".join(lines) + "\r\n\r\n").encode())
        sock.settimeout(0.1)
        while time.monotonic() < end:
            try:
                chunk = sock.recv(65536)
            except socket.timeout:
                chunk = None
            except OSError:
                break
            if chunk == b"":
                break
            data += chunk or b""
            head, sep, body = data.partition(b"\r\n\r\n")
            ops = [op for op, _ in ws_frames(body)] if sep else []
            if until == "text" and 1 in ops:
                break
            if until == "close" and 8 in ops:
                seen = seen or time.monotonic() + 0.3  # a frame sent after the close would arrive within this
                end = min(end, seen)
            if sep and not head.startswith(b"HTTP/1.1 101"):
                end = min(end, time.monotonic() + 0.3)
    head, _, body = data.partition(b"\r\n\r\n")
    return head.split(b"\r\n")[0].decode(errors="replace"), ws_frames(body)


def refused(frames):
    """True when the frames are exactly one close frame with code 1008 (no data frame, the cached one included)."""
    return len(frames) == 1 and frames[0][0] == 8 and int.from_bytes(frames[0][1][:2], "big") == 1008 and frames[0][1][2:] == b"origin not allowed"


class FakeHeaders:
    def __init__(self, **values):
        self.values = values

    def get_all(self, name):
        return list(self.values.get(name, []))


class OriginRulesTest(unittest.TestCase):
    """check_origin() on its own: every rule, every attack string. No network."""

    def ok(self, origin, host="jetson:8765", origins=(), hosts=()):
        o = [] if origin is None else origin if isinstance(origin, list) else [origin]
        h = [] if host is None else host if isinstance(host, list) else [host]
        return check_origin(o, h, origins, hosts)

    def allowed(self, *a, **k):
        ok, why = self.ok(*a, **k)
        self.assertTrue(ok, (a, k, why))

    def refuse(self, *a, **k):
        ok, why = self.ok(*a, **k)
        self.assertFalse(ok, (a, k, why))
        return why

    def test_rule_1_no_origin_is_a_script_not_a_web_page(self):
        for host in ("jetson:8765", None, "evil.example", ["a", "b"], ""):
            self.allowed(None, host)
        self.assertEqual(check_origin([], []), (True, "no Origin header (not a web page)"))

    def test_rule_1_several_empty_or_unparseable_origins_are_refused(self):
        self.refuse(["http://localhost", "http://localhost"])
        self.refuse(["http://localhost", "http://evil.example"])
        self.refuse(["http://evil.example", "http://localhost"])
        for bad in ("", " ", "\t", "\n", "   http://localhost", "http://localhost   ", None, 5, b"http://localhost"):
            self.refuse([bad])

    def test_rule_3_attack_strings_are_refused(self):
        for bad in ("null", "NULL", "file://", "file:///C:/x.html", "chrome-extension://abcdefghijklmnop", "moz-extension://abc", "about:blank", "data:text/html,x",
                    "http://localhost@evil.example", "http://localhost:80@evil.example", "http://user:pw@localhost", "http://evil.example@localhost",
                    "http://localhost.evil.example", "http://127.0.0.1.evil.example", "http://127.0.0.1.evil.example:8000",
                    "http://evil.example#@localhost", "http://evil.example?@localhost", "http://evil.example/@localhost", "http://evil.example\\@localhost",
                    "http://localhost/path", "http://localhost/?x=1", "http://localhost#f", "http://localhost//", "http://localhost/a/",
                    "ftp://localhost", "ws://localhost", "wss://localhost", "javascript://localhost", "localhost", "//localhost", "localhost:8000", "http:localhost",
                    "http://", "https://", "http:///", "http://:80", "http://localhost:", "http://localhost:99999", "http://localhost:65536", "http://localhost:0",
                    "http://localhost:-1", "http://localhost:80:80", "http://localhost:+80", "http://localhost:8o",
                    "http://[::1", "http://::1", "http://::1:80", "http://[::1]x", "http://[::1]:", "http://[::1%25eth0]", "http://[::1%eth0]", "http://[]", "http://[:::1]",
                    "http://[::1]:99999", "http://[localhost]",
                    "http://localhost%2e", "http://local%68ost", "http://%6cocalhost", "http://localhost%00",
                    "http:// localhost", "http://localhost ", "http://local host", "http://localhost\n", "http://localhost\r\nX: y", "http://local\x00host",
                    "http://local\thost", "http://localhost\x7f", "http://localhost\x1b[0m",
                    "http://l\u043ecalhost", "http://\u217clocalhost", "http://\uff4cocalhost", "http://localhost\u3002", "http://localhost\u200b", "http://b\u00fccher.example",
                    "http://j\u0435tson", "http://localhost\u00e9",
                    "http://" + "a" * 300, "http://" + "a" * 1000 + ".localhost", "http://" + "a" * 64 + ".localhost", "http://localhost" + ":8000" * 80,
                    "http://127.1", "http://127.0.1", "http://0x7f.0.0.1", "http://0x7f000001", "http://2130706433", "http://0177.0.0.1", "http://127.000.000.001",
                    "http://127.0.0.256", "http://127.0.0.1.1", "http://1.2.3", "http://..", "http://.", "http://.localhost", "http://a..localhost", "http://-a.localhost",
                    "http://a-.localhost", "http://a b.localhost", "http://ex*ample.localhost",
                    "HTTP//localhost", "http:/localhost", "http:////localhost", "xhttp://localhost", "http://localhost\u0000"):
            ok, why = self.ok(bad, host="localhost:8765")
            self.assertFalse(ok, (bad, why))
            self.assertLessEqual(len(why), 400, "a hostile value must not make a long log line")

    def test_rule_3_the_literal_null_is_refused_unless_listed(self):
        self.assertIn("ws_origins", self.refuse("null"))
        self.assertIn("unsafe", self.refuse("null"))
        self.refuse("null", host="localhost:8765")
        self.allowed("null", origins=["null"])
        self.refuse("null", origins=["Null"])  # the entry is the exact word, as a browser writes it
        self.refuse("null", origins=["http://null"])
        self.refuse("http://null", origins=["null"])

    def test_rule_4_listed_origins(self):
        listed = ["http://192.168.1.20:8000", "HTTPS://Bridge.Example.:443/", "http://[FE80::1]:9", "http://viewer.example:8080"]
        for origin in ("http://192.168.1.20:8000", "HTTP://192.168.1.20:8000", "http://192.168.1.20:8000/", "https://bridge.example", "https://bridge.example:443",
                       "https://BRIDGE.EXAMPLE./", "http://[fe80::1]:9", "http://[FE80:0:0:0:0:0:0:1]:9", "http://viewer.example:8080"):
            self.allowed(origin, host="elsewhere:8765", origins=listed)
        for origin in ("http://192.168.1.20:8001", "http://192.168.1.20", "http://192.168.1.20:80", "http://192.168.1.21:8000", "http://bridge.example",
                       "http://bridge.example:443", "https://bridge.example:8443", "http://x.bridge.example", "http://[fe80::1]:10", "http://[fe80::2]:9",
                       "https://192.168.1.20:8000", "http://viewer.example", "http://viewer.example:8080.evil.example"):
            self.refuse(origin, host="elsewhere:8765", origins=listed)
        self.allowed("http://viewer.example:8080", host=None, origins=listed)  # rule 4 does not need a Host header
        self.allowed("http://viewer.example:8080", host=["a", "b"], origins=listed)
        self.allowed("http://viewer.example:8080", host=[], origins=("http://viewer.example:8080",))

    def test_rule_4_bad_entries_allow_nothing(self):
        junk = ["http://localhost@evil.example", 5, None, "", " ", "evil.example", "//evil.example", "http://evil.example/path", "http://evil.example/p?q",
                "http://", "*", "http://*.evil.example", "http://evil.example:99999", "ftp://evil.example", ["http://evil.example"], b"http://evil.example",
                "http://evil.example http://other.example", "http://evil.exampl\u00e9"]
        self.refuse("http://evil.example", host="x", origins=junk)
        self.refuse("http://evil.example", host="x:1", hosts=junk)
        self.refuse("http://evil.example", host="evil.example:1", hosts=[j for j in junk if j != "evil.example"])  # (that one is a valid host name)
        self.refuse("null", origins=junk)
        self.refuse("http://evil.example", host="x", origins=junk + ["http://other.example"])

    def test_rule_5_this_machine_is_always_allowed(self):
        for origin in ("http://localhost", "http://localhost:8000", "https://localhost:8443", "HTTP://LOCALHOST", "http://localhost.", "http://LocalHost:1/",
                       "http://foo.localhost", "http://a.b.localhost:3000", "http://FOO.LOCALHOST.:3000", "http://127.0.0.1", "http://127.0.0.1:65535",
                       "http://127.0.0.0", "http://127.1.2.3:80", "http://127.255.255.255", "http://127.0.0.1.", "https://127.0.0.1:443",
                       "http://[::1]", "http://[::1]:5000", "HTTP://[::1]:80/", "http://[0:0:0:0:0:0:0:1]", "http://[0000::0001]:9"):
            for host in ("jetson:8765", "evil.example:8765", None, [], ["a", "b"], "", "[::1]:9"):
                self.allowed(origin, host=host)
        for origin in ("http://128.0.0.1", "http://126.255.255.255", "http://0.0.0.0", "http://[::]", "http://[::2]", "http://[::ffff:127.0.0.1]",
                       "http://[::ffff:7f00:1]", "http://[0:0:0:0:0:ffff:7f00:1]", "http://[::127.0.0.1]", "http://xlocalhost", "http://localhost.localdomain",
                       "http://notlocalhost", "http://localhost-evil", "http://localhosts", "http://evil.example.localhost.evil.example", "http://localhost.example",
                       "http://localhostx.localhost.x", "http://x.localhost.com", "http://localhost6", "http://ip6-localhost", "http://[fe80::1]"):
            self.refuse(origin, host="jetson:8765")

    def test_rule_6_the_page_is_served_by_the_host_it_connects_to(self):
        for origin, host in (("http://jetson:8000", "jetson:8765"), ("http://jetson", "jetson"), ("HTTP://JETSON.:80/", "Jetson:8765"), ("http://jetson:8000", "JETSON.:1"),
                             ("https://jetson", "jetson:8765"), ("http://192.168.1.20:8000", "192.168.1.20:8765"), ("http://192.168.1.20:1", "192.168.1.20:65535"),
                             ("http://192.168.1.20", "192.168.1.20"), ("http://10.0.0.5:8000", "10.0.0.5."), ("http://[fe80::1]:8000", "[fe80::1]:8765"),
                             ("http://[FE80:0::1]", "[fe80::1]"), ("http://[2001:db8::5]:8000", "[2001:DB8:0:0:0:0:0:5]:8765"),
                             ("http://bridge.local:8000", "bridge.local:8765"), ("http://Bridge.LOCAL", "bridge.local."), ("http://a.b.local", "a.b.local:1"),
                             ("http://x_y", "x_y:8765"), ("http://car-1", "car-1:8765"), ("http://xn--jtson-bsa", "xn--jtson-bsa:1")):
            self.allowed(origin, host=host)
            self.allowed(origin, host=[host])
        self.refuse("http://192.168.1.20:8000", host="192.168.1.21:8765")
        self.refuse("http://jetson:8000", host="jetson2:8765")
        self.refuse("http://jetson:8000", host="jetson.local:8765")
        self.refuse("http://jetson.local", host="jetson:8765")
        self.refuse("http://192.168.1.20", host="[::ffff:192.168.1.20]:8765")
        self.refuse("http://[::ffff:192.168.1.20]", host="192.168.1.20:8765")

    def test_rule_6_the_dns_rebinding_defence(self):
        why = self.refuse("http://evil.example", host="evil.example:8765")  # the attacker's name points at the bridge: Host is the attacker's name
        self.assertIn("ws_hosts", why)
        self.assertIn("'evil.example'", why)
        for host in ("evil.example", "evil.example:8765", "EVIL.EXAMPLE.:8765", "bridge.corp.example:8765"):
            self.refuse("http://" + host.split(":")[0].rstrip("."), host=host)
        self.refuse("http://evil.example:8000", host="evil.example:8765")
        self.refuse("https://evil.example", host="evil.example:8765")
        self.refuse("http://evil.example", host="jetson:8765")
        self.refuse("http://jetson", host="evil.example:8765")
        self.refuse("http://localhost.evil.example", host="localhost.evil.example:8765")
        self.refuse("http://127.0.0.1.evil.example", host="127.0.0.1.evil.example:8765")
        self.refuse("http://jetson.evil.example", host="jetson.evil.example:8765")
        self.refuse("http://jetson.local.evil.example", host="jetson.local.evil.example:8765")
        self.refuse("http://local", host="local.example:8765")
        self.refuse("http://1.2.3.4.example", host="1.2.3.4.example:8765")

    def test_rule_6_ws_hosts(self):
        for hosts in (["evil.example"], ["EVIL.Example."], ["x.example", "evil.example"], ("evil.example",)):
            self.allowed("http://evil.example", host="evil.example:8765", hosts=hosts)
            self.allowed("http://evil.example:3000", host="Evil.Example", hosts=hosts)
            self.allowed("https://evil.example", host="evil.example.:8765", hosts=hosts)
        self.refuse("http://evil.example", host="jetson:8765", hosts=["evil.example"])  # the page's host must be the host it connects to
        self.refuse("http://evil.example", host="evil.example2:8765", hosts=["evil.example"])
        self.refuse("http://x.evil.example", host="x.evil.example:8765", hosts=["evil.example"])  # no wildcards
        self.refuse("http://evil.example.com", host="evil.example.com:8765", hosts=["evil.example"])
        for entry in ("evil.example:8765", "http://evil.example", "http://evil.example/", "*.example", "evil.example/", "evil.example ", "", None, 3):
            self.refuse("http://evil.example", host="evil.example:8765", hosts=[entry])
        why = self.refuse("http://evil.example", host="evil.example:8765", hosts=["other.example"])
        self.assertIn("ws_hosts", why)

    def test_rule_6_the_host_header_must_be_one_sane_value(self):
        self.refuse("http://jetson:8000", host=None)
        self.refuse("http://jetson:8000", host=[])
        self.refuse("http://jetson:8000", host=["jetson:8765", "jetson:8765"])
        self.refuse("http://jetson:8000", host=["jetson:8765", "evil.example"])
        for bad in ("", " ", "jetson ", " jetson", "jetson:", "jetson:abc", "jetson:0", "jetson:99999", "jetson:80:80", "jetson@evil.example", "jetson/",
                    "jetson/path", "jetson?x", "jetson#x", "jetson\\x", "jets\u043en", "jetson\r\nX: y", "jetson\x00", "jet son", "a" * 400, "http://jetson", "[jetson]",
                    "::1", "[::1", "192.168.1", "192.168.1.20.5", "0xc0a80114", "3232235796"):
            self.refuse("http://jetson:8000", host=bad)
        for bad in ("jetson ", "jetson:", "jetson:0", "jetson@jetson", "jets\u043en", "jetson:80:80", "", "jetson\x00"):  # the same name, written badly in Host
            self.refuse("http://jetson", host=bad)
        self.refuse("http://192.168.1.20", host="3232235796")
        self.refuse("http://3232235796", host="3232235796")
        self.refuse("http://192.168.1.20", host=None)
        why = self.refuse("http://jetson:8000", host=None)
        self.assertIn("ws_origins", why)
        self.assertIn("'http://jetson:8000'", why)

    def test_the_log_text_names_the_setting_to_change_and_stays_short(self):
        self.assertIn("ws_origins", self.refuse("http://viewer.example:8080", host="jetson:8765"))
        self.assertIn("'http://viewer.example:8080'", self.refuse("http://viewer.example:8080", host="jetson:8765"))
        self.assertIn("ws_hosts", self.refuse("http://x.example", host="x.example:8765"))
        for origin in ("http://" + "a" * 5000 + ".example", "x" * 5000, "http://x.example/" + "p" * 5000, "\u00e9" * 1000):
            for host in ("h" * 5000, ["h" * 5000, "i" * 5000], "http://" + "h" * 5000):
                self.assertLessEqual(len(self.refuse(origin, host=host)), 400)

    def test_normalising(self):
        for text, want in (("HTTP://Jetson.:80/", "http://jetson"), ("https://Jetson:443", "https://jetson"), ("http://jetson:443", "http://jetson:443"),
                           ("https://jetson:80", "https://jetson:80"), ("http://192.168.1.20:8000", "http://192.168.1.20:8000"), ("http://[FE80:0:0:0:0:0:0:1]:9", "http://[fe80::1]:9"),
                           ("http://[::1]:80", "http://[::1]"), ("null", "null"), ("http://a.b.c/", "http://a.b.c"), ("http://x_y-z:0081", "http://x_y-z:81")):
            self.assertEqual(normalise_origin(text), want, text)
        for text, want in (("Jetson.", "jetson"), ("jetson", "jetson"), ("192.168.1.20", "192.168.1.20"), ("[FE80::1]", "[fe80::1]"), ("bridge.corp.example", "bridge.corp.example")):
            self.assertEqual(normalise_host(text), want, text)
        for text in ("jetson:8765", "[::1]:8765", "::1", "http://jetson", "", " jetson", "*.example", "a/b", None, 7, ["jetson"]):
            self.assertIsNone(normalise_host(text), text)
        for text in (None, 7, "", "http://", ["http://a"], b"http://a"):
            self.assertIsNone(normalise_origin(text), text)

    def test_request_headers_work_with_the_old_and_the_new_websockets_api(self):
        from types import SimpleNamespace as NS
        new, old = FakeHeaders(Origin=["new"]), FakeHeaders(Origin=["old"])
        self.assertIs(_request_headers(NS(request=NS(headers=new))), new)  # websockets 13+
        self.assertIs(_request_headers(NS(request_headers=old)), old)  # 9 to 12
        self.assertIs(_request_headers(NS(request=NS(headers=new), request_headers=old)), new)  # 13 and 14 have both: the new one first
        self.assertIs(_request_headers(NS(request=None, request_headers=old)), old)
        self.assertIsNone(_request_headers(NS()))
        self.assertIsNone(_request_headers(NS(request=NS(), request_headers={"Origin": "plain dict"})))  # no get_all: not usable
        self.assertIsNone(_request_headers(NS(request=NS(headers=None))))
        import websockets.datastructures
        h = websockets.datastructures.Headers([("Origin", "http://a"), ("origin", "http://b"), ("Host", "h")])
        self.assertEqual(h.get_all("Origin"), ["http://a", "http://b"])  # what check_origin is given, whatever the case on the wire
        self.assertEqual(h.get_all("Missing"), [])


class OriginHandlerTest(unittest.TestCase):
    """FeedServer._origin_ok without a network: fail closed, count, log once."""

    def test_unreadable_headers_fail_closed_and_are_logged_once(self):
        from types import SimpleNamespace as NS
        logs = []
        s = FeedServer("127.0.0.1", 1, log=logs.append)
        for _ in range(3):
            self.assertFalse(s._origin_ok(NS()))
        self.assertEqual(s.refused, 3)
        self.assertEqual(len(logs), 1, logs)
        self.assertIn("ws_check_origin: false", logs[0])
        self.assertIn("websockets version", logs[0])

    def test_an_error_while_checking_refuses(self):
        from types import SimpleNamespace as NS

        class Broken:
            def get_all(self, name):
                raise RuntimeError("boom")
        logs = []
        s = FeedServer("127.0.0.1", 1, log=logs.append)
        self.assertFalse(s._origin_ok(NS(request=NS(headers=Broken()))))
        self.assertEqual((s.refused, len(logs)), (1, 1))

    def test_works_with_either_headers_api(self):
        from types import SimpleNamespace as NS
        s = FeedServer("127.0.0.1", 1, log=lambda m: None, origins=["http://viewer.example:8080"])
        for wrap in (lambda h: NS(request=NS(headers=h)), lambda h: NS(request_headers=h)):
            self.assertTrue(s._origin_ok(wrap(FakeHeaders(Host=["jetson:8765"]))))
            self.assertTrue(s._origin_ok(wrap(FakeHeaders(Origin=["http://localhost:1"], Host=["jetson:8765"]))))
            self.assertTrue(s._origin_ok(wrap(FakeHeaders(Origin=["http://viewer.example:8080"], Host=["jetson:8765"]))))
            self.assertFalse(s._origin_ok(wrap(FakeHeaders(Origin=["http://evil.example"], Host=["jetson:8765"]))))
        self.assertEqual(s.refused, 2)

    def test_log_lines_are_once_per_pair_and_at_most_20_pairs(self):
        from types import SimpleNamespace as NS
        logs = []
        s = FeedServer("127.0.0.1", 1, log=logs.append)
        evil = NS(request=NS(headers=FakeHeaders(Origin=["http://evil.example"], Host=["jetson:8765"])))
        for _ in range(50):
            self.assertFalse(s._origin_ok(evil))
        self.assertEqual((s.refused, len(logs)), (50, 1))
        self.assertIn("ws_origins", logs[0])
        self.assertIn("http://evil.example", logs[0])
        for i in range(100):
            s._origin_ok(NS(request=NS(headers=FakeHeaders(Origin=[f"http://evil{i}.example"], Host=["jetson:8765"]))))
        self.assertEqual(s.refused, 150)
        self.assertEqual(len(logs), 21)                    # 20 different refusals, then ONE line that says there are more
        self.assertIn("more different refused connections", logs[-1])
        self.assertIn("ws_origins", logs[-1])
        self.assertLessEqual(len(s._refusals_logged), 20)
        for i in range(100, 200):                          # and nothing more, however many come
            s._origin_ok(NS(request=NS(headers=FakeHeaders(Origin=[f"http://evil{i}.example"], Host=["jetson:8765"]))))
        self.assertEqual(len(logs), 21)

    def test_a_log_callable_that_raises_does_not_change_the_outcome(self):
        from types import SimpleNamespace as NS

        def bad_log(m):
            raise RuntimeError("log is broken")
        s = FeedServer("127.0.0.1", 1, log=bad_log)
        self.assertFalse(s._origin_ok(NS(request=NS(headers=FakeHeaders(Origin=["http://evil.example"], Host=["jetson:8765"])))))
        self.assertTrue(s._origin_ok(NS(request=NS(headers=FakeHeaders(Host=["jetson:8765"])))))
        self.assertEqual(s.refused, 1)

    def test_unicode_case_folding_cannot_make_a_scheme(self):
        from feed_server import check_origin, normalise_origin
        for bad in ("http\u017f://x.example", "HTTP\u212a://x.example", "https\u017f://x.example"):
            ok, _ = check_origin([bad], ["x.example:8765"])
            self.assertFalse(ok, bad)
            self.assertIsNone(normalise_origin(bad), bad)
        self.assertEqual(normalise_origin("HTTP://X.Example:80"), "http://x.example")

    def test_none_for_the_lists_means_none(self):
        s = FeedServer(origins=None, hosts=None)
        self.assertEqual((s.origins, s.hosts), ((), ()))

    def test_defaults_are_the_secure_ones(self):
        s = FeedServer()
        self.assertEqual((s.origin_check, s.origins, s.hosts, s.refused), (True, (), (), 0))
        for odd in (None, 0, "", "false", [], 1):  # only an explicit False turns it off
            self.assertTrue(FeedServer(origin_check=odd).origin_check, odd)
        self.assertFalse(FeedServer(origin_check=False).origin_check)


class OriginServerTest(unittest.TestCase):
    """A real FeedServer and real handshakes. Ports 38851 (extra origin and host, 2 viewers), 38852 (check off), 38853 (defaults), 38854 and 38855 (log)."""

    @classmethod
    def setUpClass(cls):
        cls.a = FeedServer("127.0.0.1", 38851, max_clients=2, log=lambda m: None, origins=["http://viewer.example:8080"], hosts=["bridge.example"])
        cls.b = FeedServer("127.0.0.1", 38852, log=lambda m: None, origin_check=False)
        cls.c = FeedServer("127.0.0.1", 38853, log=lambda m: None)
        for s in (cls.a, cls.b, cls.c):
            s.start()

    @classmethod
    def tearDownClass(cls):
        for s in (cls.a, cls.b, cls.c):
            s.stop()

    @staticmethod
    def idle(server):
        """Wait until the server has dropped every client it had (a closed connection leaves the set a moment later)."""
        end = time.monotonic() + 3
        while server.clients and time.monotonic() < end:
            time.sleep(0.02)
        return not server.clients

    def test_a_refused_page_gets_a_close_with_code_1008_and_no_frame_not_even_the_cached_one(self):
        import websockets
        self.assertTrue(self.idle(self.a))
        self.a.broadcast('{"cached":1}')

        async def go(origin):
            async with websockets.connect("ws://127.0.0.1:38851", origin=origin) as ws:
                with self.assertRaises(websockets.exceptions.ConnectionClosed) as cm:
                    await asyncio.wait_for(ws.recv(), 3)  # the first thing that happens is the close: no frame came before it
                return cm.exception.rcvd.code, cm.exception.rcvd.reason
        before = self.a.refused
        for origin in ("http://evil.example", "http://evil.example:80", "https://evil.example", "http://192.168.1.77:8000", "null", "file://", "http://localhost.evil.example",
                       "http://localhost@evil.example", "http://127.0.0.1.evil.example", "chrome-extension://abc", "", "http://viewer.example", "http://viewer.example:8081"):
            self.a.broadcast('{"cached":1}')
            self.assertEqual(asyncio.run(go(origin)), (1008, "origin not allowed"), origin)
        self.assertEqual(self.a.refused - before, 13)
        self.assertTrue(self.idle(self.a))
        self.assertEqual(len(self.a.clients), 0, "a refused connection is never counted")

    def test_raw_refused_handshake_sends_only_the_close_frame(self):
        self.assertTrue(self.idle(self.a))
        self.a.broadcast('{"cached":1}')
        status, frames = raw_handshake(38851, origin="http://evil.example", host="127.0.0.1:38851")
        self.assertTrue(status.startswith("HTTP/1.1 101"), status)  # the upgrade happens, then the connection is closed with 1008
        self.assertTrue(refused(frames), frames)

    def test_an_allowed_page_gets_the_cached_frame_and_live_frames(self):
        import websockets

        async def go(origin):
            async with websockets.connect("ws://127.0.0.1:38851", origin=origin) as ws:
                first = await asyncio.wait_for(ws.recv(), 3)
                self.a.broadcast('{"live":1}')
                return first, await asyncio.wait_for(ws.recv(), 3)
        for origin in (None, "http://localhost:8000", "http://127.0.0.1:1", "http://[::1]:9", "https://x.localhost", "http://viewer.example:8080", "HTTP://VIEWER.example:8080/"):
            self.assertTrue(self.idle(self.a))
            self.a.broadcast('{"cached":1}')
            self.assertEqual(asyncio.run(go(origin)), ('{"cached":1}', '{"live":1}'), origin)

    def test_raw_allowed_handshake_gets_the_cached_frame(self):
        for origin in (None, "http://localhost:3000", "http://viewer.example:8080"):
            self.assertTrue(self.idle(self.a))
            self.a.broadcast('{"cached":1}')
            status, frames = raw_handshake(38851, origin=origin, host="127.0.0.1:38851", until="text")
            self.assertTrue(status.startswith("HTTP/1.1 101"), status)
            self.assertEqual(frames[:1], [(1, b'{"cached":1}')], (origin, frames))

    def test_host_header_rules_with_real_handshakes(self):
        servers = {38851: self.a, 38852: self.b, 38853: self.c}
        cases = (  # port, Origin, Host, allowed
            (38853, "http://192.168.1.20:8000", "192.168.1.20:38853", True),  # the bridge's own UI by IP address
            (38853, "http://jetson:8000", "jetson:38853", True),  # by a short name
            (38853, "http://car.local:8000", "car.local:38853", True),  # by an mDNS name
            (38853, "http://[fe80::1]:8000", "[fe80::1]:38853", True),
            (38853, "http://evil.example", "evil.example:38853", False),  # DNS rebinding: the attacker's name points at the bridge
            (38853, "http://evil.example:8000", "evil.example", False),
            (38853, "http://192.168.1.77:8000", "127.0.0.1:38853", False),  # another machine's page, the feed addressed by IP
            (38853, "http://192.168.1.77:8000", "192.168.1.20:38853", False),
            (38853, "http://bridge.example:8000", "bridge.example:38853", False),  # not listed on this server
            (38851, "http://bridge.example:8000", "bridge.example:38851", True),  # listed in ws_hosts on that one
            (38851, "http://bridge.example:8000", "other.example:38851", False),
            (38851, "http://evil.example:8000", "bridge.example:38851", False),
            (38851, "http://viewer.example:8080", "anything:38851", True),  # ws_origins
            (38852, "http://evil.example", "evil.example:38852", True),  # the check is off
            (38852, "null", "127.0.0.1:38852", True))
        for port, origin, host, want in cases:
            case = (port, origin, host)
            self.assertTrue(self.idle(servers[port]))
            servers[port].broadcast('{"cached":1}')
            status, frames = raw_handshake(port, origin=origin, host=host, until="text" if want else "close")
            self.assertTrue(status.startswith("HTTP/1.1 101"), (case, status))
            if want:
                self.assertEqual(frames[:1], [(1, b'{"cached":1}')], case)
            else:
                self.assertTrue(refused(frames), (case, frames))

    def test_two_origin_headers_or_no_host_never_get_a_frame(self):
        import logging
        quiet = logging.getLogger("websockets.server")  # websockets itself refuses these handshakes and logs the traceback
        old = quiet.level
        quiet.setLevel(logging.CRITICAL)
        self.addCleanup(quiet.setLevel, old)
        self.assertTrue(self.idle(self.a))
        self.a.broadcast('{"cached":1}')
        for kw in (dict(origin="http://localhost", more=["Origin: http://evil.example"]), dict(origin="http://evil.example", more=["Origin: http://localhost"]),
                   dict(origin="http://192.168.1.77:8000", host=None)):
            status, frames = raw_handshake(38851, **{"host": "127.0.0.1:38851", **kw}, seconds=1.5)
            if status.startswith("HTTP/1.1 101"):  # upgraded: then only a close; any other answer (a 400) is a refusal of the handshake itself
                self.assertEqual([f for f in frames if f[0] != 8], [], (kw, frames))

    def test_the_cap_of_viewers_is_unchanged_and_refused_pages_do_not_count(self):
        import websockets
        self.assertTrue(self.idle(self.a))

        async def live(ws):
            while True:  # skip a cached frame that may still be fresh
                if await asyncio.wait_for(ws.recv(), 3) == '{"live":2}':
                    return True

        async def go():
            for _ in range(5):  # refused pages fill nothing
                async with websockets.connect("ws://127.0.0.1:38851", origin="http://evil.example") as bad:
                    with self.assertRaises(websockets.exceptions.ConnectionClosed):
                        await asyncio.wait_for(bad.recv(), 3)
            async with websockets.connect("ws://127.0.0.1:38851", origin="http://localhost:8000") as one, websockets.connect("ws://127.0.0.1:38851") as two:
                await asyncio.sleep(0.2)
                async with websockets.connect("ws://127.0.0.1:38851", origin="http://localhost:1") as third:  # allowed, but over the cap: the usual 1013
                    with self.assertRaises(websockets.exceptions.ConnectionClosed) as cm:
                        while True:
                            await asyncio.wait_for(third.recv(), 3)
                    self.assertEqual(cm.exception.rcvd.code, 1013)
                async with websockets.connect("ws://127.0.0.1:38851", origin="http://evil.example") as bad:  # a refused page is told so, not "too many viewers"
                    with self.assertRaises(websockets.exceptions.ConnectionClosed) as cm:
                        await asyncio.wait_for(bad.recv(), 3)
                    self.assertEqual(cm.exception.rcvd.code, 1008)
                self.a.broadcast('{"live":2}')
                self.assertTrue(await live(one))
                self.assertTrue(await live(two))
        asyncio.run(go())

    def test_check_off_lets_every_page_read_and_says_so(self):
        import websockets
        logs = []
        s = FeedServer("127.0.0.1", 38854, log=logs.append, origin_check=False)
        s.start()
        try:
            self.assertEqual(len(logs), 1, logs)
            self.assertIn("ws_check_origin is false", logs[0])
            self.assertTrue(self.idle(self.b))
            self.b.broadcast('{"cached":1}')

            async def go():
                async with websockets.connect("ws://127.0.0.1:38852", origin="http://evil.example") as ws:
                    return await asyncio.wait_for(ws.recv(), 3)
            self.assertEqual(asyncio.run(go()), '{"cached":1}')
            self.assertEqual((self.b.refused, s.refused), (0, 0))
        finally:
            s.stop()

    def test_refusals_are_logged_once_per_pair_with_the_setting_to_change(self):
        import websockets
        logs = []
        s = FeedServer("127.0.0.1", 38855, log=logs.append)
        s.start()

        async def one(origin):
            async with websockets.connect("ws://127.0.0.1:38855", origin=origin) as ws:
                with self.assertRaises(websockets.exceptions.ConnectionClosed):
                    await asyncio.wait_for(ws.recv(), 3)

        async def go():
            for i in range(30):
                await one("http://evil.example")
            for i in range(30):
                await one(f"http://evil{i}.example")
        try:
            asyncio.run(go())
            self.assertEqual(s.refused, 60)
            self.assertEqual(len(logs), 21, logs)                      # 20 different refusals and ONE line saying there are more
            self.assertIn("more different refused connections", logs[-1])
            self.assertTrue(all("ws_origins" in m and "refused" in m for m in logs[:20]), logs)
            self.assertEqual(sum("http://evil.example'" in m for m in logs), 1)
        finally:
            s.stop()


if __name__ == "__main__":
    unittest.main()
