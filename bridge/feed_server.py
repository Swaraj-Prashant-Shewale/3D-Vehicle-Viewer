"""WebSocket broadcaster (and optional static file server for the UI), independent of ROS.

    server = FeedServer(port=8765, ui_dir='..', ui_port=8000); server.start()
    server.broadcast(json_text)        # safe to call from any thread

The page is then at http://<host>:8000/?ws=auto  (`auto` = ws://<same host>:8765; add &wsport=N for another port).
Written to work with websockets 9 through 15 (the handler takes *args; Ubuntu 22.04's apt package is v9).

Exposure: there is no authentication. Anyone who can reach the ports can watch the feed (read-only: client input is
ignored) and load the UI files. Only the UI files are served (index.html, app.js, sim.js, sanitize.js, vendor/, models/), never the
bridge sources or parameter files. Bind to 127.0.0.1 if the vehicle network is not trusted.

Origin check (ws_check_origin, on by default): a web page opened in a browser that can reach the bridge must not be able to read the feed
(cross-site WebSocket hijacking; DNS rebinding is the variant where the page's own host name points at the bridge). A browser always sends
an Origin header with a WebSocket handshake, so a connection is refused (closed with code 1008, before any frame is sent) unless its Origin is
this machine's own (localhost, 127.x, ::1), is listed in ws_origins, or equals the host the page was fetched from (the Host header) while
that host is an IP address, localhost, a single-label name (jetson), a .local / .localhost name or listed in ws_hosts. See check_origin().
What it does NOT do: it is no authentication. A client that sends no Origin header (a script, Foxglove, curl) is allowed, and ws_host still
defaults to 0.0.0.0, so anyone on the network with a script can still read the feed. A page on a name the owner never listed cannot.
"""
from __future__ import annotations

import asyncio
import errno
import functools
import http.server
import ipaddress
import os
import re
import socket
import threading
import time
import urllib.parse

UI_FILES = {"/", "/index.html", "/app.js", "/sim.js", "/sanitize.js"}
UI_DIRS = ("/vendor/", "/models/")


# ---- the Origin check (pure functions: no network, no websockets import)
_NAME_RE = re.compile(r"[a-z0-9](?:[a-z0-9_-]{0,61}[a-z0-9])?(?:\.[a-z0-9](?:[a-z0-9_-]{0,61}[a-z0-9])?)*")
_V6_RE = re.compile(r"\[([0-9a-f:.]+)\](?::([0-9]{1,5}))?")
_PORT_RE = re.compile(r"[0-9]{1,5}")
_ORIGIN_RE = re.compile(r"(https?)://([^/]*)/?", re.I | re.A)   # re.A: Unicode case folding must not let U+017F match the "s" of https
_DEFAULT_PORT = {"http": 80, "https": 443}


def _shown(text, limit=80) -> str:
    text = repr(text)
    return text if len(text) <= limit else text[:limit - 1] + "..."


def _authority(text):
    """'host' or 'host:port' -> (host, port or None) with the host lower-cased, one trailing dot removed, an IPv4 address in its plain
    form and an IPv6 address in brackets; None for anything else. Strict: printable ASCII only (no spaces, control characters or
    non-ASCII look-alikes), no user name, path, query, fragment or % escapes, a name of valid labels, an IPv4 address of four plain
    numbers (so 127.1, 0x7f.1 and 2130706433 are not addresses)."""
    if not isinstance(text, str) or not 0 < len(text) <= 300 or not all("!" <= c <= "~" for c in text) or any(c in text for c in "/\\@?#%"):
        return None
    text = text.lower()
    if text.startswith("["):
        m = _V6_RE.fullmatch(text)
        if not m:
            return None
        try:
            host = f"[{ipaddress.IPv6Address(m[1])}]"
        except ValueError:
            return None
        port = m[2]
    else:
        host, sep, port = text.partition(":")
        if sep and not _PORT_RE.fullmatch(port):  # also "a:b:c", "host:" and an unbracketed IPv6 address
            return None
        port = port if sep else None
        host = host[:-1] if host.endswith(".") else host
        if re.fullmatch(r"[0-9.]+", host):
            try:
                host = str(ipaddress.IPv4Address(host))
            except ValueError:
                return None
        elif len(host) > 253 or not _NAME_RE.fullmatch(host):
            return None
    if port is not None and not 1 <= int(port) <= 65535:
        return None
    return host, (int(port) if port is not None else None)


def _origin_parts(text):
    """An Origin value -> (scheme, host, port), the port None when it is absent or the scheme's default; None if it is not a plain
    http(s) origin. The literal 'null' (file:// pages, sandboxed frames, redirects) gives ('null', '', None)."""
    if text == "null":
        return "null", "", None
    m = _ORIGIN_RE.fullmatch(text) if isinstance(text, str) and len(text) <= 300 else None
    auth = _authority(m[2]) if m else None
    if auth is None:
        return None
    scheme = m[1].lower()
    return scheme, auth[0], (None if auth[1] == _DEFAULT_PORT[scheme] else auth[1])


def normalise_origin(text):
    """The canonical text of an origin ('HTTP://Jetson.:80/' -> 'http://jetson'), or None if it is not 'null' or scheme://host[:port]."""
    parts = _origin_parts(text)
    if parts is None:
        return None
    return "null" if parts[0] == "null" else f"{parts[0]}://{parts[1]}" + (f":{parts[2]}" if parts[2] else "")


def normalise_host(text):
    """A host name or address without a port -> canonical text ('Jetson.' -> 'jetson'; an IPv6 address is written '[::1]'); None otherwise."""
    auth = _authority(text)
    return auth[0] if auth and auth[1] is None else None


def _ip(host):
    try:
        return ipaddress.ip_address(host.strip("[]"))
    except ValueError:
        return None


def _is_loopback(host) -> bool:
    ip = _ip(host)
    if ip is not None:  # not ip.is_loopback: for ::ffff:127.0.0.1 its answer differs between Python versions
        return ip == ipaddress.IPv6Address("::1") if ip.version == 6 else ip in ipaddress.IPv4Network("127.0.0.0/8")
    return host == "localhost" or host.endswith(".localhost")


def _is_local_name(host, allowed_hosts) -> bool:
    """A host that only this network can name (so a page on the internet cannot be on it): an address, localhost, a name without a
    dot (jetson), *.local, *.localhost, or one the owner listed in ws_hosts."""
    return (_ip(host) is not None or "." not in host or host.endswith((".local", ".localhost")) or host in allowed_hosts)


def check_origin(origin_headers, host_headers, allowed_origins=(), allowed_hosts=()):
    """Decide whether a WebSocket handshake may be served -> (allowed, reason). origin_headers / host_headers: the list of values of
    the request's Origin / Host headers (empty list when absent). allowed_origins: ws_origins ('null' allowed, unsafe); allowed_hosts:
    ws_hosts. Both are normalised here; an entry that is not valid is ignored. Rules, in order:
      1. no Origin header: allowed (a script, not a web page: a browser always sends one). Several, or an unparseable one: refused.
      2. the origin is listed in allowed_origins: allowed.
      3. its host is this machine (localhost, *.localhost, 127.0.0.0/8, ::1): allowed.
      4. its host equals the host of the Host header (port ignored) and that host is an address, localhost, a name without a dot, *.local,
         *.localhost or listed in allowed_hosts: allowed. (A page from evil.example whose name points at the bridge sends
         Host: evil.example, which is none of these: the DNS-rebinding defence.)
      5. otherwise refused."""
    if not origin_headers:
        return True, "no Origin header (not a web page)"
    if len(origin_headers) > 1:
        return False, f"{len(origin_headers)} Origin headers"
    raw = origin_headers[0]
    parts = _origin_parts(raw)
    if parts is None:
        return False, f"Origin {_shown(raw)} is not a plain http(s) origin"
    origin = normalise_origin(raw)
    if origin in {normalise_origin(o) for o in allowed_origins}:
        return True, "listed in ws_origins"
    if origin == "null":
        return False, ("Origin 'null' (a file:// page, a sandboxed frame or a redirect): to allow every such page anyway, put "
                       "\"null\" in ws_origins (unsafe)")
    if _is_loopback(parts[1]):
        return True, "a page from this machine"
    hosts = {h for h in map(normalise_host, allowed_hosts) if h}
    first = _authority(host_headers[0]) if len(host_headers) == 1 else None
    served = first[0] if first else None
    if served == parts[1] and _is_local_name(served, hosts):
        return True, "the page's own host"
    shown = f"Origin {_shown(origin)}, Host {_shown(host_headers[0] if len(host_headers) == 1 else host_headers)}"
    if served == parts[1]:
        return False, f"{shown}: if this name is yours, add the host name {served!r} to ws_hosts"
    return False, f"{shown}: if this page is yours, add the page's origin {origin!r} to ws_origins"


def _request_headers(ws):
    """The handshake headers of a connection, whichever websockets API this is: ws.request.headers (13+), ws.request_headers (9-12;
    still there in 13 and 14). None if neither can be read."""
    for owner, name in ((getattr(ws, "request", None), "headers"), (ws, "request_headers")):
        headers = getattr(owner, name, None)
        if hasattr(headers, "get_all"):
            return headers
    return None


class FeedServer:
    def __init__(self, host="0.0.0.0", port=8765, ui_dir=None, ui_port=0, log=print, max_clients=8, origin_check=True, origins=(), hosts=()):
        self.host, self.port, self.ui_dir, self.ui_port, self.log = host, port, ui_dir, ui_port, log
        self.max_clients = max_clients
        self.origin_check, self.origins, self.hosts = origin_check is not False, tuple(origins or ()), tuple(hosts or ())  # only an explicit False turns it off
        self.refused = 0  # connections turned away by the Origin check
        self._refusals_logged: set = set()
        self._cap_logged = False
        self._unreadable_logged = False
        self.clients: set = set()
        self._busy: set = set()
        self._loop: asyncio.AbstractEventLoop | None = None
        self._ready = threading.Event()
        self._last: tuple[float, str] | None = None
        self._http = None
        self._err: Exception | None = None
        self._stop: asyncio.Event | None = None

    # ---- lifecycle
    def start(self, timeout=5.0):
        if not self.origin_check:
            self.log("[feed] warning: ws_check_origin is false, so any web page opened in a browser that can reach this machine can read the live feed")
        threading.Thread(target=self._run, name="feed-ws", daemon=True).start()
        if not self._ready.wait(timeout):
            raise RuntimeError(f"WebSocket server did not start on {self.host}:{self.port}")
        if self._err:
            if isinstance(self._err, socket.gaierror) or getattr(self._err, "errno", None) == errno.EADDRNOTAVAIL:
                raise RuntimeError(f"WebSocket server could not start on {self.host}:{self.port}: {self._err}. ws_host {self.host!r} is not "
                                   "an address of this machine (use 0.0.0.0 for all, or 127.0.0.1 for this machine only)") from self._err
            if isinstance(self._err, OSError):  # most often: the port is taken
                raise RuntimeError(f"WebSocket server could not start on {self.host}:{self.port}: {self._err}. Is another program using "
                                   f"port {self.port}? Change ws_port") from self._err
            raise RuntimeError(f"WebSocket server could not start on {self.host}:{self.port}: {type(self._err).__name__}: {self._err}")
        if self.ui_dir and self.ui_port:
            handler = functools.partial(_UIHandler, directory=str(self.ui_dir))
            server_cls = _HTTPServer6 if ":" in self.host else _HTTPServer
            try:
                self._http = server_cls((self.host, self.ui_port), handler)
            except (OSError, OverflowError) as e:  # OverflowError: a port number above 65535
                self.stop()  # the WebSocket server is already running: shut it down rather than leave it half-started
                raise RuntimeError(f"UI web server could not start on {self.host}:{self.ui_port}: {e}. Is another program using port "
                                   f"{self.ui_port}? Change ui_port, or set ui_port: 0 to run without the built-in UI") from e
            threading.Thread(target=self._http.serve_forever, name="feed-http", daemon=True).start()

    def stop(self):
        if self._http:
            self._http.shutdown()
            self._http.server_close()
        if self._loop and self._stop is not None and self._loop.is_running():
            self._loop.call_soon_threadsafe(self._stop.set)  # lets the server close cleanly

    def _run(self):
        try:
            import websockets  # here so a missing package is reported by start(), not lost in a thread

            async def handler(ws, *_):
                if self.origin_check and not self._origin_ok(ws):
                    await ws.close(1008, "origin not allowed")  # before the client is counted and before any frame (the cached one too)
                    return
                if len(self.clients) >= self.max_clients:
                    await ws.close(1013, "too many viewers")
                    return
                self.clients.add(ws)
                try:
                    if self._last and time.monotonic() - self._last[0] < 1.0:  # never replay a stale frame as live
                        await ws.send(self._last[1])
                    await ws.wait_closed()
                finally:
                    self.clients.discard(ws)
                    self._busy.discard(ws)

            async def main():
                self._stop = asyncio.Event()
                # compression off: per-client deflate of ~130 KB frames costs more CPU than the LAN bandwidth it saves.
                # max_size/max_queue: clients never need to send anything, so do not let them buffer megabytes.
                async with websockets.serve(handler, self.host, self.port, compression=None, max_size=4096, max_queue=1):
                    self._ready.set()
                    await self._stop.wait()

            self._loop = asyncio.new_event_loop()
            asyncio.set_event_loop(self._loop)
            self._loop.run_until_complete(main())
        except Exception as e:  # port in use, websockets missing, ...
            self._err = e
            self.log(f"[feed] websocket server stopped: {e!r}")
        finally:
            self._ready.set()

    def _origin_ok(self, ws) -> bool:
        """The Origin check for one connection (fails closed: headers that cannot be read, or an error here, refuse)."""
        try:
            headers = _request_headers(ws)
            if headers is None:
                if not self._unreadable_logged:
                    self._unreadable_logged = True
                    self.log("[feed] this websockets version does not let the bridge read the request headers, so the Origin check cannot run and "
                             "every connection is refused. Set ws_check_origin: false to turn the check off, or install another websockets version")
                ok, why = False, None  # already said, once
            else:
                ok, why = check_origin(headers.get_all("Origin"), headers.get_all("Host"), self.origins, self.hosts)
        except Exception as e:
            ok, why = False, f"Origin check failed: {type(e).__name__}"
        if not ok:
            self.refused += 1
            try:   # logging must never decide the outcome (a log callable that raises would turn the 1008 refusal into an error)
                if why and why not in self._refusals_logged:
                    if len(self._refusals_logged) < 20:  # a hostile page must not flood the log or memory
                        self._refusals_logged.add(why)
                        self.log(f"[feed] refused a WebSocket connection ({why}). ws_check_origin: false turns the check off (unsafe)")
                    elif not self._cap_logged:   # said once, so that a page that used up the 20 lines cannot hide a real misconfiguration silently
                        self._cap_logged = True
                        self.log("[feed] more different refused connections than the log shows (only the first 20 are logged). If a page of yours is refused, "
                                 "add its origin to ws_origins, or the host name it was opened by to ws_hosts")
            except Exception:
                pass
        return ok

    # ---- sending
    @property
    def has_clients(self) -> bool:
        return bool(self.clients)

    def broadcast(self, text: str):
        self._last = (time.monotonic(), text)
        if self._loop and self._loop.is_running():
            self._loop.call_soon_threadsafe(self._send_all, text)

    def _send_all(self, text: str):
        for ws in list(self.clients):
            if ws in self._busy:  # slow client: skip this frame instead of queueing and falling behind
                continue
            self._busy.add(ws)
            self._loop.create_task(self._send(ws, text))

    async def _send(self, ws, text):
        try:
            await ws.send(text)
        except Exception:
            self.clients.discard(ws)
        finally:
            self._busy.discard(ws)


class _HTTPServer(http.server.ThreadingHTTPServer):
    # The page asks for about ten files at once. Python's default queue of 5 waiting connections overflows when the process is busy
    # (point-cloud work holds the interpreter), and the browser then sees "Failed to fetch" for some models.
    request_queue_size = 64


class _HTTPServer6(_HTTPServer):
    address_family = socket.AF_INET6


class _UIHandler(http.server.SimpleHTTPRequestHandler):
    """Serves only the visualiser's own files: no directory listings, nothing from bridge/ or anywhere else."""
    timeout = 10

    def send_head(self):
        path = urllib.parse.unquote(self.path.split("?", 1)[0].split("#", 1)[0])
        allowed = path in UI_FILES or (path.startswith(UI_DIRS) and ".." not in path and "\\" not in path)
        if not allowed or (path != "/" and os.path.isdir(self.translate_path(path))):
            self.send_error(404)
            return None
        return super().send_head()

    def list_directory(self, path):
        self.send_error(404)
        return None

    def log_message(self, *a):
        pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()
