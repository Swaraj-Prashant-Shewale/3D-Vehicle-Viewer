"""WebSocket broadcaster (and optional static file server for the UI), independent of ROS.

    server = FeedServer(port=8765, ui_dir='..', ui_port=8000); server.start()
    server.broadcast(json_text)        # safe to call from any thread

The page is then at http://<host>:8000/?ws=auto  (`auto` = ws://<same host>:8765; add &wsport=N for another port).
Written to work with websockets 9 through 15 (the handler takes *args; Ubuntu 22.04's apt package is v9).

Exposure: there is no authentication. Anyone who can reach the ports can watch the feed (read-only: client input is
ignored) and load the UI files. Only the UI files are served (index.html, app.js, sim.js, sanitize.js, vendor/, models/), never the
bridge sources or parameter files. Bind to 127.0.0.1 if the vehicle network is not trusted.
"""
from __future__ import annotations

import asyncio
import errno
import functools
import http.server
import os
import socket
import threading
import time
import urllib.parse

UI_FILES = {"/", "/index.html", "/app.js", "/sim.js", "/sanitize.js"}
UI_DIRS = ("/vendor/", "/models/")


class FeedServer:
    def __init__(self, host="0.0.0.0", port=8765, ui_dir=None, ui_port=0, log=print, max_clients=8):
        self.host, self.port, self.ui_dir, self.ui_port, self.log = host, port, ui_dir, ui_port, log
        self.max_clients = max_clients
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
