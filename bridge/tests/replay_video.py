"""Camera pictures for replay_recording.py: serves the recording's own video frame that belongs to the moment being replayed.

    video = ReplayVideo(export_folder, "left", lag=-0.04, offset=0.0)  # needs <export>/zed_left/index.npz (stamp, filename) and the .jpg files
    video.start(port=28001)                         # http://127.0.0.1:28001/current.jpg, served by a separate process
    video.set_clock(recorded_time, speed)           # the replay loop says where in the recording it is; the clock then runs on by itself at `speed`
    video.now = recorded_stamp                      # (or: a fixed moment, which the tests use)

The recording is only READ; nothing is copied or sent anywhere. The server listens on 127.0.0.1 only (the pictures may show people),
serves one URL (/current.jpg) and never a path taken from the request. GET /current.jpg gives the picture nearest to the picture
moment  m = now - lag  (the picture whose STAMP is m - offset, because a picture stamped t_s shows the moment t_s + offset). Inside the time the camera was
running the nearest picture is always served, however far away (the recordings hold only a few pictures a second, and a gap used to show as black);
204 No Content only when m is more than max_gap seconds before the first picture or after the last one.
  now     the recorded time the replay has reached. With set_clock() it is read when the page asks, and runs on at the replay's speed between the
          scans (the picture then does not wait for the next 10 Hz scan); with `now = t` it is a fixed moment
  lag     seconds the 3D view is BEHIND `now` by the time its objects are drawn, minus the time the picture itself takes to reach the screen: the picture
          is drawn as soon as it arrives. Measured on the September recordings: about -0.04 s (the 3D boxes are drawn a few tens of ms late, the picture
          is on screen ~50 ms after it was chosen, which cancel; negative = the picture comes from slightly AFTER `now`, which is fine for a recording).
          The page can override it per request (?lag=seconds, limited to -2..3; its , and . keys do that in 20 ms steps)
  offset  the camera clock's own error: seconds to ADD to a picture's stamp to get the moment it really shows (measured per recording)
"""
from __future__ import annotations

import http.server
import os
import struct
import subprocess
import sys
import threading
import time
from multiprocessing import shared_memory

import numpy as np


class ReplayVideo:
    def __init__(self, export: str, side: str = "left", max_gap: float = 0.5, lag: float = -0.04, offset: float = 0.0, shm_name: str | None = None):
        if side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        self.export = os.path.abspath(export)
        self.dir = os.path.join(self.export, "zed_" + side)
        idx = os.path.join(self.dir, "index.npz")
        if not os.path.isfile(idx):
            raise FileNotFoundError(f"no {idx}: the export has no {side} camera pictures")
        d = np.load(idx)
        order = np.argsort(d["stamp"])
        self.stamp = np.asarray(d["stamp"], dtype=np.float64)[order]
        self.names = [str(n) for n in np.asarray(d["filename"])[order]]
        if any(os.sep in n or "/" in n or ".." in n for n in self.names):
            raise ValueError("index.npz holds a file name with a path in it")
        self.max_gap = max_gap
        self.lag, self.offset = float(lag), float(offset)
        # the replayed time lives in shared memory (4 numbers) so that the server can run in its own process: the replay's main loop (numpy and
        # python work on every scan) holds the interpreter for long stretches, and a server thread in the same process then answers late or not at all.
        # [fixed moment, recorded time at the anchor, perf_counter at the anchor, speed]; speed 0 = the fixed moment
        self._shm = shared_memory.SharedMemory(name=shm_name, create=shm_name is None, size=32)
        self._owner = shm_name is None
        if self._owner:
            self.now = float("nan")
        self.side = side
        self.server = None
        self.proc = None
        self.port = None
        self.served = 0

    @property
    def now(self) -> float:
        fixed, t0, wall0, speed = struct.unpack("4d", bytes(self._shm.buf[:32]))
        if speed > 0 and np.isfinite(t0):
            return t0 + (time.perf_counter() - wall0) * speed    # perf_counter is one clock for every process on this machine
        return fixed

    @now.setter
    def now(self, t: float):
        self._shm.buf[:32] = struct.pack("4d", float(t), float("nan"), 0.0, 0.0)

    def set_clock(self, recorded_time: float, speed: float = 1.0):
        """The replay is at `recorded_time` right now and plays at `speed` (recorded seconds per second): `now` keeps running between calls."""
        self._shm.buf[:32] = struct.pack("4d", float(recorded_time), float(recorded_time), time.perf_counter(), float(speed))

    def frame_for(self, t: float, lag: float | None = None):
        """(file path, seconds between the picture and the picture time) of the nearest picture, or None when the moment is more than max_gap
        before the first picture or after the last one (inside that span the nearest picture is always given).
        t is the replayed time; the wanted moment is t - lag, and the picture with the stamp (moment - offset) is the one chosen (lag defaults to self.lag)."""
        t = t - (self.lag if lag is None else lag) - self.offset   # the picture STAMPED t_s shows the moment t_s + offset, so ask for the stamp t_pic - offset
        if not np.isfinite(t) or not len(self.stamp):
            return None
        i = int(np.clip(np.searchsorted(self.stamp, t), 1, len(self.stamp) - 1)) if len(self.stamp) > 1 else 0
        if len(self.stamp) > 1 and abs(self.stamp[i - 1] - t) <= abs(self.stamp[i] - t):
            i -= 1
        gap = abs(float(self.stamp[i]) - t)
        if t < self.stamp[0] - self.max_gap or t > self.stamp[-1] + self.max_gap:
            return None
        return os.path.join(self.dir, self.names[i]), gap

    def start(self, port: int = 28001, separate_process: bool = True):
        """Serve on 127.0.0.1:port (0 = any free port; the bound port is in self.port). By default in a child process (see __init__): it is
        started as `python replay_video.py --serve ...` (not with multiprocessing, which would run the calling script again on Windows), ends
        when this process ends (its stdin closes), and reports its port on the first line of its output."""
        if not separate_process:
            return self._serve(port)
        self.proc = subprocess.Popen([sys.executable, "-B", os.path.abspath(__file__), "--serve", self.export, self.side, repr(self.max_gap),
                                      repr(self.lag), repr(self.offset), self._shm.name, str(port)],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        line = self.proc.stdout.readline().strip()
        if not line.startswith("port "):
            err = self.proc.stderr.read()
            self.stop()
            raise FileNotFoundError(err.strip().splitlines()[-1] if err.strip() else "the video server did not start")
        self.port = int(line.split()[1])

    def _serve(self, port: int):
        video = self

        class Handler(http.server.BaseHTTPRequestHandler):
            timeout = 10

            def do_GET(self):
                path, _, query = self.path.partition("?")
                if path != "/current.jpg":
                    self.send_error(404)
                    return
                lag = None
                for kv in query.split("&"):
                    if kv.startswith("lag="):
                        try:
                            v = float(kv[4:])
                            lag = v if -2.0 <= v <= 3.0 else None   # NaN fails the comparison too
                        except ValueError:
                            pass
                hit = video.frame_for(video.now, lag)
                data = None
                if hit:
                    try:
                        with open(hit[0], "rb") as f:
                            data = f.read()
                    except OSError:
                        data = None
                if data is None:
                    self.send_response(204)
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    return
                video.served += 1
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, *a):
                pass

        class Server(http.server.ThreadingHTTPServer):
            request_queue_size = 16
            daemon_threads = True
            allow_reuse_address = os.name != "nt"   # on Windows SO_REUSEADDR lets a second server bind a port that is already taken, silently

        self.server = Server(("127.0.0.1", port), Handler)
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, name="replay-video", daemon=True).start()

    def stop(self):
        if self.proc is not None:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
            for f in (self.proc.stdout, self.proc.stderr):
                f.close()
            self.proc = None
        if self.server:
            self.server.shutdown()
            self.server.server_close()
            self.server = None
        if self._shm is not None:
            self._shm.close()
            if self._owner:
                self._shm.unlink()
            self._shm = None


def _main():
    if len(sys.argv) != 9 or sys.argv[1] != "--serve":
        sys.exit("this module is used by replay_recording.py")
    _, _, export, side, max_gap, lag, offset, shm, port = sys.argv
    try:
        v = ReplayVideo(export, side, float(max_gap), float(lag), float(offset), shm)
        v._serve(int(port))
    except Exception as e:  # noqa: BLE001 - the parent shows the message
        print(f"{type(e).__name__}: {e}", file=sys.stderr, flush=True)
        sys.exit(1)
    print(f"port {v.port}", flush=True)
    sys.stdin.read()    # blocks until the replay closes our stdin (or ends)
    v._shm.close()


if __name__ == "__main__":
    _main()
