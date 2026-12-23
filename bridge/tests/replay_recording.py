"""Replay a RECORDED LiDAR (+ odometry) run through the real Bridge node class with NO ROS, and serve the viewer.

    python bridge/tests/replay_recording.py <export folder> [--start S] [--seconds N] [--loop] [--speed X]
    then open http://127.0.0.1:28000/?ws=ws://127.0.0.1:28765      (printed when it starts)

<export folder> is a folder with `lidar/chunk_*.npz` (per scan: stamp, count, xyz, intensity, dt), and optionally `odom.npz`
(stamp, position, quat_xyzw) and `tf_static.json`, as written by the exporter of the "Virtual map maker" project. The
recording is only READ. Nothing is copied, uploaded or changed.

What it does: scans are played at their recorded pace (--speed 2 = twice as fast) as Livox PointCloud2 messages into the
bridge's LiDAR callback, odometry (if present) into its odometry callback, and the bridge runs its normal 10 Hz tick, so
the viewer sees exactly what it would see on the vehicle: the LiDAR object detector, the tracker, ego speed from odometry,
the point cloud. Camera labels are not used (no picture is fed to the bridge). With --video the pictures are only SHOWN, next to the 3D view.

The LiDAR mount is taken from tf_static.json (the transform base_link -> livox_frame), unless --mount is given as six numbers
"x,y,z,roll,pitch,yaw" (metres, degrees). The odometry in such a recording is the *base_link* pose; the bridge expects the pose of
the LiDAR frame, so the pose is moved by the mount first (the same thing a LiDAR odometry would give).
The own-vehicle size (--ego-length, --ego-width) is a guess unless you pass the real one: the bridge uses it to cut the vehicle's
own body out of the cloud and the viewer draws the car with it.
"""
import argparse
import glob
import json
import math
import os
import sys
import time
from types import SimpleNamespace as NS

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
import ros_stubs  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
ap.add_argument("export", help="export folder (has lidar/chunk_*.npz)")
ap.add_argument("--start", type=float, default=0.0, help="seconds from the first scan to start at (default 0)")
ap.add_argument("--seconds", type=float, default=0.0, help="play this many seconds of recording (default 0 = to the end)")
ap.add_argument("--loop", action="store_true", help="start again from --start when the recording ends")
ap.add_argument("--speed", type=float, default=1.0, help="playback speed, 1 = real time (the ego speed shown is scaled the same way)")
ap.add_argument("--merge", type=int, default=2, help="join this many consecutive scans into one message (default 2: the recording has 50 ms scans, "
                "the Livox driver normally sends 100 ms frames at 10 Hz, and one 50 ms scan is too sparse for the ground check)")
ap.add_argument("--mount", default=None, help='LiDAR mount "x,y,z,roll,pitch,yaw" (m, deg); default: from tf_static.json')
ap.add_argument("--ego-length", type=float, default=2.2)
ap.add_argument("--ego-width", type=float, default=1.3)
ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                help="any bridge setting, e.g. --set lidar_objects.max_range=20 (value read as JSON, else as text); may be repeated")
ap.add_argument("--ground", action="store_true", help="shorthand for --set ground.enabled=true: also send the experimental ground layer "
                "(paved vs grass from the recording's intensity); its rate is --set ground.rate_hz=N")
ap.add_argument("--no-odom", action="store_true", help="ignore odom.npz (ego speed then reads 0)")
ap.add_argument("--run-seconds", type=float, default=0.0, help="stop after this many wall-clock seconds (default 0 = until Ctrl-C)")
ap.add_argument("--video", nargs="?", const="left", choices=("left", "right"), default=None,
                help="also serve the recording's own camera pictures (zed_left or zed_right) for the viewer's side-by-side video panel; the "
                     "printed UI address then carries &video=... (default camera when given without a value: left)")
ap.add_argument("--video-port", type=int, default=28001)
ap.add_argument("--video-lag", type=float, default=-0.04,
                help="seconds the picture is taken from BEFORE the replayed moment (negative = after it), so that it matches what the 3D view is drawing "
                     "then (the bridge and the viewer's smoothing delay the 3D view a little; the picture is drawn as soon as it arrives). Measured on the "
                     "September recordings: -0.04 at --speed 1 (multiply by --speed for other speeds). Tune it in the page with , and . (default -0.04)")
ap.add_argument("--video-offset", type=float, default=0.0,
                help="the camera clock's error in seconds: a picture stamped t shows the moment t + offset (default 0)")
ap.add_argument("--ws-port", type=int, default=28765)
ap.add_argument("--ui-port", type=int, default=28000)
args = ap.parse_args()
if not (math.isfinite(args.speed) and 0.05 <= args.speed <= 20):
    ap.error("--speed must be a number from 0.05 to 20")
if not 1 <= args.merge <= 10:
    ap.error("--merge must be from 1 to 10")
if not (math.isfinite(args.start) and args.start >= 0 and math.isfinite(args.seconds) and args.seconds >= 0):
    ap.error("--start and --seconds must be 0 or more")

root = os.path.abspath(args.export)
chunks = sorted(glob.glob(os.path.join(root, "lidar", "chunk_*.npz")))
if not chunks:
    sys.exit(f"no lidar/chunk_*.npz in {root}")


# ------------------------------------------------------------------------------------------------ mount from the recording
def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1) * 2
        return np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(R[i, i] - R[j, j] - R[k, k] + 1) * 2
    q = np.zeros(4)
    q[i] = s / 4
    q[3] = (R[k, j] - R[j, k]) / s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    return q


def euler_deg(R):  # same convention as the bridge's Mount (R = Rz(yaw) Ry(pitch) Rx(roll))
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    if abs(R[2, 0]) < 0.999999:
        return [math.degrees(math.atan2(R[2, 1], R[2, 2])), math.degrees(pitch), math.degrees(math.atan2(R[1, 0], R[0, 0]))]
    return [math.degrees(math.atan2(-R[1, 2], R[1, 1])), math.degrees(pitch), 0.0]


if args.mount:
    try:
        mount_list = [float(v) for v in args.mount.split(",")]
        assert len(mount_list) == 6 and all(math.isfinite(v) for v in mount_list)
    except Exception:
        sys.exit('--mount needs six numbers: "x,y,z,roll,pitch,yaw" (metres, degrees)')
    mount_src = "--mount"
else:
    tf = os.path.join(root, "tf_static.json")
    mount_list = None
    if os.path.isfile(tf):
        for e in json.load(open(tf, encoding="utf-8")):
            if e.get("child") == "livox_frame":
                Rm = quat_to_R(*e["rotation_xyzw"])
                mount_list = [float(v) for v in e["translation"]] + [round(a, 3) for a in euler_deg(Rm)]
                mount_src = f"tf_static.json ({e['parent']} -> livox_frame)"
    if mount_list is None:
        sys.exit("no livox_frame transform in tf_static.json: pass --mount x,y,z,roll,pitch,yaw")

ros_stubs.install()
ros_stubs.FakeNode.overrides = {
    "ws_host": "127.0.0.1", "ws_port": args.ws_port, "ui_port": args.ui_port, "lidar.mount": mount_list,
    "lidar.ground_check_period": 15.0, "ego.length": args.ego_length, "ego.width": args.ego_width,
}
if args.ground:
    ros_stubs.FakeNode.overrides["ground.enabled"] = True
for item in args.set:
    name, sep, raw = item.partition("=")
    if not sep or not name:
        sys.exit(f"--set needs NAME=VALUE, got {item!r}")
    try:
        ros_stubs.FakeNode.overrides[name] = json.loads(raw)
    except ValueError:
        ros_stubs.FakeNode.overrides[name] = raw
have_odom = os.path.isfile(os.path.join(root, "odom.npz")) and not args.no_odom
if have_odom:
    ros_stubs.FakeNode.overrides.update({"ego.odom_source": "topic", "ego.odom_topic": "/Odometry", "ego.odom_frame": "lidar"})
else:
    ros_stubs.FakeNode.overrides["ego.fixed_speed"] = 0.0
import ros2_bridge  # noqa: E402
from test_core import CloudTests  # noqa: E402

node = ros2_bridge.Bridge()
cb = {t: c for _, t, c, _ in node.subs}
tick = [c for p, c in node.timers if abs(p - 1 / node.rate) < 1e-9][0]
status = [c for p, c in node.timers if p == 5.0][0]
M = node.lidar_mount  # the bridge's own reading of the mount: odometry is moved with this one
if mount_src != "--mount":  # the euler round trip must give back the transform that was recorded
    assert np.allclose(M.R, Rm, atol=1e-6), "mount conversion does not reproduce the recorded rotation"


# ------------------------------------------------------------------------------------------------ the recording
scan_t0 = []   # per chunk: first stamp, last stamp
for f in chunks:
    st = np.load(f)["stamp"]
    scan_t0.append((float(st[0]), float(st[-1])))
rec_start, rec_end = scan_t0[0][0], scan_t0[-1][1]
play_from = rec_start + args.start
play_to = rec_end if args.seconds == 0 else min(rec_end, play_from + args.seconds)
if play_from >= rec_end:
    sys.exit(f"--start {args.start} is after the end of the recording ({rec_end - rec_start:.1f} s)")

odom_events = []
if have_odom:
    o = np.load(os.path.join(root, "odom.npz"))
    for ts, p, q in zip(o["stamp"], o["position"], o["quat_xyzw"]):
        Rb = quat_to_R(*q)
        pl = p + Rb @ M.t                 # LiDAR frame origin in the odometry frame
        ql = R_to_quat(Rb @ M.R)          # LiDAR frame orientation in the odometry frame
        odom_events.append((float(ts), pl, ql))
    odom_events = [e for e in odom_events if play_from <= e[0] <= play_to]


def stamp_msg(t):
    return NS(sec=int(t), nanosec=int((t % 1) * 1e9))


def lidar_msg(xyz, intensity, dt, now):
    a = np.zeros(len(xyz), CloudTests.LIVOX)
    a["x"], a["y"], a["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    a["intensity"] = intensity
    a["tag"] = 1
    a["timestamp"] = now * 1e9 + dt.astype(np.float64) * 1e9
    names = (("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7), ("timestamp", 18, 8))
    fields = [NS(name=n, offset=o_, datatype=d, count=1) for n, o_, d in names]
    return NS(header=NS(stamp=stamp_msg(now)), data=a.tobytes(), fields=fields, point_step=26, width=len(a), height=1, is_bigendian=False)


def raw_scans(t_from, t_to):
    """Yield (recorded stamp, xyz float32, intensity, dt) for every scan in [t_from, t_to], loading one chunk at a time."""
    for i, f in enumerate(chunks):
        if scan_t0[i][1] < t_from or scan_t0[i][0] > t_to:
            continue
        z = np.load(f)
        stamp, count = z["stamp"], z["count"]
        off = np.r_[0, np.cumsum(count)]
        xyz_all, it_all, dt_all = z["xyz"], z["intensity"], z["dt"]
        for k in range(len(stamp)):
            if t_from <= stamp[k] <= t_to:
                s = slice(off[k], off[k + 1])
                yield float(stamp[k]), xyz_all[s].astype(np.float32), it_all[s].astype(np.float32), dt_all[s].astype(np.float32)


def scans(t_from, t_to):
    """raw_scans, with --merge consecutive scans joined into one message (point times shifted to stay in order)."""
    group = []
    for st, xyz, it, dt in raw_scans(t_from, t_to):
        group.append((st, xyz, it, dt))
        if len(group) == args.merge:
            yield group[0][0], np.vstack([g[1] for g in group]), np.concatenate([g[2] for g in group]), \
                np.concatenate([g[3] + (g[0] - group[0][0]) for g in group]).astype(np.float32)
            group = []


def events():
    """Scans and odometry samples merged in recorded time order: ('lidar', stamp, payload) / ('odom', stamp, payload)."""
    oi = 0
    for st, xyz, it, dt in scans(play_from, play_to):
        while oi < len(odom_events) and odom_events[oi][0] <= st:
            yield "odom", odom_events[oi][0], odom_events[oi]
            oi += 1
        yield "lidar", st, (xyz, it, dt)
    while oi < len(odom_events):
        yield "odom", odom_events[oi][0], odom_events[oi]
        oi += 1


if node.ground_on:  # the layer needs the recording's real reflectivity (0..255) in the cloud's 'intensity' field, which lidar_msg() below passes on
    _it = np.load(chunks[0])["intensity"]
    _it = _it[np.isfinite(_it)]
    print(f"ground layer ON: intensity of the first chunk min {float(_it.min()) if len(_it) else float('nan'):.0f}, median {float(np.median(_it)) if len(_it) else float('nan'):.0f}, "
          f"max {float(_it.max()) if len(_it) else float('nan'):.0f} (the layer expects Livox reflectivity 0..255; all 0 = no layer)", flush=True)
print(f"replaying {root}\n  recording {rec_end - rec_start:.1f} s, {len(chunks)} chunk(s); playing {play_from - rec_start:.1f} s to {play_to - rec_start:.1f} s "
      f"at x{args.speed:g}{' (looping)' if args.loop else ''}\n  lidar.mount {node.lidar_mount.to_list()} from {mount_src}; "
      f"odometry: {'recorded /odom, moved to the LiDAR frame (' + str(len(odom_events)) + ' samples)' if have_odom else 'none (ego speed 0)'}\n"
      f"  UI http://127.0.0.1:{args.ui_port}/?ws=ws://127.0.0.1:{args.ws_port}   (Ctrl-C to stop)", flush=True)

video = None
if args.video:
    from replay_video import ReplayVideo
    try:
        video = ReplayVideo(root, args.video, lag=args.video_lag, offset=args.video_offset)
        video.now = play_from
        video.start(args.video_port)
    except (OSError, ValueError) as e:
        if video is not None:
            video.stop()    # the clock's shared memory must not be left behind
        sys.exit(f"--video: {e}")
    print(f"  video: zed_{args.video} pictures at http://127.0.0.1:{args.video_port}/current.jpg (this machine only; "
          f"in its own process; {float(video.stamp[0]) - rec_start:.1f} s to {float(video.stamp[-1]) - rec_start:.1f} s of the recording have pictures)\n"
          f"  UI with the video panel: http://127.0.0.1:{args.ui_port}/?ws=ws://127.0.0.1:{args.ws_port}&video=http://127.0.0.1:{args.video_port}/current.jpg", flush=True)

wall0 = time.monotonic()
last_tick = last_status = 0.0
n_scans = n_pts = n_skipped = 0
last_st = None


def pump(now_wall):
    """Run the bridge's tick and status timers when due."""
    global last_tick, last_status
    if now_wall - last_tick >= 1 / node.rate:
        last_tick = now_wall
        tick()
    if now_wall - last_status >= 5:
        last_status = now_wall
        status()
        for lvl, m in node.get_logger().lines:
            print(f"[{lvl}] {m}", flush=True)
        node.get_logger().lines.clear()


try:
    done = False
    while not done:
        pass_start, pass_epoch = time.monotonic(), time.time()
        if video is not None:
            video.set_clock(play_from, args.speed)   # the picture follows the schedule continuously, not only when a scan is fed
        for kind, st, payload in events():
            last_st = st
            due = pass_start + (st - play_from) / args.speed
            while True:  # wait for the recorded time, keeping the bridge's timers running meanwhile
                now_wall = time.monotonic()
                pump(now_wall - wall0)
                if now_wall >= due:
                    break
                time.sleep(min(0.004, max(0.0, due - now_wall)))
            wall = time.time()
            if kind == "lidar":
                if time.monotonic() - due > 0.25:   # the machine cannot keep up: skip scans instead of playing a burst of old ones
                    n_skipped += 1
                    continue
                xyz, it, dt = payload
                cb["/livox/lidar"](lidar_msg(xyz, it, dt, wall))
                n_scans += 1
                n_pts += len(xyz)
            else:
                _, pl, ql = payload
                # odometry keeps its recorded spacing even if it is delivered late (a burst would otherwise look like a duplicate)
                stamp = pass_epoch + (st - play_from) / args.speed
                cb["/Odometry"](NS(header=NS(stamp=stamp_msg(stamp)), pose=NS(pose=NS(
                    position=NS(x=float(pl[0]), y=float(pl[1]), z=float(pl[2])),
                    orientation=NS(x=float(ql[0]), y=float(ql[1]), z=float(ql[2]), w=float(ql[3]))))))
            if args.run_seconds and time.monotonic() - wall0 >= args.run_seconds:
                done = True
                break
        if not args.loop:
            break
    if video is not None and not args.loop and last_st is not None:
        video.set_clock(last_st, 0.0)    # the replay has ended: the picture stays where the 3D view stopped (speed 0 = a fixed moment)
    print(f"end of the recording: {n_scans} scans, {n_pts} points played, {n_skipped} skipped because the machine was too slow", flush=True)
    if node.ground_on:
        print(f"ground layer: {node.ground_seq} grids sent, average cost {node.ground_ms:.1f} ms per cloud frame on this machine", flush=True)
    while not done and not args.loop:  # stay up so the last picture can be looked at (until Ctrl-C or --run-seconds)
        pump(time.monotonic() - wall0)
        if args.run_seconds and time.monotonic() - wall0 >= args.run_seconds:
            break
        time.sleep(0.02)
except KeyboardInterrupt:
    pass
finally:
    if video is not None:
        video.stop()
    node.server.stop()
    if getattr(node, "worker", None) is not None:
        node.worker.stop()
