"""Dry run of the whole bridge with NO ROS and NO hardware: the real Bridge node class is fed synthetic Livox / ZED /
odometry messages in real time (via the stub ROS modules), and serves the UI + WebSocket exactly like the real thing.

    python bridge/tests/demo_fake_sensors.py            # then open http://127.0.0.1:28000/?ws=ws://127.0.0.1:28765
Options: --seconds N (default: run until Ctrl-C), --ws-port, --ui-port
By default it plays the real setup (ONE Livox MID-360, no usable camera): objects come from the LiDAR detector and the
ego speed is fixed at 10 m/s.
--with-camera  turns the camera labels on. Fake ZED X One pictures (bgra8, up to 30 fps if the machine keeps up; the node takes at most
               10 a second and about 8 to 9 get through) and camera_info go through the real image path, and a stand-in for
               the YOLOX detector reports what a good 2D detector would see in the fake world: cars, the truck, the bus, the
               pedestrian and the cyclist (as a bicycle and a person); 8% of detections are missed and boxes are jittered. No model
               or onnxruntime is needed.
               Two hedges beside the road are in the LiDAR cloud but are never detected. With --unconfirmed unknown (this
               demo's default; the real default is keep) a hedge turns into a grey 'unknown' box about 15 m ahead and stays
               grey until the LiDAR loses it (1 to 6 s); it did so on 12 of 14 passes in one 100 s run, the two others being
               beside the overtaking truck (which comes round every 37.5 s). With drop it disappears about 15 m before it
               reaches the car; with keep it stays a LiDAR class. At 10 m/s a hedge is clear of the picture's edge and big
               enough for the detector for only about a second, so the demo runs the labels at 10 fps with miss_limit 4 (the
               real defaults are 5 fps and 8).
               --yaw-error DEG points the fake camera that many degrees away from labels.mount (positive = further left). The
               log shows the "camera mount check" line once at least 4 objects have each been seen in 5 or more pictures (15 to 35 s
               in test runs), then at most once a minute while the correction is over 1 degree. It has the right sign; the size varies
               by up to a degree between runs. Single runs: 3 degrees gave 1.6 then 1.9, 5 degrees gave 1.4 then 3.2, -3 gave -2.3
               then -4.1, -5 gave -1.4 then -3.4. Boxes more than 6 m long or wide are not used for it, and each object counts once.
               Known miss: the cyclist is not relabelled. The LiDAR detector gives its thin shape a car-sized box about 2 m to
               the side, which does not line up with the camera's rectangle.
               --yaw-error and --unconfirmed are refused without --with-camera.
--with-zed     instead feeds two stereo ZED object-detection topics and an odometry topic (the old camera path).
"""
import argparse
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

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=0)
ap.add_argument("--ws-port", type=int, default=28765)
ap.add_argument("--ui-port", type=int, default=28000)
ap.add_argument("--with-zed", action="store_true")
ap.add_argument("--with-camera", action="store_true")
ap.add_argument("--yaw-error", type=float, default=None, help="with --with-camera: true camera yaw minus labels.mount yaw, degrees (default 0)")
ap.add_argument("--unconfirmed", choices=("keep", "unknown", "drop"), default=None, help="with --with-camera: labels.unconfirmed (default unknown)")
args = ap.parse_args()
if args.with_zed and args.with_camera:
    ap.error("--with-zed and --with-camera are different setups: pick one")
if not args.with_camera and (args.yaw_error is not None or args.unconfirmed is not None):
    ap.error("--yaw-error and --unconfirmed only apply with --with-camera")
args.yaw_error = 0.0 if args.yaw_error is None else args.yaw_error
if not math.isfinite(args.yaw_error):
    ap.error("--yaw-error must be a finite number of degrees")
args.unconfirmed = args.unconfirmed or "unknown"

ros_stubs.install()
ros_stubs.FakeNode.overrides = {
    "ws_host": "127.0.0.1", "ws_port": args.ws_port, "ui_port": args.ui_port,
    "lidar.mount": [-0.20, 0.0, 0.60, 0.0, 0.0, 0.0], "lidar.ground_check_period": 15.0, "ego.fixed_speed": 10.0,
}
if args.with_zed:
    ros_stubs.FakeNode.overrides.update({
        "zed.objects_enabled": True, "cameras": ["left", "right"], "ego.odom_source": "topic",
        "ego.odom_topic": "/zed/zed_node/odom", "ego.odom_frame": "camera", "ego.odom_camera": "left", "ego.fixed_speed": -1.0,
        "camera.left.mount": [0.0, 0.15, 0.60, 0.0, 0.0, 8.0], "camera.right.mount": [0.0, -0.15, 0.60, 0.0, 0.0, -8.0],
        "lidar_objects.enabled": False})
CAM_W, CAM_H, CAM_FX, CAM_FPS, CAM_LATENCY = 960, 600, 480.0, 30.0, 0.06  # the ZED wrapper's default picture size; 30 fps like the camera
CAM_MOUNT = [0.0, 0.0, 0.60, 0.0, 0.0, 0.0]  # what labels.mount says
if args.with_camera:
    import tempfile
    from unittest import mock
    _model_dir = tempfile.TemporaryDirectory()
    _model_file = os.path.join(_model_dir.name, "stand_in.onnx")
    with open(_model_file, "wb") as fh:
        fh.write(b"not a model: the detector below stands in for YOLOX")
    ros_stubs.FakeNode.overrides.update({
        "labels.enabled": True, "labels.model": _model_file, "labels.mount": CAM_MOUNT, "labels.max_fps": 10.0,
        "labels.unconfirmed": args.unconfirmed, "labels.miss_limit": 4})
import ros2_bridge  # noqa: E402
from test_core import CloudTests, box_corners, zed_obj  # noqa: E402
from test_node import livox_msg, odom  # noqa: E402

if args.with_camera:
    from camera_fusion import Det2D
    from camera_geometry import CameraModel, Intrinsics, box_corners as geo_box, overlap_frac
    _K = Intrinsics(CAM_FX, CAM_FX, CAM_W / 2, CAM_H / 2, CAM_W, CAM_H)
    _true_mount = ros2_bridge.core.Mount.from_list([CAM_MOUNT[0], CAM_MOUNT[1], CAM_MOUNT[2], CAM_MOUNT[3], CAM_MOUNT[4], CAM_MOUNT[5] + args.yaw_error])
    cam_world = CameraModel(_K, _true_mount)  # where the fake camera really is (differs from labels.mount by --yaw-error)
    cam_times: dict[int, float] = {}  # picture number -> the world time it shows; the detector reads the number from pixel 0
    cam_rng = np.random.default_rng(11)
    COCO_OF = {"CAR": "car", "TRUCK": "truck", "BUS": "bus"}

    class StandInDetector:
        """What a good 2D detector would report for the fake world. Built by the node exactly where YoloxOnnx would be."""
        size = 416
        providers = ["stand-in (no network)"]

        def __init__(self, *a, **k):
            pass

        def detect(self, img):
            time.sleep(0.03)  # inference time
            t = cam_times.get(int(img[0, 0, 0]) | int(img[0, 0, 1]) << 8)
            if t is None:
                return []
            seen = []  # (depth, projection, label, sub)
            for lab, sub, zid, (l, w, h), x, y, yaw in state(t):
                if lab == "Wall":
                    continue  # nothing a COCO detector reports
                pr = cam_world.project_box(geo_box(x, y, yaw, l, w, h))
                if pr is not None and pr.visible > 0.5:
                    seen.append((pr.depth, pr, lab, sub))
            dets = []
            for depth, pr, lab, sub in seen:
                if any(overlap_frac(pr.box, o.box) > 0.6 for d, o, _, _ in seen if d < depth - 0.5):
                    continue  # hidden behind something nearer
                x1, y1, x2, y2 = pr.box
                jit = lambda v, size: v + cam_rng.normal(0, 0.02 * size)
                x1, x2, y1, y2 = jit(x1, x2 - x1), jit(x2, x2 - x1), jit(y1, y2 - y1), jit(y2, y2 - y1)
                x1, x2, y1, y2 = max(0.0, x1), min(CAM_W - 1.0, x2), max(0.0, y1), min(CAM_H - 1.0, y2)  # YoloxOnnx clips to the picture too
                if sub == "BICYCLE":  # two detections: the bike (lower part) and its rider (upper part)
                    ym = y1 + 0.35 * (y2 - y1)
                    parts = [("bicycle", (x1, ym, x2, y2)), ("person", (x1 + 0.2 * (x2 - x1), y1, x2 - 0.2 * (x2 - x1), y1 + 0.75 * (y2 - y1)))]
                else:
                    parts = [("person" if lab == "Person" else COCO_OF[sub], (x1, y1, x2, y2))]
                for name, box in parts:
                    if cam_rng.random() > 0.08:
                        dets.append(Det2D(name, float(cam_rng.uniform(0.55, 0.95)), box))
            return dets

    _patches = [mock.patch("importlib.util.find_spec", return_value=object()),
                mock.patch.object(ros2_bridge.camera_detector, "YoloxOnnx", StandInDetector)]
    for _p in _patches:
        _p.start()

node = ros2_bridge.Bridge()
cb = {t: c for _, t, c, _ in node.subs}
tick = [c for p, c in node.timers if abs(p - 1 / node.rate) < 1e-9][0]
status = [c for p, c in node.timers if p == 5.0][0]
rng = np.random.default_rng(4)

EGO_V = 10.0
# (label, sublabel, zed id, dims l,w,h, start x, y, abs vx, abs vy)   in the ego frame at t = 0
WORLD = [
    ("Vehicle", "CAR", 1, (4.6, 1.9, 1.5), 26.0, 0.0, 9.6, 0.0),     # lead car, slightly slower than us
    ("Vehicle", "TRUCK", 2, (8.5, 2.5, 3.3), -14.0, 3.6, 14.0, 0.0),  # overtaking on the left
    ("Vehicle", "CAR", 3, (4.6, 1.9, 1.5), 45.0, -3.6, 9.0, 0.0),
    ("Vehicle", "CAR", 4, (4.7, 1.9, 1.5), 60.0, 3.6, -9.0, 0.0),     # oncoming
    ("Person", "", 5, (0.6, 0.6, 1.75), 18.0, -6.5, 0.0, 1.3),       # walking onto the road
    ("Vehicle", "BICYCLE", 6, (1.8, 0.6, 1.7), 12.0, -4.6, 4.0, 0.0),
    ("Vehicle", "BUS", 7, (11.5, 2.55, 3.3), 80.0, -3.6, 8.0, 0.0),
]
if args.with_camera:
    # the cyclist gets a bike lane of its own: at -4.6 it rides inside the right-hand car's lane, and even at -5.6 the LiDAR
    # clusters it with the car it passes (one box, labelled car: the camera cannot split what the LiDAR joined)
    WORLD = [(*w[:5], -6.3, *w[6:]) if w[1] == "BICYCLE" else w for w in WORLD]
    # hedges beside the road: the LiDAR makes boxes of them, a COCO detector never reports them. Near the lane and 2 m tall, so
    # that the whole thing is in the picture and big enough for the detector for a second or so while it is passed
    WORLD += [("Wall", "", 8, (7.0, 0.5, 2.0), 34.0, 5.4, 0.0, 0.0), ("Wall", "", 9, (7.0, 0.5, 2.0), 100.0, 5.4, 0.0, 0.0)]


def state(t):
    """(label, sublabel, zed id, dims, x, y, yaw) per object; traffic wraps around so the scene never empties, and the
    ZED id changes on each wrap like a new object would."""
    out = []
    for lab, sub, zid, dims, x0, y0, vx, vy in WORLD:
        x = x0 + (vx - EGO_V) * t
        k = math.floor((x + 40) / 150)
        x -= 150 * k
        y = y0 + ((vy * t) % 13.0 if vy else 0.0)
        out.append((lab, sub, zid + 1000 * k, dims, x, y, math.atan2(vy, vx)))
    return out


def lidar_frame(t, mount):
    g = np.c_[rng.uniform(2.5, 38, 7000), rng.uniform(-14, 14, 7000), rng.normal(0, 0.01, 7000)]
    pts = [g]
    for lab, sub, zid, (l, w, h), x, y, yaw in state(t):
        n = int(160 + 60 * l)
        c = box_corners(x, y, l, w, h, yaw, shuffle=False)
        u, v, s = rng.uniform(-.5, .5, (3, n))
        side = rng.integers(0, 3, n)
        lx = np.where(side == 0, np.sign(u) * .5, u) * l
        ly = np.where(side == 1, np.sign(v) * .5, v) * w
        lz = np.where(side == 2, 1.0, (s + .5)) * h
        pts.append(np.c_[x + np.cos(yaw) * lx - np.sin(yaw) * ly, y + np.sin(yaw) * lx + np.cos(yaw) * ly, lz])
    ego = np.vstack(pts)
    return ((ego - mount.t) @ mount.R).astype(np.float32)


t0 = time.monotonic()
last = {"lidar": 0.0, "zed": 0.0, "odom": 0.0, "tick": 0.0, "status": 0.0, "cam": 0.0, "poll": 0.0, "info": -9.0}
if args.with_camera:
    image_cb = cb["/zed/zed_node/rgb/color/rect/image"]
    info_cb = cb["/zed/zed_node/rgb/color/rect/camera_info"]
    poll = [c for p, c in node.timers if abs(p - 0.05) < 1e-9][0]
    picture = bytearray(CAM_W * CAM_H * 4)  # bgra8, the ZED wrapper's default; the content is blank, the detector does not look at it
    picture_no = 0
    for _ in range(500):  # the node builds its detector in a thread: keep the patches until that has happened
        if node.worker.ready.is_set() or node.worker.error:
            break
        time.sleep(0.01)
    for _p in _patches:
        _p.stop()
    if node.worker.error:
        sys.exit(f"the stand-in detector did not start: {node.worker.error}")
print(f"fake sensors running -> UI http://127.0.0.1:{args.ui_port}/?ws=ws://127.0.0.1:{args.ws_port}   (Ctrl-C to stop)", flush=True)
try:
    while args.seconds == 0 or time.monotonic() - t0 < args.seconds:
        t = time.monotonic() - t0
        if args.with_zed and t - last["odom"] >= 1 / 30:
            last["odom"] = t
            cb["/zed/zed_node/odom"](odom(EGO_V * t, 0.0))
        if args.with_zed and t - last["zed"] >= 1 / 15:
            last["zed"] = t
            for name in ("left", "right"):
                m = node.cam_mounts[name]
                objs = []
                for lab, sub, zid, (l, w, h), x, y, yaw in state(t):
                    cam_c = (box_corners(x, y, l, w, h, yaw) - m.t) @ m.R
                    objs.append(zed_obj(lab, sub, zid + (100 if name == "right" else 0), cam_c + rng.normal(0, 0.02, cam_c.shape)))
                cb[f"/{name}/zed_node/obj_det/objects"](NS(objects=objs))
        if args.with_camera:
            if t - last["info"] >= 2.0:
                last["info"] = t
                info_cb(NS(k=[CAM_FX, 0.0, CAM_W / 2, 0.0, CAM_FX, CAM_H / 2, 0.0, 0.0, 1.0], d=[0.0] * 5, width=CAM_W, height=CAM_H))
            if t - last["cam"] >= 1 / CAM_FPS:
                last["cam"] = t
                picture_no = (picture_no + 1) & 0xFFFF
                cam_times[picture_no] = t - CAM_LATENCY  # the picture shows the world a little before now
                cam_times.pop((picture_no - 200) & 0xFFFF, None)
                picture[0], picture[1] = picture_no & 255, picture_no >> 8
                stamp = time.time() - CAM_LATENCY  # capture time on the computer's clock, like the ZED wrapper
                image_cb(NS(header=NS(stamp=NS(sec=int(stamp), nanosec=int((stamp % 1) * 1e9))), encoding="bgra8",
                            height=CAM_H, width=CAM_W, step=CAM_W * 4, data=bytes(picture)))
            if t - last["poll"] >= 0.05:
                last["poll"] = t
                poll()
        if t - last["lidar"] >= 0.1:
            last["lidar"] = t
            cb["/livox/lidar"](livox_msg(lidar_frame(t, node.lidar_mount)))
        if t - last["tick"] >= 1 / node.rate:
            last["tick"] = t
            tick()
        if t - last["status"] >= 5:
            last["status"] = t
            status()
            for lvl, m in node.get_logger().lines:
                print(f"[{lvl}] {m}", flush=True)
            node.get_logger().lines.clear()
        time.sleep(0.004)
except KeyboardInterrupt:
    pass
finally:
    node.server.stop()
    if getattr(node, "worker", None) is not None:
        node.worker.stop()
