#!/usr/bin/env python3
"""ROS 2 bridge: Livox MID-360 (+ optional ZED stereo detections) -> visualiser world-state JSON over WebSocket.

    python3 bridge/ros2_bridge.py --ros-args --params-file bridge/bridge_params.yaml

What it does with a LiDAR only (a single ZED X One has no depth, tracking or detection):
  * Livox PointCloud2 (xfer_format=0)  -> `points`, objects (ground removal + clustering + box fitting), ego speed and
                                         yaw rate (KISS-ICP odometry, in-process), a predicted path arc
  * optional (labels.enabled): the ZED X One image -> a 2D detector (YOLOX, onnxruntime, background thread) -> the class
                                         of each LiDAR box (car / person / bicycle ...), see camera_fusion.py
  * optional: zed_msgs/ObjectsStamped from a stereo / virtual-stereo ZED -> better classes, fused with the LiDAR boxes
  * optional: any nav_msgs/Odometry (FAST-LIO's /Odometry, the ZED's /zed/zed_node/odom) instead of KISS-ICP
and publishes one JSON message per tick (default 10 Hz) on ws://0.0.0.0:8765, optionally serving the UI as well.
All geometry/logic is in bridge_core.py, lidar_objects.py and lidar_odometry.py; this file is only the ROS plumbing.
"""
from __future__ import annotations

import difflib
import json
import math
import numbers
import os
import re
import sys
import time
import traceback

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, PointCloud2  # noqa: E402

import bridge_core as core  # noqa: E402
import camera_detector  # noqa: E402
import camera_fusion  # noqa: E402
import ground_surface  # noqa: E402
import lidar_objects  # noqa: E402
import structures  # noqa: E402
import vehicle_evidence  # noqa: E402
import crowns  # noqa: E402
import grey_gate  # noqa: E402
from camera_geometry import CameraModel, Intrinsics  # noqa: E402
from feed_server import FeedServer, normalise_host, normalise_origin  # noqa: E402

try:
    from rcl_interfaces.msg import ParameterDescriptor
except ImportError:  # only missing under the test stubs
    ParameterDescriptor = None
try:
    from rclpy.executors import ExternalShutdownException
except ImportError:
    ExternalShutdownException = KeyboardInterrupt
try:
    from zed_msgs.msg import ObjectsStamped
except ImportError:  # only needed for a stereo ZED
    ObjectsStamped = None
try:
    from livox_ros_driver2.msg import CustomMsg
except ImportError:
    CustomMsg = None


def stamp_of(msg, fallback: float) -> float:
    st = msg.header.stamp
    t = st.sec + st.nanosec * 1e-9
    return t if t > 0 else fallback


class ConfigError(Exception):
    """A setting the bridge cannot run with (mistyped choice, port already taken). main() prints it and exits."""


# Every setting name the bridge reads. ROS 2 silently ignores a name from the YAML (or `-p name:=value`) that the node
# never declares, so a typo such as `ego.odom_sorce` would otherwise change nothing. A test keeps this list in step
# with the `self.P("...")` calls below and with bridge_params.yaml. Per-camera names are camera.<name>.topic / .mount.
KNOWN_SETTINGS = frozenset("""
    rate_hz ws_host ws_port ui_port ui_dir strict_settings cameras
    ws_check_origin ws_origins ws_hosts
    lidar.topic lidar.msg_type lidar.mount lidar.max_points lidar.max_range lidar.voxel lidar.ground_check_period
    ground.enabled ground.rate_hz
    structures.enabled structures.max_range structures.min_height structures.suppress
    crowns.enabled crowns.max_range crowns.suppress crowns.suppress_vehicles crowns.min_radius crowns.max_radius crowns.mass_min crowns.max_side   crowns.relief_overlap crowns.scatter_min crowns.wall_margin
    tracker.foliage_tidy tracker.foliage_max_size tracker.foliage_min_hits tracker.foliage_coast tracker.max_objects
    tracker.grey_gate tracker.grey_age
    lidar_objects.enabled lidar_objects.max_range lidar_objects.keep_unknown lidar_objects.vehicle_gate lidar_objects.vehicle_max_height lidar_objects.kinds
    lidar_objects.vehicle_evidence
    lidar_objects.vehicle_evidence_time lidar_objects.vehicle_evidence_seconds
    labels.enabled labels.model labels.provider labels.threads labels.max_fps labels.image_topic labels.info_topic
    labels.mount labels.intrinsics labels.min_score labels.iou_min labels.max_depth labels.unconfirmed labels.miss_limit
    labels.latency labels.trt_cache
    ego.length ego.width ego.odom_source ego.odom_topic ego.odom_frame ego.odom_camera ego.fixed_speed ego.predict_path
    ego.kiss_max_range ego.kiss_voxel ego.kiss_deskew ego.kiss_threads
    zed.objects_enabled zed.velocity_source zed.min_confidence zed.drop_classes
""".split())
CAMERA_KEYS = ("topic", "mount")
ROS_OWN_SETTINGS = ("use_sim_time", "start_type_description_service")  # added by ROS itself (qos_overrides.* too)
# A ROS topic name (used with fullmatch): "~", or an optional leading / or ~/ and names joined by single /. A name is letters, digits
# and _ (not starting with a digit), or one of the ROS substitutions {node} {ns} {namespace}. A name that fails this would be
# refused by ROS 2 anyway, with a worse message.
_TOKEN = r"(?:[A-Za-z_][A-Za-z0-9_]*|\{(?:node|ns|namespace)\})"
_TOPIC_RE = re.compile(rf"~|(?:~/|/)?{_TOKEN}(?:/{_TOKEN})*")
_IDENT_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")  # a camera name (fullmatch): part of the setting names camera.<name>.topic / .mount


def _shown(value, limit=60) -> str:
    """repr() of a bad value for a message, cut short (a 400-digit number or a long list must not flood the line)."""
    text = repr(value)
    return text if len(text) <= limit else text[:limit - 1] + "..."


class Bridge(Node):
    def __init__(self):
        try:
            super().__init__("av_viz_bridge")
        except Exception as e:  # ROS 2 could not read its own arguments (params file path, YAML, -p)
            raise ConfigError(f"ROS 2 could not create the node ({type(e).__name__}: {' '.join(str(e).split())}). Often a problem in "
                              "--params-file or a -p option: check the file path and the YAML (a list that mixes whole numbers and decimals is refused)") from e
        self._last_log: dict[str, float] = {}

        # ---- settings that pick one of a few words: check them first, so a typo stops the bridge with a clear message
        # instead of silently selecting a default. (Before the servers start, so no port is left open.)
        lidar_type = self._choice("lidar.msg_type", "pointcloud2", ("pointcloud2", "custom"))
        odom_source = self._choice("ego.odom_source", "kiss_icp", ("kiss_icp", "topic"))
        odom_frame = self._choice("ego.odom_frame", "lidar", ("lidar", "camera"))
        vsrc = self._choice("zed.velocity_source", "differentiate", core.VELOCITY_SOURCES, lower=False)
        self._check_setting_names(odom_source == "topic" and odom_frame == "camera")

        # ---- output
        self.rate = self._num("rate_hz", 10.0, 0.1, 1000.0)
        host = self._text("ws_host", "0.0.0.0")
        port = self._num("ws_port", 8765, 1, 65535, integer=True)
        ui_port = self._num("ui_port", 8000, 0, 65535, integer=True)
        if ui_port and ui_port == port:
            raise ConfigError(f"ui_port and ws_port are both {port}: they need different ports (ui_port: 0 = no built-in UI)")
        ui_dir = self._text("ui_dir", os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        self.ego_dims = (self._num("ego.length", 4.7, 0.5, 30.0), self._num("ego.width", 1.95, 0.3, 10.0))
        if ui_port and not os.path.isfile(os.path.join(ui_dir, "index.html")):
            self.get_logger().warn(f"ui_dir {ui_dir!r} has no index.html: the built-in UI on port {ui_port} will answer 404 "
                                   "(the WebSocket feed is not affected). Fix ui_dir, or set ui_port: 0")
        check_origin, origins, hosts = self._origin_settings()
        self._origin_note = f"origin check: on (extra origins {len(origins)}, extra hosts {len(hosts)})" if check_origin else "origin check: OFF"
        self.server = FeedServer(host, port, ui_dir, ui_port, log=lambda m: self.get_logger().error(m),
                                 origin_check=check_origin, origins=origins, hosts=hosts)
        try:
            self.server.start()
        except RuntimeError as e:  # port in use, websockets missing, ...
            raise ConfigError(str(e)) from e
        try:
            self._setup(lidar_type, odom_source, odom_frame, vsrc, host, port, ui_port)
        except BaseException:
            self._abort()  # no port or thread may outlive a node that failed to start
            raise

    def _setup(self, lidar_type, odom_source, odom_frame, vsrc, host, port, ui_port):
        shown = "<this-host>" if host in ("0.0.0.0", "::") else host
        auto = "?ws=auto" + (f"&wsport={port}" if port != 8765 else "")
        self.get_logger().info(f"WebSocket on ws://{shown}:{port}" + (f"   UI: http://{shown}:{ui_port}/{auto}" if ui_port else "") + f"   {self._origin_note}")

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=3)
        self.counts = {"lidar": 0, "odom": 0}

        # ---- LiDAR
        self.lidar_mount = self._mount("lidar.mount", [-0.20, 0.0, 0.60, 0.0, 0.0, 0.0])
        self.max_points = self._num("lidar.max_points", 8000, 1, 500_000, integer=True)
        self.max_range = self._num("lidar.max_range", 40.0, 1.0, 500.0)
        self.voxel = self._num("lidar.voxel", 0.25, 0.0, 5.0)
        self.ground_period = self._num("lidar.ground_check_period", 15.0, 0.0, 1e6)
        self.points: list[float] | None = None
        self.points_t = -1e9
        self._ground_next = 0.0
        self._last_ego_pts = None
        self.cloud_ms = 0.0
        lidar_topic = self._topic("lidar.topic", "/livox/lidar")
        if lidar_type == "custom":
            if CustomMsg is None:
                self.get_logger().error("lidar.msg_type=custom needs the livox_ros_driver2 package sourced; or set xfer_format=0 and msg_type=pointcloud2")
            else:
                self._subscribe("lidar.topic", CustomMsg, lidar_topic, self.on_livox_custom, qos)
        else:
            self._subscribe("lidar.topic", PointCloud2, lidar_topic, self.on_cloud, qos)

        # ---- objects found in the LiDAR cloud
        self.lidar_objects_on = self._flag("lidar_objects.enabled", True)
        try:   # a wrong value never stops the bridge: the evidence rules stay on (the default) and the error is logged
            evidence_on = self._flag("lidar_objects.vehicle_evidence", True)
        except ConfigError as e:
            self.get_logger().error(f"{e}: using true")
            evidence_on = True
        self._evidence_errors = vehicle_evidence.errors
        self._tidy_errors = 0               # the tracker's count of foliage tidy failures already reported
        self._grey_errors = 0               # ... and of grey gate failures
        self.det_cfg = lidar_objects.LidarCfg(
            max_range=self._num("lidar_objects.max_range", 40.0, 1.0, 500.0), keep_unknown=self._flag("lidar_objects.keep_unknown", True),
            veto=self._flag("lidar_objects.vehicle_gate", True), kinds=self._flag("lidar_objects.kinds", True), evidence=evidence_on,
            veto_tall=self._num("lidar_objects.vehicle_max_height", 3.6, 2.0, 10.0), sensor_z=float(self.lidar_mount.t[2]),
            origin=(float(self.lidar_mount.t[0]), float(self.lidar_mount.t[1])))

        # ---- ZED object detections (stereo / virtual-stereo cameras only)
        self.labels_requested = self._flag("labels.enabled", False)
        # These two only matter for camera labels, so a bad value does not stop the bridge: each one falls back to its
        # default, and the error is logged when labels are on (with labels off nothing uses them).
        raw_unc, raw_miss = self.P("labels.unconfirmed", "keep"), self.P("labels.miss_limit", 8)
        unconfirmed, miss_limit, problems = str(raw_unc).strip().lower(), 8, []
        if unconfirmed not in core.Tracker.UNCONFIRMED:
            problems.append(f"labels.unconfirmed {raw_unc!r} is not one of {', '.join(core.Tracker.UNCONFIRMED)}: using keep")
            unconfirmed = "keep"
        try:
            miss_limit = core.clean_miss_limit(raw_miss)
        except ValueError:
            problems.append(f"labels.miss_limit {raw_miss!r} must be a whole number of 1 or more: using 8")
            miss_limit = 8
        if self.labels_requested:
            for p in problems:
                self.get_logger().error(p)
        # vehicle evidence over time (a vehicle class has to be earned, see bridge_core.VehicleEvidence): like the structures.* settings, a bad value
        # never stops the bridge: a bad flag leaves it ON (the default), a bad number uses 0.7 s; both are reported in the log
        self.veh_evidence, self.veh_evidence_s, ev_problems = True, 0.7, []
        try:
            self.veh_evidence = self._flag("lidar_objects.vehicle_evidence_time", True)
        except ConfigError as e:
            ev_problems.append(f"{e}: using true")
        try:
            self.veh_evidence_s = self._num("lidar_objects.vehicle_evidence_seconds", 0.7, 0.2, 10.0)
        except ConfigError as e:
            ev_problems.append(f"{e}: using 0.7")
        for p in ev_problems:
            self.get_logger().error(p)
        self.tracker = core.Tracker(velocity_source=vsrc, unconfirmed=unconfirmed, miss_limit=miss_limit,
                                    vehicle_evidence=self.veh_evidence and self.lidar_objects_on, evidence_seconds=self.veh_evidence_s,
                                    **self._tracker_cfg())
        self.cam_mounts: dict[str, core.Mount] = {}
        names: list[str] = []
        if self._flag("zed.objects_enabled", False):
            drop = self._strings("zed.drop_classes", list(core._DROP_DEFAULT))
            self.zed_cfg = dict(drop=drop, min_conf=self._num("zed.min_confidence", 0.0, 0.0, 100.0), velocity_source=vsrc)
            names = self._camera_list("cameras", ["zed"])
            for name in names:
                topic = self._topic(f"camera.{name}.topic", f"/{name}/zed_node/obj_det/objects")
                self.cam_mounts[name] = self._mount(f"camera.{name}.mount", [0.0, 0.0, 0.60, 0.0, 0.0, 0.0])
                self.counts[name] = 0
                if ObjectsStamped is None:
                    self.get_logger().error("zed_msgs not found (sudo apt install ros-humble-zed-msgs): ZED objects are off")
                else:
                    self._subscribe(f"camera.{name}.topic", ObjectsStamped, topic, lambda m, n=name: self.on_objects(m, n), qos)

        # ---- camera labels for the LiDAR boxes
        self.labels_on = False
        self._init_labels(qos)

        # ---- ego motion: KISS-ICP on the LiDAR (default) or any nav_msgs/Odometry topic
        fixed = self._num("ego.fixed_speed", -1.0, -1000.0, 1000.0)
        source = odom_source
        self.kiss = None
        odom_R = self.lidar_mount.R  # KISS-ICP and FAST-LIO poses are the lidar's (FAST-LIO: IMU, axes = lidar axes)
        self.odom_child_t = self.lidar_mount.t  # where the odometry's child frame sits in the ego frame (the ground layer's motion needs it)
        if source == "topic" and odom_frame == "camera":
            cam = self._ident("ego.odom_camera", "zed")
            cam_mount = self.cam_mounts.get(cam) or self._mount(f"camera.{cam}.mount", [0.0, 0.0, 0.60, 0.0, 0.0, 0.0])
            odom_R, self.odom_child_t = cam_mount.R, cam_mount.t
        self.ego = core.EgoEstimator(odom_R, fixed_speed=None if fixed < 0 else float(fixed))
        self.predict_path = self._flag("ego.predict_path", True)
        if source == "kiss_icp" and fixed < 0:
            kiss_args = dict(max_range=self._num("ego.kiss_max_range", 50.0, 1.0, 1000.0), voxel_size=self._num("ego.kiss_voxel", 0.5, 0.01, 10.0),
                             deskew=self._flag("ego.kiss_deskew", True), threads=self._num("ego.kiss_threads", 4, 1, 256, integer=True))
            try:
                from lidar_odometry import KissOdometry
                self.kiss = KissOdometry(**kiss_args)
            except ImportError as e:
                self.get_logger().error(f"{e}. Ego speed will read 0 until it is installed (or set ego.fixed_speed, or ego.odom_source: topic)")
            except Exception as e:  # kiss-icp is installed but refuses to start: the bridge still serves the LiDAR objects
                self.get_logger().error(f"LiDAR odometry could not start ({type(e).__name__}: {e}). Ego speed will read 0 "
                                        "(or set ego.fixed_speed, or ego.odom_source: topic)")
        elif source == "topic" and fixed < 0:
            self._subscribe("ego.odom_topic", Odometry, self._topic("ego.odom_topic", "/Odometry"), self.on_odom, qos)

        self._init_ground(fixed, source)
        self._init_structures(fixed, source)
        self._init_crowns(fixed, source)
        self.tracker.grey_context = self._grey_context if self.tracker.grey_gate and (self.structs_on or self.crowns_on) else None

        self.create_timer(1.0 / self.rate, self.tick)
        if self.labels_on:
            self.create_timer(0.05, self.camera_poll)
        self.create_timer(5.0, self.status)
        self.get_logger().info(f"lidar={lidar_topic} lidar.mount={self.lidar_mount.to_list()} lidar_objects={self.lidar_objects_on} "
                               f"zed_cameras={names} ego_source={'fixed' if fixed >= 0 else source}")

    # ---------------------------------------------------------------- ground surface layer (experimental)
    def _init_ground(self, fixed_speed, odom_source):
        """ground.enabled (default false) / ground.rate_hz. Like the labels.* settings, a wrong value never stops the bridge: a bad
        ground.enabled leaves the layer off and a bad ground.rate_hz falls back to 2.0 (both reported in the log)."""
        self.ground_on, self.ground_rate = False, 2.0
        self.ground_ms = 0.0                 # moving average of the layer's cost per cloud frame (also inside cloud processing)
        self.ground_seq, self._ground_grid, self._ground_t, self._ground_send_next = 0, None, -1e9, 0.0  # (_ground_next is the plane check's timer)
        self._ground_prev = None             # (cloud stamp, receive time) of the previous frame
        self._ground_pose = None             # odometry pose at the previous frame
        self._ground_jumps = 0
        self._ground_warned_intensity = False
        problems = []
        try:
            requested = self._flag("ground.enabled", False)
        except ConfigError as e:
            self.get_logger().error(f"{e}: the ground layer stays off")
            requested = False
        try:
            rate = self._num("ground.rate_hz", 2.0, 0.5, 10.0)
        except ConfigError as e:
            problems.append(f"{e}: using 2.0")
            rate = 2.0
        if not requested:
            return
        for p in problems:
            self.get_logger().error(p)
        self.ground_rate = rate
        self.ground = ground_surface.SurfaceMap()
        self.ground_on = True
        cfg = self.ground.cfg
        motion = ("a fixed speed (forward motion only, no turning)" if fixed_speed >= 0 else
                  "the odometry's pose changes" if self.kiss is not None or odom_source == "topic" else
                  "none available: the layer is not motion-compensated until an odometry source runs")
        self.get_logger().info(
            f"ground layer (EXPERIMENTAL): on, sent at {rate:g} Hz as {cfg.nx}x{cfg.ny} cells of {cfg.cell:g} m. Paved vs grass/soil from the LiDAR "
            f"reflectivity (accuracy only ~0.8 balanced, near chance beyond ~16 m; a footpath cannot be told from a road). Needs the cloud's "
            f"'intensity' field. Ego motion: {motion}")

    def _ground_motion(self, stamp, now):
        """Ego motion since the previous cloud as (dx, dy, dyaw, dt) in the previous ego frame (see ground_surface.SurfaceMap), and resets
        the map when the frames do not connect (a gap over 1 s, an odometry reset). Fixed speed: forward only. Without odometry: no
        compensation (logged)."""
        prev, self._ground_prev = self._ground_prev, (stamp, now)
        dt = self.ground.cfg.dt
        if prev is not None:
            dt = stamp - prev[0] if 0.005 < stamp - prev[0] <= 1.0 else now - prev[1]
            if not 0.005 < dt <= 1.0:  # a stall or a clock jump: what was seen before is not connected to this frame
                self.ground.reset()
                dt = self.ground.cfg.dt
                self._ground_pose = None
                return 0.0, 0.0, 0.0, dt
        ego = self.ego
        if ego.fixed is not None:
            return ego.fixed * dt if prev is not None else 0.0, 0.0, 0.0, dt
        if ego.pose is None or not ego.has_data(now):
            self._ground_pose = None
            if self._throttle("groundodom", 60):
                self.get_logger().warn("ground layer: no ego odometry (yet, or for over 1 s): the layer is not motion-compensated, so it smears while "
                                       "the car moves. Fix the odometry source (see the 'no messages from odom' hint) or set ego.fixed_speed")
            return 0.0, 0.0, 0.0, dt
        moved = (0.0, 0.0, 0.0)
        if ego.pose_jumps != self._ground_jumps:  # odometry reset / relocalisation since the last frame: the old picture no longer fits
            self._ground_jumps = ego.pose_jumps
            self.ground.reset()
        elif self._ground_pose is not None and prev is not None:
            moved = core.ego_motion(self._ground_pose, ego.pose, ego.Rc, self.odom_child_t)
        self._ground_pose = ego.pose
        return (*moved, dt)

    def _ground_update(self, p_ego, inten, stamp, now):
        """One cloud frame into the surface map. p_ego: full-density ego-frame points; inten: aligned reflectivity or None."""
        t0 = time.perf_counter()
        dx, dy, dyaw, dt = self._ground_motion(stamp, now)
        usable = None
        if inten is not None:
            try:
                usable = ground_surface.usable_intensity(len(p_ego), inten)
            except ValueError:
                usable = None
        if usable is None:
            self.ground.reset()
            self._ground_grid = None  # no field at all: nothing is guessed
            if not self._ground_warned_intensity and len(p_ego):  # (an empty cloud says nothing about the intensity field)
                self._ground_warned_intensity = True
                self.get_logger().warn("ground layer is on but the point cloud has no usable 'intensity' (missing, or all 0): the layer stays off. "
                                       "Use the Livox PointCloud2 (xfer_format=0, field 'intensity') or CustomMsg (reflectivity)")
            return
        self._ground_grid, self._ground_t = self.ground.update(p_ego, dx, dy, dyaw, usable, dt), now
        self.ground_ms += 0.2 * ((time.perf_counter() - t0) * 1000 - self.ground_ms)

    def _attach_ground(self, msg, now):
        """Add the "ground" field at about ground.rate_hz (rounded to the tick: a 10 Hz tick sends every n-th message, so 3.0 gives 3.3 Hz;
        a message without it means 'no change' to the viewer). Only with a fresh grid. The grid is in the ego frame of the CLOUD it was
        built from (at most 0.5 s older than the message) and is not moved forward to the send time."""
        if self._ground_grid is None or now - self._ground_t > 0.5 or now < self._ground_send_next:
            return
        self._ground_send_next = now + 1.0 / self.ground_rate - 0.5 / self.rate  # half a tick early, so a 10 Hz tick hits 2 Hz every 5th message
        self.ground_seq += 1
        msg["ground"] = ground_surface.encode_ground(self._ground_grid, self.ground_seq)

    def _tracker_cfg(self):
        """tracker.foliage_tidy (default true) / foliage_max_size / foliage_min_hits / foliage_coast / max_objects. A wrong value never stops the bridge:
        a bad tracker.foliage_tidy switches the tidy OFF (the old behaviour), a bad number falls back to its default; both are reported in the log."""
        cfg = {}
        try:
            cfg["foliage_tidy"] = self._flag("tracker.foliage_tidy", True)
        except ConfigError as e:
            self.get_logger().error(f"{e}: the foliage tidy stays off")
            cfg["foliage_tidy"] = False
        for key, read in (("foliage_max_size", lambda: self._num("tracker.foliage_max_size", core.Tracker.FOL_CAP, 2.0, 12.0)),
                          ("foliage_min_hits", lambda: self._num("tracker.foliage_min_hits", core.Tracker.FOL_MIN_HITS, 1, 100, integer=True)),
                          ("foliage_coast", lambda: self._num("tracker.foliage_coast", core.Tracker.FOL_COAST, 0.0, 30.0)),
                          ("max_objects", lambda: self._num("tracker.max_objects", core.Tracker.MAX_OBJECTS, 0, 5000, integer=True))):
            try:
                cfg[key] = read()
            except ConfigError as e:
                self.get_logger().error(f"{e}: using the default")
        # grey gate (grey_gate.py, default on): an unknown / small structure box is drawn only after it has earned it. A bad flag leaves it ON, a bad age uses the default.
        try:
            cfg["grey_gate"] = self._flag("tracker.grey_gate", True)
        except ConfigError as e:
            self.get_logger().error(f"{e}: using true")
            cfg["grey_gate"] = True
        try:
            cfg["grey_age"] = self._num("tracker.grey_age", grey_gate.GreyCfg.age, 0.0, 30.0)
        except ConfigError as e:
            self.get_logger().error(f"{e}: using the default")
        return cfg

    def _grey_context(self, x, y, r):
        """What the structure and crown layers know about a small grey box at the ego-frame point (x, y): (distance to the nearest published building outline or None,
        foliage evidence within r m, distance to the nearest tall column or None). A layer that is off or fails says nothing. Never raises."""
        od = wd = None
        fol = 0.0
        try:
            if self.structs_on:
                od, wd = self._structs.outline_distance(x, y), self._structs.wall_distance(x, y)
            if self.crowns_on:
                fol = self._crowns.foliage_near(x, y, r)
        except Exception:
            pass
        return od, fol, wd

    # ---------------------------------------------------------------- building / facade outlines ("structures" field)
    def _init_structures(self, fixed_speed, odom_source):
        """structures.enabled (default true) / structures.max_range / structures.min_height / structures.suppress. A wrong value never stops
        the bridge: a bad structures.enabled leaves the layer off, a bad number falls back to its default (both reported in the log)."""
        self.structs_on = False
        self.structure_ms = 0.0              # moving average of the layer's cost per cloud frame (also inside cloud processing)
        self._structs = None
        self._struct_t = -1e9                # receive time of the cloud the current outlines belong to
        self._struct_prev = None             # (cloud stamp, receive time) of the previous frame
        self._struct_pose = None             # odometry pose at the previous frame
        self._struct_age = 0.0               # how old that pose sample was at the previous cloud (s)
        self._struct_pt = -1e9               # measurement time of that pose sample
        self._struct_rate = (0.0, 0.0)       # smoothed forward speed (m/s) and yaw rate (rad/s) of the ego frame from the last pose samples
        self._struct_jumps = 0
        self._struct_suppress = True
        problems = []
        try:
            requested = self._flag("structures.enabled", True)
        except ConfigError as e:
            self.get_logger().error(f"{e}: the structures layer stays off")
            requested = False
        cfg = structures.StructCfg()
        try:
            cfg.max_range = self._num("structures.max_range", cfg.max_range, 5.0, 80.0)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.max_range:g}")
        try:
            cfg.min_top = self._num("structures.min_height", cfg.min_top, 2.0, 5.5)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.min_top:g}")
        try:
            self._struct_suppress = self._flag("structures.suppress", True)
        except ConfigError as e:
            problems.append(f"{e}: using true")
        if not requested:
            return
        for p in problems:
            self.get_logger().error(p)
        self._structs = structures.StructureMap(cfg)
        self.structs_on = True
        motion = ("a fixed speed (forward motion only, no turning)" if fixed_speed >= 0 else
                  "the odometry's pose changes" if self.kiss is not None or odom_source == "topic" else
                  "none available: outlines are not motion-compensated until an odometry source runs")
        self.get_logger().info(
            f"structures layer: on. Wall segments seen over several frames, chained into one outline per building / facade (an open line for the "
            f"side the LiDAR sees; a closed ring only when every wall was seen from outside), evidence up to {cfg.max_range:g} m, outlines within "
            f"{cfg.window * cfg.max_range:g} m of the car, walls at least {cfg.min_top:g} m tall (structures.min_height takes 2.0 to 5.5). "
            f"Ego motion: {motion}")

    def _struct_motion(self, stamp, now):
        """Ego motion since the previous cloud as (dx, dy, dyaw, dt) in the previous ego frame (same convention as _ground_motion), and resets
        the map when the frames do not connect (a gap over 1 s, an odometry reset). Fixed speed: forward only. Without odometry: no
        compensation (logged), and the map is cleared every frame so that nothing smeared is published."""
        prev, self._struct_prev = self._struct_prev, (stamp, now)
        dt = 0.1
        if prev is not None:
            dt = stamp - prev[0] if 0.005 < stamp - prev[0] <= 1.0 else now - prev[1]
            if not 0.005 < dt <= 1.0:  # a stall or a clock jump: what was seen before is not connected to this frame
                self._structs.reset()
                self._struct_pose = None
                return 0.0, 0.0, 0.0, 0.1
        ego = self.ego
        if ego.fixed is not None:
            return ego.fixed * dt if prev is not None else 0.0, 0.0, 0.0, dt
        if ego.pose is None or not ego.has_data(now):
            self._struct_pose = None
            self._structs.reset()   # a map that cannot follow the car's motion would smear a wall into a band: show nothing instead
            if self._throttle("structodom", 60):
                self.get_logger().warn("structures layer: no ego odometry (yet, or for over 1 s): no outlines are published until it is back. Fix the "
                                       "odometry source (see the 'no messages from odom' hint) or set ego.fixed_speed")
            return 0.0, 0.0, 0.0, dt
        moved = (0.0, 0.0, 0.0)
        age = min(max(stamp - ego.pose_t, 0.0), 1.0)    # the newest pose sample is this old at this cloud
        if ego.pose_jumps != self._struct_jumps:  # odometry reset / relocalisation since the last frame: the old picture no longer fits
            self._struct_jumps = ego.pose_jumps
            self._structs.reset()
            self._struct_rate = (0.0, 0.0)
        elif self._struct_pose is None and prev is not None:
            # the odometry is back (or this is the first pose) while the previous frame went into the map without a pose to relate it to this one: that
            # frame would sit speed * dt off against everything after it, so the map starts again with this frame
            self._structs.reset()
            self._struct_rate = (0.0, 0.0)
        elif self._struct_pose is not None and prev is not None:
            moved = core.ego_motion(self._struct_pose, ego.pose, ego.Rc, self.odom_child_t)
            # Odometry samples arrive in bursts with gaps (the recorded /odom of the project's recordings has 58 % of the clouds with no new pose, then
            # a jump). A map that takes the stale pose at face value smears a wall by the car's speed times the age. Moving the pose on with the
            # speed and yaw rate over the change of the sample's age gives the pose AT the cloud stamp (the jump of a new sample is reduced by what
            # was already moved on). With a fresh sample every cloud the correction is a few cm. The rates come from the ego-frame motion between
            # the last two samples (not from self.ego.yaw_rate: that one is the yaw of the odometry child frame, which can differ from the ego yaw when the LiDAR is mounted tilted).
            if ego.pose_t > self._struct_pt + 0.005:
                span = ego.pose_t - self._struct_pt
                if span <= 1.0:
                    a = 0.5
                    self._struct_rate = ((1 - a) * self._struct_rate[0] + a * moved[0] / span, (1 - a) * self._struct_rate[1] + a * moved[2] / span)
            da = age - self._struct_age
            moved = (moved[0] + self._struct_rate[0] * da, moved[1], moved[2] + self._struct_rate[1] * da)
        self._struct_pose, self._struct_age, self._struct_pt = ego.pose, age, ego.pose_t
        return (*moved, dt)

    def _struct_update(self, p_ego, dets, stamp, now):
        """One cloud frame into the structure map. p_ego: full-density ego-frame points; dets: the frame's detections."""
        t0 = time.perf_counter()
        dx, dy, dyaw, dt = self._struct_motion(stamp, now)
        self._structs.update(p_ego, dx, dy, dyaw, dt, dets)
        self._struct_t = now
        self.structure_ms += 0.2 * ((time.perf_counter() - t0) * 1000 - self.structure_ms)

    def _attach_structures(self, msg, now):
        """Add the "structures" field when there is at least one. The outlines are in the ego frame of the last cloud; they are moved to now with
        the ego speed and yaw rate (as the tracker does for objects), at most 0.3 s. Not sent when the layer saw nothing for over 0.5 s."""
        if self._structs is None or now - self._struct_t > 0.5:
            return
        items = self._structs.structures()
        if not items:
            return
        ahead = min(max(now - self._struct_t, 0.0), 0.3)
        if ahead > 0.0:
            v, w = self.ego.speed(now), self.ego.yaw_rate(now)
            items = structures.advance(items, v * ahead, w * ahead)
        msg["structures"] = items

    # ---------------------------------------------------------------- tree crowns from accumulated foliage (tree / bush objects with stable ids)
    def _init_crowns(self, fixed_speed, odom_source):
        """crowns.enabled (default true) / crowns.max_range / crowns.suppress / crowns.min_radius / crowns.max_radius / crowns.mass_min. A wrong value
        never stops the bridge: a bad crowns.enabled leaves the layer off, a bad number falls back to its default (both reported in the log). The layer
        needs lidar_objects.enabled (it feeds the tracker through it)."""
        self.crowns_on = False
        self.crown_ms = 0.0                  # moving average of the layer's cost per cloud frame (also inside cloud processing)
        self._crowns = None
        self._crown_prev = None              # (cloud stamp, receive time) of the previous frame
        self._crown_pose = None              # odometry pose at the previous frame
        self._crown_age = 0.0                # how old that pose sample was at the previous cloud (s)
        self._crown_pt = -1e9                # measurement time of that pose sample
        self._crown_rate = (0.0, 0.0)        # smoothed forward speed (m/s) and yaw rate (rad/s) from the last pose samples
        self._crown_jumps = 0
        self._crown_suppress = True
        problems = []
        try:
            requested = self._flag("crowns.enabled", True)
        except ConfigError as e:
            self.get_logger().error(f"{e}: the crowns layer stays off")
            requested = False
        cfg = crowns.CrownCfg()
        try:
            cfg.max_range = self._num("crowns.max_range", cfg.max_range, 5.0, 60.0)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.max_range:g}")
        try:
            cfg.min_radius = self._num("crowns.min_radius", cfg.min_radius, 0.3, 3.0)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.min_radius:g}")
        try:
            cfg.max_radius = self._num("crowns.max_radius", cfg.max_radius, 1.5, 10.0)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.max_radius:g}")
        try:
            cfg.mass_min = self._num("crowns.mass_min", cfg.mass_min, 0.2, 20.0)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.mass_min:g}")
        try:
            cfg.max_side = self._num("crowns.max_side", cfg.max_side, 2.0, 12.0)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.max_side:g}")
        try:
            cfg.relief_frac = self._num("crowns.relief_overlap", cfg.relief_frac, 0.0, 0.6)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.relief_frac:g}")
        try:
            cfg.scatter_min = self._num("crowns.scatter_min", cfg.scatter_min, 0.05, 0.6)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.scatter_min:g}")
        try:
            cfg.wall_margin = self._num("crowns.wall_margin", cfg.wall_margin, 0.0, 5.0)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.wall_margin:g}")
        if cfg.max_radius <= cfg.min_radius:
            problems.append(f"crowns.max_radius {cfg.max_radius:g} must be larger than crowns.min_radius {cfg.min_radius:g}: using 1.0 and 3.5")
            cfg.min_radius, cfg.max_radius = 1.0, 3.5
        try:
            self._crown_suppress = self._flag("crowns.suppress", True)
        except ConfigError as e:
            problems.append(f"{e}: using true")
        try:
            cfg.suppress_vehicles = self._flag("crowns.suppress_vehicles", cfg.suppress_vehicles)
        except ConfigError as e:
            problems.append(f"{e}: using {cfg.suppress_vehicles}")
        if not requested:
            return
        for p in problems:
            self.get_logger().error(p)
        if not self.lidar_objects_on:
            self.get_logger().warn("crowns layer: lidar_objects.enabled is false, so there is no tracker input: the layer stays off")
            return
        self._crowns = crowns.CrownMap(cfg)
        self.crowns_on = True
        motion = ("a fixed speed (forward motion only, no turning)" if fixed_speed >= 0 else
                  "the odometry's pose changes" if self.kiss is not None or odom_source == "topic" else
                  "none available: crowns are not motion-compensated until an odometry source runs")
        self.get_logger().info(
            f"crowns layer: on. Foliage returns accumulated over time in a ground-fixed grid, split into one tree / bush box per crown "
            f"(radius {cfg.min_radius:g} to {cfg.max_radius:g} m, longer strips cut into pieces), evidence up to {cfg.max_range:g} m. "
            f"Per-frame tree / bush boxes on a crown are dropped: {self._crown_suppress}. Ego motion: {motion}")

    def _crown_motion(self, stamp, now):
        """Ego motion since the previous cloud as (dx, dy, dyaw, dt), the same convention and the same pose handling as _struct_motion (see there for
        the reasoning); the map is reset when the frames do not connect (a gap over 1 s, an odometry reset, no odometry)."""
        prev, self._crown_prev = self._crown_prev, (stamp, now)
        dt = 0.1
        if prev is not None:
            dt = stamp - prev[0] if 0.005 < stamp - prev[0] <= 1.0 else now - prev[1]
            if not 0.005 < dt <= 1.0:
                self._crowns.reset()
                self._crown_pose = None
                return 0.0, 0.0, 0.0, 0.1
        ego = self.ego
        if ego.fixed is not None:
            return ego.fixed * dt if prev is not None else 0.0, 0.0, 0.0, dt
        if ego.pose is None or not ego.has_data(now):
            self._crown_pose = None
            self._crowns.reset()
            if self._throttle("crownodom", 60):
                self.get_logger().warn("crowns layer: no ego odometry (yet, or for over 1 s): no crowns are published until it is back. Fix the "
                                       "odometry source (see the 'no messages from odom' hint) or set ego.fixed_speed")
            return 0.0, 0.0, 0.0, dt
        moved = (0.0, 0.0, 0.0)
        age = min(max(stamp - ego.pose_t, 0.0), 1.0)
        if ego.pose_jumps != self._crown_jumps:
            self._crown_jumps = ego.pose_jumps
            self._crowns.reset()
            self._crown_rate = (0.0, 0.0)
        elif self._crown_pose is None and prev is not None:
            self._crowns.reset()
            self._crown_rate = (0.0, 0.0)
        elif self._crown_pose is not None and prev is not None:
            moved = core.ego_motion(self._crown_pose, ego.pose, ego.Rc, self.odom_child_t)
            if ego.pose_t > self._crown_pt + 0.005:
                span = ego.pose_t - self._crown_pt
                if span <= 1.0:
                    a = 0.5
                    self._crown_rate = ((1 - a) * self._crown_rate[0] + a * moved[0] / span, (1 - a) * self._crown_rate[1] + a * moved[2] / span)
            da = age - self._crown_age
            moved = (moved[0] + self._crown_rate[0] * da, moved[1], moved[2] + self._crown_rate[1] * da)
        self._crown_pose, self._crown_age, self._crown_pt = ego.pose, age, ego.pose_t
        return (*moved, dt)

    def _crown_update(self, p_ego, dets, stamp, now):
        """One cloud frame into the crown map. p_ego: full-density ego-frame points; dets: the frame's detections."""
        t0 = time.perf_counter()
        dx, dy, dyaw, dt = self._crown_motion(stamp, now)
        walls = None
        if self.structs_on:   # the outlines of this frame (ego frame): crowns are not built on a facade
            walls = []
            for it in self._structs.structures():
                pts = it["pts"] + ([it["pts"][0]] if it.get("closed") and it["pts"] else [])
                if len(pts) >= 2:
                    walls.append(np.asarray(pts, np.float64))
        self._crowns.update(p_ego, dx, dy, dyaw, dt, dets, walls)
        self.crown_ms += 0.2 * ((time.perf_counter() - t0) * 1000 - self.crown_ms)

    def _crown_dets(self):
        """The published crowns as detections with their own ids (ground-fixed boxes: the tracker keeps one track per crown)."""
        out = []
        for k in self._crowns.ego_items():
            out.append(core.Det(int(k["id"]), k["cls"], float(k["x"]), float(k["y"]), float(k["axis"]), float(k["l"]), float(k["w"]), float(k["h"]),
                                1.0, None, noisy=True, fixed=True))
        return out

    # ---------------------------------------------------------------- camera labels
    def _init_labels(self, qos):
        """Everything stays optional: if anything is missing the bridge logs why and carries on with LiDAR classes only."""
        if not self.labels_requested:
            return
        import importlib.util
        here = os.path.dirname(os.path.abspath(__file__))
        try:
            model = self._text("labels.model", os.path.join(here, "detector_models", "yolox_tiny.onnx"))
            image_topic = self._topic("labels.image_topic", "/zed/zed_node/rgb/color/rect/image")
            info_topic = self._topic("labels.info_topic", "/zed/zed_node/rgb/color/rect/camera_info")
            if importlib.util.find_spec("onnxruntime") is None:
                raise RuntimeError("onnxruntime is not installed (see bridge/README.md, 'Camera labels')")
            if not os.path.isfile(model):
                raise RuntimeError(f"detector model not found: {model} (run: python3 bridge/fetch_detector.py)")
            self.label_mount = self._mount("labels.mount", [0.0, 0.0, 0.60, 0.0, 0.0, 0.0])
            self.fuse_cfg = camera_fusion.FusionCfg(
                min_score=self._num("labels.min_score", 0.30, 0.0, 1.0), iou_min=self._num("labels.iou_min", 0.25, 0.0, 1.0),
                max_depth=self._num("labels.max_depth", 60.0, 1.0, 1000.0))
            self.label_fps = max(0.5, self._num("labels.max_fps", 5.0, 0.1, 1000.0))
            self.label_latency = self._num("labels.latency", 0.0, -10.0, 10.0)
            provider = self._text("labels.provider", "auto").lower()
            camera_detector.pick_providers(provider, [])  # reject a misspelt provider now, not in the thread
            threads, cache, score = self._num("labels.threads", 2, 1, 64, integer=True), self._text("labels.trt_cache", "", empty_ok=True), self.fuse_cfg.min_score
            if provider == "tensorrt" and not cache:
                cache = os.path.join(os.path.dirname(model), "trt_cache")  # without a cache the engine is rebuilt on every start
            if provider == "tensorrt":
                os.makedirs(cache, exist_ok=True)
            self.worker = camera_detector.DetectorWorker(
                factory=lambda: camera_detector.YoloxOnnx(model, provider, threads, cache, score_thr=score),
                on_error=lambda e: self.get_logger().error(f"camera detector: {type(e).__name__}: {e}"))
        except Exception as e:
            self.get_logger().error(f"camera labels are off: {e}")
            return
        self.cam_model = None
        self.cam_hfov = 0.0
        try:
            manual = self._seq("labels.intrinsics", [], "[fx, fy, cx, cy, width, height]")
        except ConfigError as e:  # only a fallback for a camera_info that never arrives, so a bad value is not fatal
            self.get_logger().error(f"{e} (ignored)")
            manual = []
        if manual and len(manual) == 6:
            try:
                self.cam_model = CameraModel(Intrinsics(*[float(v) for v in manual[:4]], int(manual[4]), int(manual[5])), self.label_mount)
            except (ValueError, TypeError, OverflowError) as e:
                self.get_logger().error(f"labels.intrinsics ignored: {e}")
        elif manual:
            self.get_logger().error("labels.intrinsics ignored: expected 6 values [fx, fy, cx, cy, width, height]")
        self.mount_check = camera_fusion.MountCheck()
        self.cam_stats = {"frames": 0, "dets": 0, "in_view": 0, "matched": 0, "unseen": 0}
        self.cam_ms = 0.0
        self._cam_last_submit = -1e9
        self._worker_reported = False
        self._provider_logged = False
        self.counts["camera"] = 0
        made = []
        try:
            made.append(self._subscribe("labels.image_topic", Image, image_topic, self.on_image, qos))
            made.append(self._subscribe("labels.info_topic", CameraInfo, info_topic, self.on_camera_info, qos))
        except ConfigError as e:  # ROS refused a topic name that looked fine: labels are optional, so drop them, not the bridge
            for sub in made:
                try:
                    self.destroy_subscription(sub)
                except Exception:
                    pass
            self.worker = None  # never started; nothing for main() to stop
            self.counts.pop("camera", None)
            self.get_logger().error(f"camera labels are off: {e}")
            return
        self.worker.start()
        self.labels_on = True
        self.get_logger().info(f"camera labels: model={os.path.basename(model)} provider={provider} mount={self.label_mount.to_list()} "
                               f"unconfirmed={self.tracker.unconfirmed} (the model loads in the background)")

    def _image_time(self, msg, now: float) -> float:
        """When the picture was taken, on the bridge's monotonic clock. The ZED stamps frames at capture time on the host's
        system clock, so the age is the difference to the ROS clock. A stamp that is not on that clock (zero, or hours off)
        is replaced by an assumed 0.15 s."""
        age = None
        try:
            st = msg.header.stamp
            stamp = st.sec + st.nanosec * 1e-9
            if stamp > 0:
                age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        except Exception:
            age = None
        if age is None or not (-0.05 <= age <= 1.5):
            if self._throttle("camstamp", 30):
                self.get_logger().warn(f"camera timestamps are not on this computer's clock (age {age if age is None else round(age, 2)} s): "
                                       "assuming 0.15 s of latency. Check the time sync (chrony/PTP) or labels.latency")
            age = 0.15
        return now - max(0.0, age) - self.label_latency

    def on_image(self, msg):
        try:
            self.counts["camera"] += 1
            now = self._now()
            if now - self._cam_last_submit < 1.0 / self.label_fps or not self.worker.ready.is_set():
                return
            self._cam_last_submit = now
            self.worker.submit(msg, self._image_time(msg, now))
        except Exception as e:
            if self._throttle("image", 5):
                self.get_logger().error(f"camera image skipped: {e}")

    def on_camera_info(self, msg):
        try:
            K = Intrinsics.from_camera_info(msg)
            if self.cam_model is None or (self.cam_model.K.fx, self.cam_model.K.cx, self.cam_model.K.width) != (K.fx, K.cx, K.width):
                self.cam_model = CameraModel(K, self.label_mount)
                self.get_logger().info(f"camera intrinsics: {K.width}x{K.height} fx={K.fx:.0f} fy={K.fy:.0f} cx={K.cx:.0f} cy={K.cy:.0f} "
                                       f"(horizontal field of view {K.hfov_deg():.0f} deg)")
                dist = [abs(float(v)) for v in getattr(msg, "d", [])]
                if dist and max(dist) > 1e-3 and self._throttle("camdist", 3600):
                    self.get_logger().warn("camera_info reports lens distortion: labels.image_topic should be the 'rect' image "
                                           "(rgb/color/rect/image), otherwise boxes drift from the objects towards the edges")
        except Exception as e:
            if self._throttle("caminfo", 10):
                self.get_logger().error(f"camera_info skipped: {e}")

    def camera_poll(self):
        try:
            res = self.worker.take()
            if res is None:
                return
            if self.cam_model is None:
                if self._throttle("nocaminfo", 10):
                    self.get_logger().warn("no camera intrinsics yet (camera_info not received and labels.intrinsics not set)")
                return
            K = self.cam_model.K
            model = self.cam_model if (K.width, K.height) == (res.width, res.height) else CameraModel(K.scaled(res.width, res.height), self.label_mount)
            cfg = self.fuse_cfg
            ratio = self.worker.detector.size / max(res.width, res.height)
            cfg.min_px = 24.0 / ratio  # a rectangle shorter than ~24 px in the detector's input is below what it can find
            now = self._now()
            fused = camera_fusion.fuse(self.tracker.states_at(res.t_img), res.dets, model, cfg)
            self.tracker.apply_camera([(g, c, w) for g, c, w, _ in fused.matches], fused.seen_unmatched, now)
            self.mount_check.add(fused.offsets)
            st = self.cam_stats
            st["frames"] += 1
            st["dets"] += fused.n_dets
            st["in_view"] += fused.n_in_view
            st["matched"] += len(fused.matches)
            st["unseen"] += len(fused.seen_unmatched)
            self.cam_ms += 0.2 * (res.ms - self.cam_ms)
        except Exception as e:
            if self._throttle("campoll", 5):
                self.get_logger().error(f"camera labelling skipped a frame: {e!r}")

    def _status_labels(self, counts):
        log, st = self.get_logger(), self.cam_stats
        if self.worker.error:
            if not self._worker_reported:
                self._worker_reported = True
                log.error(f"camera detector could not start ({self.worker.error}): LiDAR classes only. Check labels.model and the onnxruntime install")
        elif not self.worker.ready.is_set():
            log.info("camera detector: still loading the model (a TensorRT engine is built on the first start, which can take minutes)")
        else:
            if not self._provider_logged:
                self._provider_logged = True
                log.info(f"camera detector ready: onnxruntime providers {getattr(self.worker.detector, 'providers', '?')}, input {getattr(self.worker.detector, 'size', '?')} px"
                         " (if this says only CPUExecutionProvider the GPU is not used)")
            if st["frames"] == 0 and counts.get("camera", 0) > 0 and self._throttle("camidle", 30):
                log.warn("camera images arrive but none has been processed yet: the detector may be too slow for labels.max_fps")
        if st["frames"]:
            dropped = self.worker.dropped
            log.info(f"camera labels: {st['frames']} frames, detector {self.cam_ms:.0f} ms, avg per frame: {st['dets'] / st['frames']:.1f} detections, "
                     f"{st['in_view'] / st['frames']:.1f} LiDAR objects in view, {st['matched'] / st['frames']:.1f} matched, "
                     f"{st['unseen'] / st['frames']:.1f} clearly visible but undetected (frames skipped while busy: {dropped})")
            self.cam_stats = {k: 0 for k in st}
        hint = self.mount_check.suggestion()
        if hint is not None and (abs(hint[0]) > 1.0 or abs(hint[1]) > 1.0) and self._throttle("mounthint", 60):
            r, p, y = self.label_mount.to_list()[3:]
            log.warn(f"camera mount check: detections sit {hint[0]:+.1f} deg (yaw) / {hint[1]:+.1f} deg (pitch) away from where the LiDAR "
                     f"boxes project. If the LiDAR mount is right, try labels.mount pitch={p + hint[1]:.1f}, yaw={y + hint[0]:.1f}")

    # ---------------------------------------------------------------- helpers
    def _choice(self, name, default, allowed, lower=True):
        """A string setting that must be one of `allowed` (case and surrounding spaces ignored unless lower=False)."""
        raw = str(self.P(name, default)).strip()
        value = raw.lower() if lower else raw
        if value not in allowed:
            raise ConfigError(f"{name}: {raw!r} is not valid; use one of: {', '.join(allowed)}")
        return value

    def _num(self, name, default, lo, hi, integer=False):
        """A number setting within lo..hi (a whole number if `integer`). Text, true/false, lists, NaN and inf are refused,
        where a bare float()/int() would crash with a traceback, quietly accept True as 1, or let NaN through."""
        raw = self.P(name, default)
        try:
            ok = (not isinstance(raw, bool) and isinstance(raw, numbers.Real) and math.isfinite(raw)
                  and (not integer or raw == int(raw)) and lo <= raw <= hi)
        except (TypeError, ValueError, OverflowError):
            ok = False
        if not ok:
            fmt = lambda v: str(int(v)) if v == int(v) else f"{v:g}"  # noqa: E731
            raise ConfigError(f"{name}: {_shown(raw)} is not valid; use {'a whole number' if integer else 'a number'} from {fmt(lo)} to {fmt(hi)}")
        return int(raw) if integer else float(raw)

    def _text(self, name, default, empty_ok=False):
        raw = self.P(name, default)
        if not isinstance(raw, str) or (not raw.strip() and not empty_ok):
            raise ConfigError(f"{name}: {_shown(raw)} is not valid; use text" + ("" if empty_ok else " that is not empty"))
        return raw.strip()

    def _topic(self, name, default):
        raw = self._text(name, default)
        if not _TOPIC_RE.fullmatch(raw):
            raise ConfigError(f"{name}: {_shown(raw)} is not a valid ROS topic name (names of letters, digits and _, not starting with a digit, "
                              "joined by single /, no / at the end; e.g. /livox/lidar)")
        return raw

    def _ident(self, name, default):
        raw = self._text(name, default)
        if not _IDENT_RE.fullmatch(raw):
            raise ConfigError(f"{name}: {_shown(raw)} is not valid; a camera name uses letters, digits and _ only, and does not start with a digit")
        return raw

    def _seq(self, name, default, example="[1.0, 2.0]"):
        """A list setting as a Python list (rclpy hands lists over as lists or arrays; a bare number or text is not one)."""
        raw = self.P(name, default)
        if isinstance(raw, (str, bytes, bool, dict, numbers.Number)):
            raise ConfigError(f"{name}: {_shown(raw)} is not valid; use a list, e.g. {example}")
        try:
            return list(raw)
        except TypeError:
            raise ConfigError(f"{name}: {_shown(raw)} is not valid; use a list, e.g. {example}") from None

    def _strings(self, name, default) -> tuple:
        vals = self._seq(name, default, '["bag", "sport"]')
        if not all(isinstance(v, str) for v in vals):
            raise ConfigError(f"{name}: {_shown(vals)} is not valid; use a list of text, e.g. [\"bag\", \"sport\"]")
        return tuple(vals)

    def _origin_settings(self):
        """ws_check_origin, ws_origins, ws_hosts -> (check on, origins, hosts). A bad value is logged as an error naming the setting and never
        stops the node or turns the check off: a bad ws_check_origin leaves it ON, a bad list is ignored, a bad entry is skipped."""
        log = self.get_logger()
        try:
            on = self._flag("ws_check_origin", True)
        except ConfigError as e:
            log.error(f"{e}: the origin check stays ON")
            on = True
        lists = []
        for name, normalise, read in (("ws_origins", normalise_origin, lambda: self._seq("ws_origins", [], '["http://192.168.1.20:8000"]')),
                                      ("ws_hosts", normalise_host, lambda: self._seq("ws_hosts", [], '["bridge.example.org"]'))):
            try:
                vals = read()
            except ConfigError as e:
                log.error(f"{e}: ignoring it")
                vals = []
            good = []
            for v in vals:
                try:
                    norm = normalise(v) if isinstance(v, str) else None
                except Exception:   # whatever the text is, it is a bad entry and never stops the node
                    norm = None
                if norm is None:
                    log.error(f"{name}: {_shown(v)} is not valid; an entry is "
                              + ("a full origin such as \"http://192.168.1.20:8000\" (scheme, host, port; no path)" if name == "ws_origins"
                                 else "a host name or address without port, such as \"bridge.example.org\"") + ": skipped")
                else:
                    good.append(norm)
            lists.append(tuple(dict.fromkeys(good)))
        if "null" in lists[0]:
            log.warn("ws_origins lists \"null\": every file:// page, sandboxed frame and redirected page may read the feed (unsafe)")
        return on, lists[0], lists[1]

    def _mount(self, name, default) -> "core.Mount":
        vals = self._seq(name, default, "[x, y, z, roll, pitch, yaw]")
        if len(vals) != 6 or any(isinstance(v, bool) or not isinstance(v, numbers.Real) or not math.isfinite(v) for v in vals):
            raise ConfigError(f"{name}: {_shown(vals)} is not valid; use 6 numbers [x, y, z, roll, pitch, yaw] (metres and degrees)")
        if any(abs(v) > 1000 for v in vals):
            raise ConfigError(f"{name}: {_shown(vals)} is not valid; each of the 6 numbers must be between -1000 and 1000 (metres and degrees)")
        return core.Mount.from_list(vals)

    def _camera_list(self, name, default) -> list:
        """The `cameras` setting: distinct names of letters, digits and _ (a repeated name would declare its settings twice,
        which real ROS 2 refuses; a single name written without a list counts as one camera)."""
        raw = self.P(name, default)
        if isinstance(raw, str):
            raw = [raw]
        elif isinstance(raw, (bytes, bool, dict, numbers.Number)):
            raise ConfigError(f"{name}: {_shown(raw)} is not valid; use a list of camera names, e.g. [\"zed\"]")
        try:
            vals = list(raw)
        except TypeError:
            raise ConfigError(f"{name}: {_shown(raw)} is not valid; use a list of camera names, e.g. [\"zed\"]") from None
        for v in vals:
            if not isinstance(v, str) or not _IDENT_RE.fullmatch(v):
                raise ConfigError(f"{name}: {_shown(v)} is not valid; a camera name uses letters, digits and _ only, and does not start with a digit")
        return list(dict.fromkeys(vals))

    def _subscribe(self, setting, typ, topic, cb, qos):
        try:
            return self.create_subscription(typ, topic, cb, qos)
        except Exception as e:  # the name looked fine here, but ROS refused it (or the message type)
            raise ConfigError(f"{setting}: could not subscribe to {topic!r}: {type(e).__name__}: {' '.join(str(e).split())}") from e

    def _abort(self):
        """Start-up failed part-way: stop what already runs, so no port or thread is left behind."""
        stops = [self.server.stop, self.destroy_node]
        if getattr(self, "worker", None) is not None:
            stops.insert(0, self.worker.stop)
        for stop in stops:
            try:
                stop()
            except Exception:
                pass

    def _given_settings(self):
        """name -> value of every setting handed to this node (params file or -p), or None if this rclpy cannot list them.
        rclpy keeps them in `_parameter_overrides` (a dict of name -> Parameter); newer versions add a public getter."""
        getter = getattr(self, "get_parameter_overrides", None)
        given = getter() if callable(getter) else getattr(self, "_parameter_overrides", None)
        if not isinstance(given, dict):
            return None
        return {str(k): getattr(v, "value", v) for k, v in given.items()}

    @staticmethod
    def _camera_names(value) -> list[str]:
        """The `cameras` setting as a list of distinct names (a single name written without a list counts as one camera;
        a repeated name would declare its settings twice, which real ROS 2 refuses)."""
        if value is None:
            value = ["zed"]
        elif isinstance(value, str):
            value = [value]
        try:
            return list(dict.fromkeys(str(n) for n in value))
        except TypeError:  # a number or other non-list: the real check, with a message, is _camera_list
            return [str(value)]

    def _flag(self, name, default: bool) -> bool:
        """A true/false setting where a quoted "false" must not count as true (bool("false") is True)."""
        raw = self.P(name, default)
        if isinstance(raw, bool):
            return raw
        if isinstance(raw, str) and raw.strip().lower() in ("true", "false"):
            return raw.strip().lower() == "true"
        raise ConfigError(f"{name}: {_shown(raw)} is not valid; use true or false")

    def _check_setting_names(self, odom_camera_used: bool = False):
        """Report setting names that nothing reads (almost always a typo: ROS 2 would ignore them without a word).
        Logged as errors and the bridge runs on; `strict_settings: true` makes it stop instead."""
        strict = self._flag("strict_settings", False)
        given = self._given_settings()
        if given is None:
            msg = "cannot list the given settings with this rclpy: a misspelt setting name would be ignored without a message"
            if strict:
                raise ConfigError(f"strict_settings: true, but {msg}")
            self.get_logger().warn(msg)
            return
        if not given:
            self.get_logger().warn("no settings were given to this node (av_viz_bridge): running on the built-in defaults. "
                                   "Check --params-file and that the YAML starts with `av_viz_bridge:` / `ros__parameters:`")
        cams = set(self._camera_names(given.get("cameras")))
        if odom_camera_used:
            cams.add(str(given.get("ego.odom_camera", "zed")))
        valid = set(KNOWN_SETTINGS) | {f"camera.{c}.{k}" for c in cams for k in CAMERA_KEYS}
        problems = []
        for name in sorted(given):
            if name in valid or name in ROS_OWN_SETTINGS or name.startswith("qos_overrides."):
                continue
            near = difflib.get_close_matches(name, sorted(valid), n=1, cutoff=0.75)
            parts = name.split(".")
            if len(parts) == 3 and parts[0] == "camera" and parts[2] in CAMERA_KEYS:
                why = f"camera '{parts[1]}' is not listed in `cameras` (listed: {', '.join(sorted(cams))})"
            else:
                why = "no such setting"
            problems.append(f"unknown setting '{name}' ({why}) is ignored" + (f"; did you mean '{near[0]}'?" if near else ""))
        if strict and problems:
            raise ConfigError("; ".join(problems))
        for p in problems:
            self.get_logger().error(p + " (set strict_settings: true to stop the bridge instead)")

    def P(self, name, default):
        """Declare a parameter. dynamic_typing lets the YAML say 10 where the default is 10.0 (values are converted
        below anyway); an empty list in the YAML comes back as None, so fall back to the default."""
        desc = ParameterDescriptor(dynamic_typing=True) if ParameterDescriptor else None
        value = (self.declare_parameter(name, default, desc) if desc else self.declare_parameter(name, default)).value
        return default if value is None else value

    def _now(self) -> float:
        """Monotonic seconds; tests replace it to run on simulated time."""
        return time.monotonic()

    def _throttle(self, key: str, every: float) -> bool:
        now = self._now()
        if now - self._last_log.get(key, -1e9) >= every:
            self._last_log[key] = now
            return True
        return False

    # ---------------------------------------------------------------- callbacks
    def on_cloud(self, msg):
        try:
            data, n = bytes(msg.data), msg.width * msg.height
            xyz = core.cloud_xyz(data, msg.fields, msg.point_step, n, msg.is_bigendian)
            inten = core.cloud_intensity(data, msg.fields, msg.point_step, n, msg.is_bigendian) if self.ground_on else None
            self._take_cloud(xyz, stamp_of(msg, self._now()), lambda: core.cloud_timestamps(data, msg.fields, msg.point_step, n), inten)
        except Exception as e:
            if self._throttle("cloud", 5):
                self.get_logger().error(f"point cloud skipped: {e}")

    def on_livox_custom(self, msg):
        try:
            xyz = np.array([(p.x, p.y, p.z) for p in msg.points], dtype=np.float32).reshape(-1, 3)
            inten = np.array([getattr(p, "reflectivity", 0) for p in msg.points], dtype=np.float32) if self.ground_on else None
            self._take_cloud(xyz, stamp_of(msg, self._now()), lambda: np.array([p.offset_time for p in msg.points], dtype=np.float64), inten)
        except Exception as e:
            if self._throttle("cloud", 5):
                self.get_logger().error(f"Livox CustomMsg skipped: {e}")

    def _take_cloud(self, xyz, stamp, get_timestamps, intensity=None):
        """intensity: per-point reflectivity aligned with xyz (only read when the ground layer is on), or None."""
        t0 = time.perf_counter()
        self.counts["lidar"] += 1
        now = self._now()
        if self.kiss is not None:  # first, so the objects below are tracked with this frame's speed
            try:
                pose = self.kiss.register(xyz, get_timestamps())
                if pose is not None:
                    self.counts["odom"] += 1
                    if not self.ego.update_pose(stamp, pose[0], pose[1], now=now) and self._throttle("odomjump", 5):
                        self.get_logger().warn("odometry sample rejected (non-finite, out of order, or a jump > 60 m/s)")
            except Exception as e:
                if self._throttle("kiss", 5):
                    self.get_logger().error(f"KISS-ICP failed on a frame: {e}")
        if intensity is not None and len(intensity) != len(xyz):
            intensity = None
        p_full, i_full = core.to_ego_with(xyz, intensity, self.lidar_mount, self.max_range, ego_box=self.ego_dims)  # i_full stays aligned with p_full
        if self.ground_on:  # full-density points (before voxel thinning, which would change the intensity statistics)
            try:
                self._ground_update(p_full, i_full, stamp, now)
            except Exception as e:
                self._ground_grid = None
                if self._throttle("ground", 5):
                    self.get_logger().error(f"ground layer skipped a frame: {e!r}")
        dets = lidar_objects.detect(p_full, self.det_cfg) if self.lidar_objects_on else None
        if vehicle_evidence.errors != self._evidence_errors:   # a rule raised: detect() kept the footprint label and went on
            self._evidence_errors = vehicle_evidence.errors
            if self._throttle("evidence", 30):
                self.get_logger().error(f"the vehicle-evidence rules failed on a cluster (the footprint label was kept): {vehicle_evidence.last_error}. "
                                        "Set lidar_objects.vehicle_evidence: false to switch them off")
        if self.structs_on:
            try:
                self._struct_update(p_full, dets, stamp, now)
                if dets and self._struct_suppress:   # a box that is just a piece of a published outline is not tracked (the less invasive choice: the tracker is untouched)
                    dets = [d for d in dets if not self._structs.suppresses(d)]
            except Exception as e:
                self._structs.reset()
                if self._throttle("structures", 5):
                    self.get_logger().error(f"structures layer skipped a frame: {e!r}")
        if self.crowns_on:
            try:
                self._crown_update(p_full, dets, stamp, now)
                if dets and (self._crown_suppress or self._crowns.cfg.suppress_vehicles):   # a per-frame foliage box that lies on a published crown is not tracked (the crown is)
                    dets = [d for d in dets if not ((self._crown_suppress or d.cls not in crowns.FOLIAGE_CLASSES) and self._crowns.suppresses(d))]
                cd = self._crown_dets()
                if cd and self.structs_on and self._struct_suppress:   # a crown on a published building outline is a piece of it (same test as the boxes)
                    cd = [d for d in cd if not self._structs.suppresses(d)]
                dets = (dets or []) + cd
            except Exception as e:
                self._crowns.reset()
                if self._throttle("crowns", 5):
                    self.get_logger().error(f"crowns layer skipped a frame: {e!r}")
        if self.lidar_objects_on:
            if dets and self.veh_evidence:
                if self.structs_on:
                    self._tag_outline_distance(dets)
                self._vet_alt(dets)
            self.tracker.update("lidar", dets, now, self.ego.speed(now), self.ego.yaw_rate(now))
            self._report_tidy_errors()
        p = core.thin(p_full, self.max_points, self.voxel)
        self.points, self.points_t, self._last_ego_pts = core.flatten_points(p), self._now(), p
        if self.ground_period > 0 and self.points_t >= self._ground_next:
            self._ground_next = self.points_t + self.ground_period
            self.ground_check()
        self.cloud_ms += 0.2 * ((time.perf_counter() - t0) * 1000 - self.cloud_ms)

    def _vet_alt(self, dets):
        """A vehicle-class detection carries what it is if it is not a vehicle (Det.aux['alt']: the visible extent, named tree / unknown ...). That is what the
        tracker draws until the vehicle claim is earned, so the same rules that keep boxes off building outlines and crowns apply to it: one that would be
        suppressed is not drawn (alt = None). Never raises."""
        try:
            for d in dets:
                alt = d.aux.get("alt") if d.aux else None
                if alt is None:
                    continue
                a = core.Det(-1, alt[0], alt[1], alt[2], alt[3], alt[4], alt[5], d.h, d.conf, None, noisy=True)
                if (self.structs_on and self._struct_suppress and self._structs.suppresses(a)) or \
                        (self.crowns_on and self._crown_suppress and self._crowns.suppresses(a)):
                    d.aux["alt"] = None
        except Exception:
            pass

    def _tag_outline_distance(self, dets):
        """Gives every vehicle-class detection that has evidence the distance to the nearest published building outline (aux['outline']): a box lying
        on a facade is not shown as a vehicle (bridge_core.VehicleEvidence). Never raises."""
        try:
            for d in dets:
                if d.aux is not None and d.cls in core.Tracker.CLASS_VEHICLES:
                    o = self._structs.outline_distance(d.x, d.y)
                    if o is not None:
                        d.aux["outline"] = round(o, 2)
        except Exception:
            pass

    def on_objects(self, msg, name):
        try:
            self.counts[name] += 1
            dets = core.detections_from_zed(msg, self.cam_mounts[name], **self.zed_cfg)
            now = self._now()
            self.tracker.update(name, dets, now, self.ego.speed(now), self.ego.yaw_rate(now))
        except Exception as e:
            if self._throttle("obj" + name, 5):
                self.get_logger().error(f"objects from '{name}' skipped: {e}")

    def on_odom(self, msg):
        try:
            self.counts["odom"] += 1
            q, p = msg.pose.pose.orientation, msg.pose.pose.position
            now = self._now()
            if not self.ego.update_odom(stamp_of(msg, now), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w), now=now) and self._throttle("odomjump", 5):
                self.get_logger().warn("odometry sample rejected (non-finite, out of order, or a jump > 60 m/s - tracking reset?)")
        except Exception as e:
            if self._throttle("odom", 5):
                self.get_logger().error(f"odometry skipped: {e}")

    # ---------------------------------------------------------------- periodic
    def _report_tidy_errors(self):
        """The tracker's foliage tidy (and the per-message limit) catch their own failures and carry on; this puts the first of them in the log."""
        n = getattr(self.tracker, "tidy_errors", 0)
        if n != self._tidy_errors:
            self._tidy_errors = n
            if self._throttle("tidy", 30):
                self.get_logger().error("the tracker's foliage tidy raised an error" + (" and is switched off (the tracker runs as before)" if not self.tracker.foliage_tidy else "")
                                        + "; set tracker.foliage_tidy: false to switch it off for good")
        g = getattr(self.tracker, "grey_errors", 0)
        if g != getattr(self, "_grey_errors", 0):
            self._grey_errors = g
            if self._throttle("grey", 30):
                self.get_logger().error("the tracker's grey gate raised an error (the message went out whole); set tracker.grey_gate: false to switch it off for good")

    def tick(self):
        try:
            now = self._now()
            speed, yaw_rate = self.ego.speed(now), self.ego.yaw_rate(now)
            objects = self.tracker.snapshot(now, speed, yaw_rate)  # also expires tracks when a sensor goes silent
            self._report_tidy_errors()
            if not self.server.has_clients:
                return
            pts = self.points if now - self.points_t < 0.5 else None
            path = core.predicted_path(speed, yaw_rate) if self.predict_path else []
            msg = core.build_world_state(time.time(), speed, objects, pts, path, self.ego_dims, yaw_rate)
            if self.ground_on:
                self._attach_ground(msg, now)
            if self.structs_on:
                self._attach_structures(msg, now)
            self.server.broadcast(json.dumps(msg, separators=(",", ":"), allow_nan=False))  # NaN would break the browser's JSON.parse
        except Exception as e:
            if self._throttle("tick", 5):
                self.get_logger().error(f"frame dropped: {e!r}")

    def status(self):
        try:
            self._status()
        except Exception as e:
            self.get_logger().error(f"status failed: {e!r}")

    def _status(self):
        c, self.counts = self.counts, {k: 0 for k in self.counts}
        budget = 1000.0 / self.rate
        self.get_logger().info("in the last 5 s: " + ", ".join(f"{k}={v}" for k, v in c.items()) +
                               f" | tracks={len(self.tracker.tracks)} speed={self.ego.speed(self._now()):.1f} m/s "
                               f"cloud processing {self.cloud_ms:.0f} ms/frame (budget {budget:.0f})"
                               + (", of which " + ", ".join(([f"the ground layer {self.ground_ms:.1f} ms"] if self.ground_on else [])
                                                           + ([f"the structures layer {self.structure_ms:.1f} ms"] if self.structs_on else [])
                                                           + ([f"the crowns layer {self.crown_ms:.1f} ms"] if self.crowns_on else []))
                                  if self.ground_on or self.structs_on or self.crowns_on else "")
                               + f" clients={len(self.server.clients)}")
        if self.cloud_ms > 0.8 * budget and self._throttle("slow", 30):
            self.get_logger().warn("point-cloud processing is close to the frame interval: set lidar_objects.enabled: false, "
                                   "raise ego.kiss_voxel, or take odometry from a topic (ego.odom_source: topic)"
                                   + (", or set ground.enabled: false" if self.ground_on else "")
                                   + (", or structures.enabled: false" if self.structs_on else "")
                                   + (", or crowns.enabled: false" if self.crowns_on else ""))
        if self.labels_on:
            self._status_labels(c)
        for k, v in c.items():
            if k == "odom" and self.ego.fixed is not None:
                continue  # the speed is given, no odometry is expected
            if v == 0 and self._throttle("silent" + k, 30):
                hint = {"lidar": "check the Livox driver is running with xfer_format=0 (PointCloud2) and lidar.topic",
                        "odom": "ego speed will read 0: install kiss-icp (pip install 'kiss-icp>=1.3.0'), or set ego.odom_source: topic "
                                "and ego.odom_topic, or ego.fixed_speed",
                        "camera": "check the ZED X One node is running and labels.image_topic (ros2 topic list | grep rect/image)"}.get(
                    k, "check that camera's obj_det topic and that object detection is enabled (object_detection.od_enabled)")
                self.get_logger().warn(f"no messages from '{k}': {hint}")

    def ground_check(self):
        fit = core.fit_ground(self._last_ego_pts)
        if fit is None:
            self.get_logger().warn("ground check: no ground plane found 2-25 m ahead. Either something blocks the view, the "
                                   "vehicle is not on open ground, or lidar.mount is off by more than ~10 deg / ~1 m "
                                   "(check which way the MID-360's +X faces)")
            return
        new = core.suggest_mount(self.lidar_mount, fit)
        n = fit["normal"]
        self.get_logger().info(
            f"ground check: {fit['inliers']} ground points ({fit['frac']:.0%}); ground is {fit['d']:+.2f} m from z=0 and tilted "
            f"{np.degrees(np.arctan2(n[0], n[2])):+.1f} deg (x) / {np.degrees(np.arctan2(n[1], n[2])):+.1f} deg (y). "
            f"If the car is on flat ground, lidar.mount should be {new.to_list()} (x,y,z m; roll,pitch,yaw deg; yaw is not measurable here)")


def main():
    try:
        rclpy.init(args=sys.argv)
    except (KeyboardInterrupt, ExternalShutdownException):
        sys.exit(130)
    except Exception as e:  # e.g. an unparsable --ros-args / -p option
        print(f"av_viz_bridge: cannot start: ROS 2 refused its start-up arguments ({type(e).__name__}: {' '.join(str(e).split())}). "
              "Check --ros-args, -p and --params-file", file=sys.stderr, flush=True)
        sys.exit(2)
    try:
        node = Bridge()
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(130)
    except ConfigError as e:
        print(f"av_viz_bridge: cannot start: {e}", file=sys.stderr, flush=True)
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(2)
    except Exception as e:  # not a setting the bridge recognises (a bug, or a ROS 2 problem): say so, and keep the traceback
        print(f"av_viz_bridge: cannot start: unexpected {type(e).__name__}: {e}  (not a setting error; details below)", file=sys.stderr, flush=True)
        traceback.print_exc()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.server.stop()
        if getattr(node, "worker", None) is not None:
            node.worker.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
