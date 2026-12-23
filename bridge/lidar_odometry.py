"""LiDAR odometry for the bridge, using KISS-ICP (https://github.com/PRBonn/KISS-ICP, MIT) in-process.

Why: a single ZED X One has no depth or tracking, so ego speed and yaw rate have to come from the MID-360 itself.
KISS-ICP needs only the point cloud (no IMU, no separate ROS node, no second Livox driver mode).

    pip install "kiss-icp>=1.3.0"        # 1.3.0 is the first release with Linux aarch64 (Jetson) wheels

    odo = KissOdometry()
    pose = odo.register(xyz_sensor_frame, per_point_timestamps_or_None)   # -> (position, rotation matrix) or None

The pose is that of the lidar frame relative to where the first scan was taken; EgoEstimator turns successive poses into
a signed forward speed and a yaw rate.
"""
from __future__ import annotations

import numpy as np


class KissOdometry:
    def __init__(self, max_range=50.0, min_range=0.5, voxel_size=0.5, deskew=True, threads=4):
        try:
            from kiss_icp.config import load_config
            from kiss_icp.kiss_icp import KissICP
        except ImportError as e:
            raise ImportError('kiss-icp is not installed: run  pip install "kiss-icp>=1.3.0"') from e
        cfg = load_config(None)  # a bare KISSConfig() leaves mapping.voxel_size unset and fails on the first frame
        cfg.data.max_range = float(max_range)
        cfg.data.min_range = float(min_range)
        cfg.data.deskew = bool(deskew)
        cfg.mapping.voxel_size = float(voxel_size)
        cfg.registration.max_num_threads = int(threads)
        self._odo = KissICP(config=cfg)
        self.frames = 0

    def register(self, xyz: np.ndarray, timestamps: np.ndarray | None = None):
        """xyz: (N, 3) lidar-frame points. timestamps: per-point times (any unit; used for de-skewing) or None."""
        p = np.ascontiguousarray(np.asarray(xyz, dtype=np.float64).reshape(-1, 3))
        p = p[np.isfinite(p).all(axis=1)]
        ts = np.array([], dtype=np.float64) if timestamps is None else np.asarray(timestamps, dtype=np.float64).ravel()
        if len(ts) and len(ts) != len(xyz):
            ts = np.array([], dtype=np.float64)
        elif len(ts):
            ts = ts[np.isfinite(np.asarray(xyz, dtype=np.float64).reshape(-1, 3)).all(axis=1)]
        if len(p) < 100:
            return None  # too few points to register
        self._odo.register_frame(p, ts)
        self.frames += 1
        pose = np.asarray(self._odo.last_pose)
        return pose[:3, 3].copy(), pose[:3, :3].copy()
