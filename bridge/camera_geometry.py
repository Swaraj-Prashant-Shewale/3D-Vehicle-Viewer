"""Pinhole camera geometry for labelling LiDAR boxes with a camera (numpy only, no ROS).

    ego-frame 3D box  ->  2D bounding rectangle in the image

Frames. The *ego* frame is x forward, y left, z up (metres). The camera *mount* is the pose of the camera's BODY frame in
the ego frame, with the body frame written the ROS way: x forward (out of the lens), y left, z up. The image *optical*
frame is z forward (depth), x right, y down; K is the usual pinhole matrix of the rectified image (distortion is assumed
to be removed already: use the wrapper's `rect` image).

    p_body    = R_mount^T @ (p_ego - t_mount)
    p_optical = (-y_body, -z_body, x_body)
    u = fx * X / Z + cx,   v = fy * Y / Z + cy
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from bridge_core import Mount

NEAR = 0.3  # points closer than this (m, along the optical axis) are treated as behind the camera

_EDGES = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]


@dataclass
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def __post_init__(self):
        vals = (self.fx, self.fy, self.cx, self.cy, self.width, self.height)
        if not all(math.isfinite(float(v)) for v in vals) or self.fx <= 0 or self.fy <= 0 or self.width <= 0 or self.height <= 0:
            raise ValueError(f"bad camera intrinsics {vals}")

    @classmethod
    def from_camera_info(cls, msg) -> "Intrinsics":
        """From a sensor_msgs/CameraInfo (K = row-major 3x3). Uses the full-image K, which is what a rect image matches;
        a ROI/binning is not handled."""
        k = [float(v) for v in msg.k]
        return cls(k[0], k[4], k[2], k[5], int(msg.width), int(msg.height))

    def scaled(self, width: int, height: int) -> "Intrinsics":
        """The same camera at another image size (e.g. the wrapper's pub_downscale_factor)."""
        sx, sy = width / self.width, height / self.height
        return Intrinsics(self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, width, height)

    def hfov_deg(self) -> float:
        return math.degrees(2 * math.atan(self.width / (2 * self.fx)))


def box_corners(x: float, y: float, yaw: float, l: float, w: float, h: float, z0: float = 0.0) -> np.ndarray:
    """8 corners of an upright box in the ego frame: bottom face 0-3 (counter-clockwise from the front-left), top 4-7."""
    c, s = math.cos(yaw), math.sin(yaw)
    fl, fw = l / 2, w / 2
    local = np.array([[fl, fw], [-fl, fw], [-fl, -fw], [fl, -fw]])
    xy = np.c_[x + c * local[:, 0] - s * local[:, 1], y + s * local[:, 0] + c * local[:, 1]]
    return np.vstack([np.c_[xy, np.full(4, z0)], np.c_[xy, np.full(4, z0 + h)]])


@dataclass
class Proj:
    """A box seen by the camera. `raw` is the rectangle around the whole projected box (it can extend past the image);
    `box` is that rectangle clipped to the image; `visible` is clipped area / raw area (1 = fully inside the image)."""
    raw: tuple
    box: tuple
    depth: float  # optical-axis distance of the box centre (m)
    visible: float
    inside: bool  # the box centre falls inside the image

    @property
    def area(self) -> float:
        return max(0.0, self.box[2] - self.box[0]) * max(0.0, self.box[3] - self.box[1])


class CameraModel:
    def __init__(self, K: Intrinsics, mount: Mount):
        self.K = K
        self.mount = mount

    def to_optical(self, p_ego: np.ndarray) -> np.ndarray:
        pb = (np.asarray(p_ego, dtype=float) - self.mount.t) @ self.mount.R  # = R^T (p - t) for row vectors
        return np.c_[-pb[:, 1], -pb[:, 2], pb[:, 0]]

    def project(self, p_ego: np.ndarray):
        """-> (uv Nx2, depth N). Points at or behind the near plane get depth <= NEAR and an undefined uv (nan)."""
        po = self.to_optical(p_ego)
        z = po[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = self.K.fx * po[:, 0] / z + self.K.cx
            v = self.K.fy * po[:, 1] / z + self.K.cy
        uv = np.c_[u, v]
        uv[z <= NEAR] = np.nan
        return uv, z

    def project_box(self, corners: np.ndarray) -> Proj | None:
        """The rectangle a box covers in the image, or None when it is entirely behind the camera or entirely off
        the image. Edges that cross the near plane are clipped to it, so a vehicle passing the camera still gives a
        sensible (large) rectangle instead of garbage."""
        po = self.to_optical(corners)
        pts = [p for p in po if p[2] >= NEAR]
        for a, b in _EDGES:
            za, zb = po[a, 2], po[b, 2]
            if (za >= NEAR) != (zb >= NEAR):
                f = (NEAR - za) / (zb - za)
                pts.append(po[a] + f * (po[b] - po[a]))
        if not pts:
            return None
        pts = np.array(pts)
        u = self.K.fx * pts[:, 0] / pts[:, 2] + self.K.cx
        v = self.K.fy * pts[:, 1] / pts[:, 2] + self.K.cy
        lim = 1e5
        raw = (float(np.clip(u.min(), -lim, lim)), float(np.clip(v.min(), -lim, lim)),
               float(np.clip(u.max(), -lim, lim)), float(np.clip(v.max(), -lim, lim)))
        W, H = self.K.width, self.K.height
        box = (max(raw[0], 0.0), max(raw[1], 0.0), min(raw[2], float(W)), min(raw[3], float(H)))
        if box[2] <= box[0] or box[3] <= box[1]:
            return None
        raw_area = (raw[2] - raw[0]) * (raw[3] - raw[1])
        visible = ((box[2] - box[0]) * (box[3] - box[1])) / raw_area if raw_area > 0 else 0.0
        centre = po[:, :].mean(axis=0)
        uc = self.K.fx * centre[0] / centre[2] + self.K.cx if centre[2] > NEAR else float("nan")
        vc = self.K.fy * centre[1] / centre[2] + self.K.cy if centre[2] > NEAR else float("nan")
        inside = bool(centre[2] > NEAR and 0 <= uc < W and 0 <= vc < H)
        return Proj(raw, box, float(max(centre[2], 0.0)), float(visible), inside)


def iou(a, b) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def overlap_frac(a, b) -> float:
    """Fraction of rectangle a's area that lies inside rectangle b."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    area = (a[2] - a[0]) * (a[3] - a[1])
    return ix * iy / area if area > 0 else 0.0
