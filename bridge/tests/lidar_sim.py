"""Ray-cast simulator of a Livox MID-360: 360 deg x (-7..+52 deg), ~20k returns per 100 ms frame, range noise, 40 m reach.
Boxes are oriented rectangles standing on the ground (z from 0 to h); the ground is the plane z = 0 (optionally sloped).
Returns points in the SENSOR frame, like the real driver, so the whole processing chain is exercised."""
import math

import numpy as np


def ray_boxes(o, d, boxes):
    """o: (3,), d: (N,3) unit rays in the ego frame; boxes: [(cx, cy, yaw, l, w, h[, z0])] (z0 = height of the underside,
    default 0 = standing on the ground). -> nearest hit distance per ray (inf = none)."""
    best = np.full(len(d), np.inf)
    for cx, cy, yaw, l, w, h, *z in boxes:
        z0 = z[0] if z else 0.0
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])  # ego -> box frame
        lo = R @ (o - np.array([cx, cy, 0.0]))
        ld = d @ R.T
        half = np.array([l / 2, w / 2, 0.0])
        mn, mx = np.array([-l / 2, -w / 2, z0]), np.array([l / 2, w / 2, z0 + h])
        with np.errstate(divide="ignore", invalid="ignore"):
            t1, t2 = (mn - lo) / ld, (mx - lo) / ld
        tn = np.nanmax(np.minimum(t1, t2), axis=1)
        tf = np.nanmin(np.maximum(t1, t2), axis=1)
        hit = (tn <= tf) & (tf > 0)
        t = np.where(hit, np.maximum(tn, 0), np.inf)
        best = np.minimum(best, t)
    return best


def mid360_frame(boxes, mount, n=20000, seed=0, max_range=40.0, ground_slope=(0.0, 0.0), noise=0.02):
    rng = np.random.default_rng(seed)
    az = rng.uniform(0, 2 * math.pi, n)
    el = np.radians(rng.uniform(-7, 52, n))
    ds = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1)  # sensor-frame rays
    d = ds @ mount.R.T
    o = mount.t
    t = ray_boxes(o, d, boxes)
    # ground plane z = ax + by
    a, b = ground_slope
    with np.errstate(divide="ignore", invalid="ignore"):
        tg = (a * o[0] + b * o[1] - o[2]) / (d[:, 2] - a * d[:, 0] - b * d[:, 1])
    tg = np.where(tg > 0, tg, np.inf)
    t = np.minimum(t, tg)
    t = t + rng.normal(0, noise, n)
    ok = np.isfinite(t) & (t < max_range)
    pts = ds[ok] * t[ok, None]
    return pts.astype(np.float32)
