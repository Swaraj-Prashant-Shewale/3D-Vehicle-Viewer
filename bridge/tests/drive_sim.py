"""Simulated drive for the odometry test: a static world (roadside walls, parked cars, a few poles) viewed by the
MID-360 simulator from an ego that moves with a given speed and yaw rate. Prints / returns the sensor-frame frames."""
import math

import numpy as np

from lidar_sim import mid360_frame


def world_boxes():
    boxes = [(60.0, 8.0, 0.0, 120.0, 0.4, 3.0), (60.0, -8.0, 0.0, 120.0, 0.4, 3.0)]  # walls along the road, +-8 m
    for i in range(12):  # parked cars and poles on both sides
        boxes.append((10.0 + 9.0 * i, 5.0 if i % 2 else -5.2, 0.0, 4.6, 1.9, 1.5))
        boxes.append((14.0 + 11.0 * i, -6.8 if i % 2 else 6.6, 0.0, 0.3, 0.3, 3.5))
    boxes += [(110.0, 0.0, 0.0, 0.4, 16.0, 3.0)]  # a cross wall far ahead
    return boxes


def to_ego_frame(boxes, ex, ey, eyaw):
    """World boxes -> boxes expressed in the ego frame at pose (ex, ey, eyaw)."""
    c, s = math.cos(eyaw), math.sin(eyaw)
    out = []
    for cx, cy, yaw, l, w, h in boxes:
        dx, dy = cx - ex, cy - ey
        out.append((c * dx + s * dy, -s * dx + c * dy, yaw - eyaw, l, w, h))
    return out


def drive(mount, speed, yaw_rate, seconds, hz=10, seed=0, start=(0.0, 0.0, 0.0)):
    """Yields (t, true_speed, true_yaw_rate, sensor_frame_points)."""
    boxes = world_boxes()
    x, y, yaw = start
    t, dt = 0.0, 1.0 / hz
    for i in range(int(seconds * hz)):
        yield t, speed, yaw_rate, mid360_frame(to_ego_frame(boxes, x, y, yaw), mount, seed=seed + i)
        x += speed * dt * math.cos(yaw + yaw_rate * dt / 2)
        y += speed * dt * math.sin(yaw + yaw_rate * dt / 2)
        yaw += yaw_rate * dt
        t += dt
