"""Minimal world-state feed for the visualiser.

Run:    pip install websockets && python feed_example.py
Open:   http://localhost:8000/?ws=ws://localhost:8765   (serve the folder with `python -m http.server 8000`)

This streams a fake straight-road scene at 10 Hz. To use your real stack, replace
`build_world_state()` with a function that reads your tracker output and returns the same dict.
Conventions (ego frame): x forward, y left, z up, metres, radians.
vx/vy are the object's absolute (over-ground) velocity expressed in ego axes, so a parked car has vx = 0
and the UI subtracts the ego speed itself.
"""
import asyncio
import json
import math
import time

import websockets

HZ = 10
EGO_SPEED = 13.0  # m/s

# fake tracked objects: id, class, start x (ahead of ego), y, own speed along the road
CARS = [
    (1, "car", 28.0, 0.0, 10.0),      # lead vehicle in our lane, slower than us
    (2, "suv", 45.0, 3.6, 14.0),
    (3, "truck", 70.0, -3.6, 9.0),
    (4, "car", -18.0, 3.6, 16.0),     # overtaking from behind
]
DIMS = {"car": (4.6, 1.9, 1.5), "suv": (4.9, 2.0, 1.8), "truck": (8.5, 2.5, 3.3)}


def build_world_state(t: float) -> dict:
    objects = []
    for oid, cls, x0, y, v in CARS:
        x = x0 + (v - EGO_SPEED) * t
        x = (x + 40) % 160 - 40  # wrap so the demo never runs out of traffic
        length, width, height = DIMS[cls]
        objects.append({"id": oid, "cls": cls, "x": round(x, 2), "y": y, "yaw": 0.0,
                        "l": length, "w": width, "h": height, "vx": v, "vy": 0.0})
    lanes = [{"type": "solid" if k in (-1.5, 1.5) else "dashed",
              "pts": [[x, k * 3.6] for x in range(-15, 111, 5)]} for k in (-1.5, -0.5, 0.5, 1.5)]
    return {
        "t": t,
        "ego": {"speed": EGO_SPEED, "steer": 0.0},
        "objects": objects,
        "lanes": lanes,
        "path": [[x, 0.0] for x in range(0, 80, 5)],
        # optional: "points": [x, y, z, x, y, z, ...] decimated LiDAR, "lights": [{"x":..,"y":..,"state":"green"}]
    }


clients = set()


async def handler(ws):
    clients.add(ws)
    try:
        await ws.wait_closed()
    finally:
        clients.discard(ws)


async def main():
    async with websockets.serve(handler, "127.0.0.1", 8765):
        print("feed on ws://localhost:8765 at", HZ, "Hz")
        t0 = time.time()
        while True:
            msg = json.dumps(build_world_state(time.time() - t0))
            websockets.broadcast(clients, msg)
            await asyncio.sleep(1 / HZ)


if __name__ == "__main__":
    asyncio.run(main())
