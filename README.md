# AV surround-view visualiser

A browser 3D view of the cars, lanes and planned path around your own vehicle. The viewer itself only draws a tracked "world state"; it does no perception. The ROS 2 bridge in `bridge/` does a simple LiDAR-based detection and tracking (Livox MID-360) and can use a camera image to name objects. It names vehicles, people, trees/bushes, poles and solid structures from shape alone (a vehicle label is earned over about 0.5 to 1 s, and trees are drawn as crowns); only the tree-versus-solid split and the new vehicle and crown layers have been measured, on two recordings without vehicles and in simulation, and real vehicles have never been checked ([docs/02-bridge-lidar.md](docs/02-bridge-lidar.md)).

```
LiDAR + camera -> detection -> tracker -> world-state JSON -> this UI
```

## Run it

```
python -m http.server 8000        # in this folder (ES modules need http, not file://)
```
Open <http://localhost:8000/>. With no arguments it runs a built-in simulator (`sim.js`): curved 3-lane road, traffic with cut-ins, a crossing pedestrian, a cyclist, a few buildings and walls beside the road, and a fake LiDAR cloud.

Live data: `?ws=ws://HOST:PORT` connects to a WebSocket that sends one JSON world state per message (10-20 Hz). `feed_example.py` is a working template:

```
pip install websockets
python feed_example.py            # ws://localhost:8765
# then open http://localhost:8000/?ws=ws://localhost:8765
```
Every message is cleaned before it is drawn (see "Bad data" below), so a sender that writes `NaN` or `Infinity` (Python's `json.dumps` does by default) or sends a bad number no longer breaks the picture. Add `&noise=0` (sim only) to turn off the injected jitter and class flicker. `?ws=auto` connects to port 8765 on whichever host served the page (`&wsport=N` for another port).

**Livox MID-360 + ZED cameras on ROS 2:** see [bridge/README.md](bridge/README.md). `bridge/ros2_bridge.py` runs on the Jetson, turns the LiDAR cloud and odometry into this message (a ZED X One image can optionally label the objects), and serves the UI at `http://<jetson>:8000/?ws=auto`.

Keys: drag = orbit, wheel = zoom, `V` = view presets, `P` = point cloud, `G` = ground layer (experimental, see below), `B` = camera video (only with `&video=`), `,` and `.` = video lag in 20 ms steps (only with `&video=`), `U` = km/h / mph, double-click = reset.

Optional side-by-side camera video: add `&video=http://HOST:PORT/path.jpg` (an address that returns the CURRENT camera picture each time it is asked; 204 or 404 = none now). The picture shows in the left half of the page and the 3D view in the right half; `B` hides or shows it, `&video_on=0` starts it hidden. `,` and `.` change the lag the page asks the picture source for (20 ms a press, starting from -0.04 s, the replay tool's default; the request carries `&lag=seconds`), and `&lag=seconds` sets a starting lag. Only http and https addresses are used (others are ignored with a console warning). The page asks for a picture about every 0.1 s, one request at a time, draws each one on a canvas, keeps the last picture until 1 s pass without a new one, and backs off to 2 s between tries while there is none. It is only shown: nothing is fed to the bridge, and the page cannot read the picture's pixels back (a cross-origin canvas, by design). Details: [docs/01-viewer.md](docs/01-viewer.md#side-by-side-camera-video).

## World-state message (ego frame: x forward, y left, z up; metres, radians)

```json
{
  "t":       1712345678.12,
  "ego":     { "speed": 12.4, "steer": 0.02, "length": 4.7, "width": 1.95, "yaw_rate": 0.03 },
  "objects": [{ "id": 17, "cls": "car", "x": 14.2, "y": -3.5, "yaw": 0.01,
                "l": 4.6, "w": 1.9, "h": 1.5, "vx": 11.0, "vy": 0.0 }],
  "lanes":   [ { "type": "dashed", "pts": [[0, 1.8], [10, 1.8], [20, 1.9]] } ],
  "path":    [[0, 0], [10, 0.1], [20, 0.4]],
  "lights":  [{ "x": 40, "y": 4, "state": "red" }],
  "points":  [x, y, z, x, y, z],
  "structures": [{ "id": 3, "h": 6.5, "closed": false, "pts": [[8, 12], [22, 12.1], [35, 12.4]] }]
}
```

- `ego.speed` is m/s. `objects[].vx/vy` are the object's **absolute** velocity written in ego axes (a parked car has `vx = 0`); the UI subtracts the ego speed itself.
- `cls`: car, suv, van, truck, bus, motorcycle, bicycle, pedestrian, cone, and the static things tree, bush, pole, bench, wall, building, fence, barrier, bin, planter, sign, bollard (22 classes; aliases such as `person`, `cyclist`, `lamp_post`, `hedge`, `structure` (= wall), `trash_can` are mapped; anything else draws as a translucent box). The full list with aliases and models is in [docs/01-viewer.md](docs/01-viewer.md#class-names-and-aliases).
- `lanes` entries are either a plain polyline (solid) or `{type: "solid"|"dashed", pts}`.
- `t` (seconds) is sent by the bridge and the examples; the viewer ignores it.
- `ego.yaw_rate` (rad/s, left turn positive) is optional: the viewer uses it to carry objects and structures through a turn between two messages (a value that is not a number, or beyond 10 rad/s, is dropped and counted). Without it, a turning car makes fixed objects and structures slide sideways a little between messages. The bridge sends it; its own value follows a turn about 0.4 s late, so the help is partial.
- `structures` is optional: one entry per building, facade or wall, `{id, h, pts, closed, t?}`: `id` a non-negative integer (one shape per id), `h` the height in metres (0.5 to 60), `pts` the outline as `[x, y]` vertices in the ego frame (2 to 64; 3 to 64 when `closed` is true, which means a ring: the last vertex is not repeated), `closed` true for a footprint and false or missing for an open wall line, `t` the thickness of an open wall in metres (0.05 to 5, default 0.4). At most 64 per message. A bad vertex drops that whole structure, not the vertex. Every message carries the full list: a structure that is missing fades out (unlike `ground`, where missing means "no change"). See "Structures" below.
- `lights`, `points`, `ground` and `ego.length/width` are optional. `points` is a flat array; keep it decimated (the UI caps at 30,000 points; more are cut without a message).
- Send plain numbers. Numeric strings such as `"12"` are not converted: the value counts as bad. Coordinates must be within +-1000 m. `id` must be a non-empty string (up to 128 characters) or a number, and unique in the message. `x` and `y` are required. A size of exactly 0 (the bridge sends it for an unknown size) or a missing size means the class default. Limits for every field: [docs/01-viewer.md](docs/01-viewer.md) and the header of `sanitize.js`.
- Send **tracker output** (stable ids, smoothed pose), not raw detections. The UI adds 60 fps interpolation, class hysteresis and fade-in/out, but it cannot fix an unstable tracker.

## Bad data

Every message goes through `sanitize.js` before it reaches the scene. The rule is to drop the smallest thing that is wrong (one object, one lane point, one field), not the frame.

- Bare `NaN`, `Infinity` and `-Infinity` are not valid JSON. If they are the only reason `JSON.parse` fails, they are replaced and the rest of the message is used; the values that held them are dropped. Any other text that is not JSON is dropped, and so is a message that is not a JSON object. These do not count as data (the status pill does not turn LIVE for them).
- Per field: an object without a usable `id`, `x` or `y` is dropped; a bad `yaw`, size, velocity or `cls` is replaced by a default; a bad lane point splits the lane (no line is drawn across the gap); a path stops at its first bad point; a bad point-cloud point is skipped. A bad `ego.speed` (text, `NaN`, `Infinity`, or beyond 150 m/s) shows `--` on the speed readout. The scene keeps the last good speed for 1 s and then uses 0. A missing or `null` speed is 0 and is not an error.
- Size caps: 200 objects per message (400 live in the viewer, including ones fading out), 64 lanes, 2000 points per lane, 20,000 lane points per message, 2000 path points, 64 lights, 30,000 cloud points, 64 structures per message (128 live in the viewer) with 64 vertices each.
- When anything was dropped, the status pill starts with `DATA ERRORS · ` (for example `DATA ERRORS · LIVE · 10 Hz`) for 1 s. The console gets one warning per kind of problem. Totals are in `window.__viz.world.badTotal` and `badKinds`. A feed that is legitimately above a cap (more than 200 objects) shows the flag all the time.
- The render loop survives an exception: the frame is counted (`world.frameErrors`), the pill shows `VIEWER ERROR · see console` until a frame succeeds, and the next frame still runs. If the camera or its controls end up with NaN, the view is reset.
- Limits that remain: the feed is trusted (no login, no Origin check). The cleaning protects the viewer; it does not make the numbers true. A sender that sends only unusable messages never turns the pill LIVE: it stays on `WAITING` (or shows `NO DATA` if good data came earlier), with the flag. A dropped lane, path or point is silent except for the flag and the counters. `yaw` and `steer` beyond 1000 are refused, not wrapped. Not run on real hardware, and not run in any browser except Chrome 159 headless with software WebGL on Windows.

## Ground layer (experimental)

Optional `ground` field: a grid of cells (default 0.5 m, x -20..20, y -12..12) that the bridge marks paved or grass/soil from the LiDAR's reflectivity. The viewer draws it as a faint tint under the lanes; key `G` hides it, and it disappears 3 s after the last grid. It is **off by default** (`ground.enabled: false` in `bridge/bridge_params.yaml`; `ground.rate_hz` 2.0). Be sceptical: on the author's two recordings the paved-versus-grass call was only about 0.8 balanced accuracy, with low precision for grass and near chance beyond about 16 m. A footpath cannot be told from a road with LiDAR, so it makes no such claim. Format, limits and the full list of caveats: [docs/01-viewer.md](docs/01-viewer.md#ground-layer-experimental). Never run on a real vehicle.

## Structures (buildings and walls as one shape)

Optional `structures` field: instead of a pile of `structure` boxes that pop in and out as the view changes, the bridge builds **one outline per building or facade** from the walls the LiDAR has seen over several frames, and the viewer draws each as one dark-grey prism with a lighter top edge. An open line is the side the LiDAR sees (nothing is invented behind it); a closed footprint is sent only when every wall was seen from outside. A wall must be at least 3.4 m tall (`structures.min_height`) and 5 m long, so hedges, fences and low walls stay boxes. It is **on by default** (`structures.enabled`; `structures.max_range` 40, `structures.suppress` true, all in `bridge/bridge_params.yaml`) and needs the ego motion: without odometry or `ego.fixed_speed` it publishes nothing and says so in the log. The boxes that are pieces of an outline are removed before tracking (`structures.suppress`). A structure in the planned path gets the gap label and the warning colours like any object. There is no key for it, and the simulator sends some. Status: **built, tested on stub ROS and on replays of two recordings (no road vehicles in them), not run on hardware**; the drawing is tested in Node and in headless Chrome with synthetic messages. Be sceptical of the numbers: on those replays, against an offline reference that is itself not ground truth and with thresholds tuned on the same windows, about 87% of the outline length lay on reference walls and about 6% over trees and clutter. Cost on a desktop PC 6 ms a frame on average; the Jetson was not measured. Details, the numbers with their caveats and what to check when it looks wrong: [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#8b-the-structures-layer-building-and-facade-outlines), [docs/01-viewer.md](docs/01-viewer.md#structures-buildings-and-walls-as-one-shape) and [docs/08-troubleshooting.md](docs/08-troubleshooting.md).

## Vehicle labels and tree crowns (on by default)

Two more bridge behaviours are on by default, and the viewer draws their result:

- **A vehicle label is earned.** A LiDAR track is shown as `car`, `suv`, `van`, `truck` or `bus` only after about 0.5 to 1 s of evidence (five checks of one frame, then evidence over time: it moved, it stood still with clear gaps in its returns, or it is fast and flat). Until then the track is shown as the visible part of it (`tree`, `bush`, `structure`, `pole`, `unknown`) or not at all. A camera label that names a vehicle needs no wait. Off switches: `lidar_objects.vehicle_evidence: false`, `lidar_objects.vehicle_evidence_time: false` (`lidar_objects.vehicle_evidence_seconds`, default 0.7, sets the time).
- **Trees and bushes are crowns.** The bridge accumulates foliage returns over time and sends one `tree` or `bush` box per crown (the first crowns appear after about 3 to 5 s; it needs odometry or `ego.fixed_speed`); the tracker also tidies foliage tracks. Off switches: `crowns.enabled: false`, `tracker.foliage_tidy: false` (11 `crowns.*` and 7 `tracker.*` settings in `bridge/bridge_params.yaml`). A bad value never stops the bridge.
- **Grey boxes are earned.** An `unknown` box or a `structure` box under 3 m (a "grey box") is drawn only after it has enough points and has lived long enough (about 0.5 to 1.5 s, half of that in the car's path), and not when it hangs in the air or is a piece of a person, a tree, a facade or a wall. On the replays of two recordings this cut the `unknown` boxes per message from 2.27 to 0.41 and the small `structure` boxes from 4.32 to 0.69. The price: in the simulator a real `unknown` object appeared later (median about 0.7 s, up to about 2.1 s at 20 m beside the road) and a small object within about 1 m of a wall was shown 91% as often. Off: `tracker.grey_gate: false`. To make objects appear sooner: a smaller `tracker.grey_age` (default 1.5 s; some fragments come back, how many was not measured).
- **How the viewer draws a tree or bush:** one bounded crown of uniform scale; a wide box becomes a row of crowns on a fixed lattice (at most 11 per row and 55 in all); no footprint plate under a tree, bush or pole. The gap warning's lead search uses the crowns as drawn. In the simulator `?foliage=clean|messy|off` chooses the trees: `clean` (default) one box per crown, `messy` one box per cluster with a new id every 8 s, `off` none.

**Honest limits.** No real vehicle was ever seen, only simulated ones: a real parked car can be shown as a tree-like or grey piece for up to about 1 s, and some moving vehicles 15 to 20 m away can be missed (simulated recall about 99% for box-shaped vehicles and about 95% for ray-cast car models). The tree reference was LiDAR-only, not ground truth; the thresholds were tuned on two recordings with no held-out set; the grey gate shows a real small `unknown` object later than without it (median about 0.7 s, up to about 2.1 s at 20 m, in the simulator; no real obstacle was ever seen), shows small objects within about 1 m of a wall less often, may hide kerbs, bins and planters, and hides tall boxes on or beside a wall column; about 6% of the tree-box area lay on walls; a tree box can overhang a lane, so the gap label can fire on a tree. Nothing was run on a Jetson or on real ROS 2, and the cost was measured on a desktop PC only. Details: [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#honest-limits-of-the-vehicle-label-and-the-tree-crowns); how to switch them off: [docs/04-configuration.md](docs/04-configuration.md).

## Connecting your real stack

Have your tracker publish the message above over a plain JSON WebSocket. Replace `build_world_state()` in `feed_example.py` with a function that reads your tracker's output.

If you are on ROS 2, use the bridge in `bridge/` (written for a Livox MID-360 and ZED cameras, easy to adapt: the ROS side is one file). `foxglove_bridge` speaks Foxglove's own WebSocket protocol, not plain JSON, so this UI does not read it directly.

## Known simplifications

- Between messages, objects, structures, lanes, path and lights are extrapolated using ego speed and object velocity. Only objects and structures use the optional `ego.yaw_rate`; lanes, path, lights and the point cloud ignore it, so on a sharp turn they can still snap a little when the next message arrives. A drawn object is its extrapolated message position plus a decaying offset, so it no longer trails by `speed / 12` metres (0.25 m at 3 m/s, 1.7 m at 20 m/s) as the old first-order filter did; objects judged fixed to the ground ignore moves under 4 cm ([docs/01-viewer.md](docs/01-viewer.md#how-a-drawn-object-follows-the-feed)).
- Bus, motorcycle, unknown, pole, bollard, wall and building use simple procedural shapes. Cars, SUVs, vans, trucks and cones use the Kenney Car Kit GLB models; tree, bush, bench, fence, bin, barrier, planter and sign use eight models from four Kenney CC0 kits in `models/street/` (a model that fails to load falls back to a procedural shape); pedestrians and bicycles (with a seated rider) use Quaternius models. All are recoloured to grey at load time. The sign is strongly stretched and the bush looks spiky (cosmetic).
- **The ego vehicle is the project owner's go-kart**, not a car: `models/gokart.glb` (1.653 x 1.295 x 0.337 m, 233k triangles, converted from the owner's chassis CAD, see `CREDITS.md` and `tools/stl_to_glb.py`). Only the ego uses it; the other traffic keeps the Kenney models. It is drawn at its **true size** and never stretched to the feed's `ego.length` / `ego.width`, and the lead-gap label is measured from the DRAWN kart's nose (0.827 m ahead of the centre) whatever those two numbers say, so the bridge's 4.7 default does not misplace it. With the bridge, `ego.length` / `ego.width` size the box in which the bridge removes its own LiDAR returns (the self-return filter), so still set them to the kart's real footprint (1.65 and 1.3); that changes what the detector sees, so it is not done in the project (the defaults stay 4.7 x 1.95). If `gokart.glb` is missing or fails to load, the ego is the sedan as before (one console warning); `?ego=sedan` asks for the sedan on purpose. The sedan fallback ignores a feed `ego.length` under 2.5 m or `ego.width` under 1.2 m (the simulator sends 1.65 x 1.3, which would squash it); car-sized numbers still stretch it. To use another vehicle, replace the file: glTF 2.0 GLB in metres, Y up, nose toward +X, one grey material, no emissive (the viewer centres it and puts its lowest point on the ground).
- The bridge's LiDAR objects are smoothed hard so that they do not shake: things it judges fixed to the ground are held in place with no velocity of their own, their published position, heading and size only move when the estimate has moved clearly away (dead zones; a slow mover can lag by up to its dead zone), a fixed box is kept 1.2 s without a detection (more ghosts: 10 to 14% of drawn object-frames before, 16 to 23% after), a slow small box inside a bigger shown box is not shown, and the class needs a clear majority of weighted votes (in the vote model a truck first seen as something else is named later; no real truck has been seen). Measured in an offline replay of windows of two recordings **without vehicles** (position jitter in the ego frame, 90th percentile 22 to 24 cm before, 8 to 12 cm after; heading steps over 30 degrees 63 to 90 before, 3 to 12 after; class changes about halved; tracks created per minute 20 to 23% fewer): the harness that made these numbers is not in the project, nothing was watched on a screen, real vehicles were not checked, and the Jetson timing is not measured ([docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#steadiness-of-lidar-tracks)).
- Any class can be the lead vehicle of the gap warning, on purpose: a wall or bush inside the path corridor can show it too (a tree or bush is judged by the crowns drawn, not by its whole box, but a crown can still reach into the corridor), and so can a structure whose outline comes within 1 m of the planned path.
- Pedestrians and bicycles keep their own proportions: they are scaled uniformly by the detected height (people) or length (bicycles), not stretched to the detector's box.

## Tests

Run one suite at a time: they use fixed ports. None needs ROS. All were run on a Windows PC only.

```
python -m unittest discover -s bridge/tests                  # bridge: 526 runs (522 different tests); needs numpy + websockets; the last full run in one go (on the final code, in a copy with shifted ports: 526 runs, 370 s, 1 skipped); test_crowns.py alone takes about 4 minutes
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/sanitize.test.mjs   # viewer cleaning: 150 tests, about 26 s, no ports
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON tests/viewer_e2e.mjs              # viewer in headless Chrome: 391 assertions in scenarios S0 to S22 (S0 to S20 with `&ego=sedan`, S21 and S22 with the go-kart)
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/viewer_filter.test.mjs  # the object filter cut out of app.js: 10 tests, under 1 s, no ports
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/structures.test.mjs   # the structures drawing arithmetic cut out of app.js: 43 tests, about 2 s, no ports
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/trees.test.mjs   # the tree and bush drawing cut out of app.js, and the simulator's foliage: 20 tests, about 7 s, no ports
```

The last five need Node (run with v24.12.0; older versions not checked). `viewer_e2e.mjs` also needs Chrome or Edge installed (it looks for `C:\Program Files\Google\Chrome\Application\chrome.exe`; `--chrome <path>` chooses another), starts its own static server and uses ports 38901, 38902 and 38909. No npm packages. Details and options: [docs/07-testing.md](docs/07-testing.md).

## Files

- `index.html`, `app.js`: the UI. `sanitize.js`: cleans every message before it is drawn (`app.js` imports it, so copy it along with the other UI files). `sim.js`: the simulator. `feed_example.py`: WebSocket feed template.
- `tests/`: viewer tests, `sanitize.test.mjs`, `structures.test.mjs`, `trees.test.mjs`, `viewer_filter.test.mjs` and `viewer_e2e.mjs` (see "Tests").
- Replay without a car: `bridge/tests/replay_recording.py <export folder>` plays a recorded LiDAR session through the real bridge code (no ROS) and serves the viewer on ports 28000 (UI) and 28765 (WebSocket); `--ground` adds the ground layer; `--video [left|right]` (default `left`; `--video-port`, default 28001) also serves the recording's own camera pictures from 127.0.0.1 only, from its own process (`bridge/tests/replay_video.py`: the picture nearest in time to the replayed moment on a clock that runs on between scans and stops at the last scan when a replay that does not loop ends, however far away while the camera was running, none only before the first or after the last picture, so use `--start` / `--seconds` to stay inside its span; `--video-lag`, default -0.04 s, and `--video-offset`, default 0.0 s, were set from a measurement on the author's two recordings, see [docs/07-testing.md](docs/07-testing.md#replaying-a-recording)) and prints the UI address with `&video=http://127.0.0.1:28001/current.jpg` added. The pictures are only shown. It only reads the recording.
- `bridge/`: ROS 2 bridge for the Livox MID-360 + ZED cameras: `ros2_bridge.py` (the node), `bridge_core.py` (mount, tracker, message), `lidar_objects.py` (LiDAR detector), `vehicle_evidence.py` (the checks of one frame against a vehicle label), `crowns.py` (tree crowns), `ground_surface.py` (experimental ground layer), `structures.py` (building and wall outlines), `lidar_odometry.py` (KISS-ICP), `camera_detector.py`, `camera_fusion.py`, `camera_geometry.py` (camera labels), `fetch_detector.py` (model download), `feed_server.py`, `bridge_params.yaml`, tests and a no-hardware demo.
- `docs/`: the full documentation (start at [DOCUMENTATION.md](DOCUMENTATION.md)).
- `models/`: `gokart.glb` (the ego go-kart, from the owner's CAD; `tools/stl_to_glb.py` makes it); Kenney Car Kit GLBs + `Textures/colormap.png` + licence; Quaternius `pedestrian.glb`, `rider.glb`, `bicycle.glb`; `models/street/`: eight Kenney CC0 models (tree, bush, bench, fence, bin, barrier, planter, sign) with their kit licences. `vendor/`: three.js r160, OrbitControls, GLTFLoader and BufferGeometryUtils.
- See [CREDITS.md](CREDITS.md) for third-party code, assets and references.
