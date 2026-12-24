# AV surround-view visualiser: documentation

This is the entry point. It says what exists, how much of it is proven, what is left, and how to run and deploy it. The detail is in the nine files in [docs/](docs/README.md); this page links to the right one for each topic.

This project is not affiliated with Tesla and uses no Tesla branding. It is a display for development. It is not a safety system and must not be used for driving decisions.

## 1. What this is

```
Livox MID-360 LiDAR ──► ROS 2 bridge (on the Jetson) ──► JSON over WebSocket ──► browser viewer
ZED X One image ──────► (labels the LiDAR boxes)            port 8765            (Three.js, port 8000)
```

- **The viewer** (`index.html`, `app.js`, `sanitize.js`, `sim.js`, `models/`, `vendor/`) draws a "world state": your car, the cars, people and cyclists around it, static things the LiDAR detector can name (trees, bushes, poles, walls, and a few more; 22 classes in all), a predicted path, an optional point cloud, optional building and wall outlines (one grey prism per building or facade, `structures`), trees and bushes drawn as bounded crowns (one crown, or a row of crowns for a wide box, with no footprint plate), and an optional experimental paved/grass ground tint. It runs on its own with a built-in simulator. `sanitize.js` cleans every message before it is drawn: bad numbers are dropped or replaced and counted, and the status pill says `DATA ERRORS` when that happens. `app.js` imports it, so any copy of the viewer needs it too.
- **The bridge** (`bridge/`) runs on the Jetson. It reads the LiDAR cloud, finds objects in it, tracks them, estimates your speed, builds one outline per building or wall from the tall walls it has seen over several frames, gives a vehicle label only after the track has earned it (about 0.5 to 1 s), builds one box per tree crown from foliage accumulated over time, and sends the viewer one JSON message about ten times a second. It also serves the viewer's files, so one command on the Jetson is enough. A camera image can optionally name the objects (car, person, bicycle).
- **The camera is only a labeller.** Only one image of the stereo pair reaches ROS as a mono image, so it gives no depth. The LiDAR gives all the geometry.

Read [docs/00-overview.md](docs/00-overview.md) for the architecture, coordinate frames, file map and licences.

## 2. Where things stand

**Nothing has run on real hardware.** No Jetson, no real ROS 2, no real Livox MID-360, no real ZED camera. Everything below was checked on a Windows PC with simulated sensors, stand-in ROS modules, and one photo run through the real camera models.

| What | State |
|---|---|
| Viewer: rendering, controls, smoothing, simulator, models | Finished. Seen in headless Chrome. 22 classes; the static ones use eight Kenney CC0 models in `models/street/` or procedural shapes (the sign is strongly stretched and the bush looks spiky; cosmetic). Any class can be the lead vehicle of the gap warning, on purpose. The ego vehicle is the project owner's go-kart (`models/gokart.glb`, drawn at its true size 1.653 x 1.295 x 0.337 m; the sedan if the file is missing; see [Viewer](docs/01-viewer.md); limits in [Status](docs/06-status-and-roadmap.md)). |
| Viewer: side-by-side camera video (`?video=<address>`, keys `B`, `,` and `.`) | Written and tested in headless Chrome (scenario S18). Shows a camera picture next to the 3D view (drawn on a canvas, last picture kept up to 1 s); it is only shown, never fed to the bridge. The replay tool can serve a recording's own pictures for it (`--video`, from its own process; lag -0.04 s and offset 0.0 s set from a hand measurement on two recordings). Not run with a live camera, whose own delays were not measured. See [docs/01-viewer.md](docs/01-viewer.md#side-by-side-camera-video). |
| Viewer: experimental ground layer (`G` key, optional `ground` field) | Written and tested with synthetic grids in headless Chrome. Off by default in the bridge (`ground.enabled`). The paved/grass call was only about 0.8 balanced accuracy on the author's two recordings and a footpath cannot be told from a road. Never run on a real vehicle. See [docs/01-viewer.md](docs/01-viewer.md#ground-layer-experimental). |
| Structures (building and wall outlines: `bridge/structures.py`, the optional `structures` field, the viewer's prisms; on by default) | **Built, tested on stub ROS and on replays of two recordings, not run on hardware.** The bridge side has 64 unit tests (48 in `test_structures.py`, 16 in `StructuresLayerTest`) and was measured on six windows of two recordings with no road vehicles, against an offline reference that is not ground truth and with thresholds tuned on the same windows (about 87% of the outline length on reference walls, about 6% over trees and clutter; 6 ms a frame on a desktop PC, Jetson not measured). The viewer side has 43 Node tests and 45 assertions in headless Chrome. Needs the ego motion (no odometry: nothing is published). It removes the boxes that are pieces of an outline, which can include a car parked against a wall; no vehicle was in the recordings (the removal is silent: no log line). Rings are seen in the simulator only. See [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#8b-the-structures-layer-building-and-facade-outlines) and [docs/01-viewer.md](docs/01-viewer.md#structures-buildings-and-walls-as-one-shape). |
| Viewer: input cleaning (`sanitize.js`), render-loop and camera self-repair | Written and tested on the PC: 150 unit tests, 43 tests of the structures drawing, 20 tests of the tree drawing, 10 tests of the object filter and 391 assertions in headless Chrome (scenarios S0 to S22, run on the final code) (see [section 4.5](#45-run-the-tests)). Only Chrome 159 headless with software WebGL was used, on Windows. Not run on the Jetson or in other browsers. The real WebSocket path was seen once with the bridge demo (pill `LIVE · 9 Hz`, no bad values, no console errors). |
| Message format and WebSocket feed (`feed_example.py`, `bridge/feed_server.py`) | Finished and tested. |
| Bridge: LiDAR ingest, mounting, ground check, object detector, tracker, path arc | Written and tested against a simulated MID-360 and stub ROS. Never saw a real scan. |
| Bridge: vehicle gate and object kinds (tree, bush, pole, structure) in the detector | A vehicle-shaped cluster must pass a gate (not too tall, not floating, not too low, not a stub) to be called a car, SUV, van, truck or bus. Set on replays of two real recordings that contain **no vehicles** (false truck boxes fell by about 90% on one); **real vehicles were never checked**, only the simulator. Only foliage versus solid was measured (about 0.8 balanced accuracy, against camera-segmentation pseudo-labels); tree versus bush, pole, bench and cones were not. See [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#8-the-lidar-object-detector). |
| Bridge: vehicle evidence (`bridge/vehicle_evidence.py`, `VehicleEvidence` in `bridge_core.py`; on by default) | **Built, tested on stub ROS, a simulator and replays of two recordings with no vehicles; no real vehicle ever seen.** A vehicle label is earned over about 0.5 to 1 s: five checks of one frame, then evidence over time (it moved, it stood still with clear gaps, or it is fast and flat). Until it is earned the track is shown as the visible part or not at all. 21 + 64 unit tests. Simulated recall about 99% (box-shaped) and 95% (ray-cast car models); some moving vehicles 15 to 20 m away can be missed. See [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#honest-limits-of-the-vehicle-label-and-the-tree-crowns). |
| Bridge: tree crowns and the tracker's foliage tidy (`bridge/crowns.py`, `crowns.*`, `tracker.foliage_*`; on by default) | **Built, tested on ray-cast scenes and synthetic input (39 + 21 unit tests) and replays of two recordings; not run on hardware.** Foliage returns are accumulated into a crown map and sent as one `tree` or `bush` box per crown; the first crowns appear after about 3 to 5 s and need the ego motion. The reference is LiDAR-only, about 6% of the tree-box area lay on walls, and a tree box can overhang a lane. The tidy and the evidence over time are project-specific designs with no published algorithm. |
| Viewer: trees and bushes as crowns (`app.js`, `sim.js` foliage, `?foliage=clean\|messy\|off`) | **Written and tested in Node (20 tests, `tests/trees.test.mjs`) and headless Chrome (scenario S20).** One bounded uniform-scale crown, or a row of crowns on a fixed lattice for a wide box (at most 11 per row and 55 in all); no footprint plate under a tree, bush or pole. The simulator's `foliage` switch is for the built-in simulator only. See [docs/01-viewer.md](docs/01-viewer.md). |
| Bridge: experimental ground layer (`ground.enabled`, off by default) | Paved versus grass from the LiDAR reflectivity, about 0.8 balanced accuracy on cells in two recordings, near chance beyond about 16 m, cannot tell a footpath from a road. Jetson cost not measured. See [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#8a-the-ground-layer-experimental). |
| Bridge: steadier LiDAR tracks (the tracker holds fixed things in place, damps jitter, votes on the class, hides a slow box inside a bigger one and publishes through dead zones) | Measured in two rounds of offline replays of recordings without vehicles (round two: three windows of two recordings; position jitter, heading flips, class changes and tracks per minute all fell by a fifth to nine tenths; details in [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#steadiness-of-lidar-tracks)). The price: more ghost boxes (10 to 14% of drawn object-frames before, 16 to 23% after), slow movers lag by up to a dead zone, a truck first seen as something else is named later. The measuring harness is not in the project. Real vehicles never checked. |
| Bridge: grey gate (`tracker.grey_gate`, `tracker.grey_age`; on by default) | **Built, tested on stub ROS, synthetic detections, simulated clusters and replays of two recordings; not run on hardware.** An `unknown` box or a small `structure` box is drawn only when it has earned it (points, age, not hanging, not a piece of a person, tree, outline or wall). On the replays the `unknown` boxes per message fell from 2.27 to 0.41 and the small `structure` boxes from 4.32 to 0.69; in the simulator a real obstacle appears later (median about 0.7 s, up to about 2.1 s at 20 m beside the road). Off: `tracker.grey_gate: false`; sooner: a smaller `tracker.grey_age`. See [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#the-grey-gate). |
| Bridge: ego speed from KISS-ICP or an odometry topic | Written. The KISS-ICP test is skipped on the PC (not installed), so that path has never run. |
| Camera labels (YOLOX through onnxruntime, fusion, mount check) | Written and tested with a stand-in detector. The real models ran on one photo only. No GPU or TensorRT run. |
| Lane lines, traffic lights, steering angle from the bridge | **Not done.** The viewer can draw lanes and lights; the bridge always sends `lanes: []` and never sends `lights`. |
| Launch file, service file, `package.xml` | **Not done.** Templates are in [docs/05-deployment.md](docs/05-deployment.md), untested. |
| Login or encryption on the feed | **Not done.** Anyone who can reach the ports can watch. |

Counting the components in [docs/06-status-and-roadmap.md](docs/06-status-and-roadmap.md): 56 components, of which 18 are done and tested (no hardware needed), 26 are done in simulation only (or tried by hand on recordings), 12 are not done, and **0 are verified on real hardware**. A percentage would mislead, so there is none: "done" here means done in code and simulation, and what is left is mostly bring-up and tuning on the real car.

Automated tests: 569 Python test runs for the bridge (4 of the tests run twice). The whole suite was run in one go on the final code (`python -B -m unittest discover -s tests` from `bridge/`, in the project folder with the original test ports (nothing else was using them)): `Ran 569 tests`, `OK (skipped=1)`; the one skipped test needs `kiss-icp`. The Python suites use fixed ports, see below. For the viewer there are 150 Node tests (`tests/sanitize.test.mjs`, about 26 s, all passed), 43 Node tests of the structures drawing (`tests/structures.test.mjs`, about 2 s, all passed), 20 Node tests of the tree and bush drawing and the simulator's foliage (`tests/trees.test.mjs`, about 7 s, all passed), 10 Node tests of the object filter (`tests/viewer_filter.test.mjs`, under 1 s, all passed) and an end-to-end script with 391 assertions in scenarios S0 to S22 in headless Chrome (`tests/viewer_e2e.mjs`; all passed in its last run, on the final code; S0 to S20 deliberately load the page with `&ego=sedan`, because software WebGL draws the 233k-triangle go-kart at about 6 frames/s, and S21 and S22 use the kart; these are assertions, not tests). The numbers for how much steadier the LiDAR tracks and the drawn objects are come from an offline measuring harness that is not in the project (see [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#steadiness-of-lidar-tracks)). All of them ran on the Windows PC only; none needs ROS. See [docs/07-testing.md](docs/07-testing.md).

### Honest limits of the vehicle label and the tree crowns

The vehicle evidence, the tree crowns, the tracker's foliage tidy and the grey gate are all **on by default**. Off switches: `lidar_objects.vehicle_evidence: false` (no evidence at all), `lidar_objects.vehicle_evidence_time: false` (only the checks of one frame), `crowns.enabled: false`, `tracker.foliage_tidy: false`, `tracker.grey_gate: false`. What is not known:

- **No real vehicle was ever seen, only simulated ones.** The thresholds were set on two recordings that contain no road vehicle, and checked on simulated boxes and ray-cast car models.
- **A real parked car can be shown as a tree-like or grey piece for up to about 1 s** before it earns its vehicle label (about 0.5 to 1 s by design; `lidar_objects.vehicle_evidence_seconds`, default 0.7). Until then the track is shown as the visible part of it (`tree`, `bush`, `structure`, `pole`, `unknown`) or not at all. A car beside a wall, under a canopy or on a published building outline can stay that way longer, or be lost as a box.
- **The grey gate hides real small things for a while, and some for good.** `tracker.grey_gate` (on by default; off switch `tracker.grey_gate: false`) draws an `unknown` box or a small `structure` box only after it has earned it. In the simulator a real `unknown` object appeared a median 0.7 s later than without the gate (up to about 2.1 s at 20 m beside the road), a post at 14 m appeared later still, and small objects within about 1 m of a wall were shown about 9% less often; a tall box on or beside a tall wall column stays hidden, and kerbs, bins and planters may be taken for fragments. The thresholds were tuned on two recordings with no held-out set, and no real obstacle on a road was ever seen. A smaller `tracker.grey_age` (default 1.5 s) shows objects sooner and lets more fragments through; that was not measured.
- **Some moving vehicles 15 to 20 m away can be missed.** In the simulation the vehicle class was found near the true position in about 99% of the frames for box-shaped vehicles and about 95% for ray-cast car models. These figures are from an evaluation tool that is not part of the project and are not repeated by a test.
- **The tree reference is LiDAR-only, not ground truth.** It was built from the same two recordings' scans and odometry; it is itself a tuned detector with errors in both directions.
- **Thresholds were tuned on two recordings, with no held-out set.** Every figure for the evidence, the crowns, the tidy and the grey gate is in-sample.
- **Trees on walls are about 6% of the tree-box area** of the reference, because a rough facade scatters like foliage. **A tree box can overhang a lane** (up to 5 m on a side), so the gap label and the warning colour can fire on a tree beside the lane.
- **The crowns appear after about 3 to 5 s** of driving and need odometry or `ego.fixed_speed`.
- **Nothing was run on the Jetson or on real ROS 2**, and the cost of these layers was measured on a desktop PC only (no figure is quoted here).

The same list, with the numbers and the settings, is in [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md#honest-limits-of-the-vehicle-label-and-the-tree-crowns).

## 3. What is left

Estimates are my guesses in working days of one person who knows ROS 2. They are not measurements. Full list with reasons and methods: [docs/06-status-and-roadmap.md](docs/06-status-and-roadmap.md#what-is-left-in-priority-order).

**Priority 1: get it running on the real Jetson** (about 2 to 5 weeks in total)

1. Run the unit tests on the Jetson (0.25 to 0.5 day).
2. Bring up the Livox driver and confirm the cloud arrives (0.5 to 1 day).
3. Measure the sensor mount and run the ground check (0.5 day).
4. Validate ego speed against a reference on the real vehicle (1 to 3 days).
5. Bring up the ZED X One image topics (0.5 to 1 day).
6. Get the camera model running on the Jetson GPU, or accept the CPU (0.5 to 2 days; the GPU wheel is unverified).
7. Record real data and tune the LiDAR detector. Its thresholds are code constants today and need exposing first (3 to 7 days).
8. Tune the camera labels on real video (1 to 3 days).

**Priority 2: make it safe to leave running**

9. A "sensor lost" indicator in the viewer (today a dead LiDAR looks like an empty road) (1 to 2 days).
10. Launch file or service, and a `requirements.txt` (0.5 to 1 day).
11. Network security: the browser Origin check is done (tested with stubs only); still open: bind to localhost or firewall the ports, and a login or TLS if needed (0.5 to 1 day was the estimate for the whole item and was not redone).
12. Make the tests use free ports instead of fixed ones (0.5 to 1 day). The viewer end-to-end script has fixed ports too (38901, 38902, 38909).

**Priority 3: features the viewer supports and the bridge lacks** (optional)

13. Lanes (10 to 20 days via camera lane detection, or leave them out).
14. Traffic lights (5 to 15 days, or leave them out).
15. Better classes (10 to 30 days, unproven for this sensor).
16. Tracking through short occlusions (1 to 3 days).
17. Yaw rate in the viewer's other extrapolations: `ego.yaw_rate` is already sent and used for objects and for the structure outlines, but lanes, path, lights and the point cloud still ignore it, and the bridge's yaw-rate estimate lags a turn (about 0.4 s on the replayed recordings, with about 5 Hz odometry; live lag not measured) (0.5 day for the viewer part, a guess).

## 4. How to implement it

### 4.1 Try the viewer on a PC (two minutes)

```
python -m http.server 8000        # in the project folder
```

Open <http://localhost:8000/>. It runs the built-in simulator. If you copy the viewer to another machine, copy `sanitize.js` with `index.html`, `app.js`, `sim.js`, `vendor/` and `models/`; without it the page does not start. Keys: drag = orbit, wheel = zoom, `V` = view presets, `P` = point cloud, `G` = ground layer (only shows when a feed sends one), `B` = camera video (only with `&video=<address of the current camera picture>`), `,` and `.` = video lag in 20 ms steps (only with a video panel), `U` = km/h or mph, double-click = reset. Details: [docs/01-viewer.md](docs/01-viewer.md). To see the bridge's output on a recorded LiDAR session (no ROS), `bridge/tests/replay_recording.py <export folder>` plays it through the real bridge code and serves the viewer on ports 28000 and 28765; `--ground` adds the ground layer.

### 4.2 Try the whole bridge without hardware

```
python -B bridge/tests/demo_fake_sensors.py                 # LiDAR only, fake sensors
python -B bridge/tests/demo_fake_sensors.py --with-camera   # plus fake pictures and a stand-in detector
```

Then open `http://127.0.0.1:28000/?ws=auto&wsport=28765`. It needs `numpy` and `websockets`, not ROS. This is the way to see the bridge's output before the sensors are connected. Options and what each demo shows: [docs/07-testing.md](docs/07-testing.md).

### 4.3 Feed the viewer from your own tracker (no ROS needed)

Publish one JSON message per tick over a WebSocket in the format in [docs/01-viewer.md](docs/01-viewer.md#world-state-message-schema) (ego frame: x forward, y left, z up, metres). `feed_example.py` is a working template; replace `build_world_state()`. Open `http://localhost:8000/?ws=ws://HOST:PORT`. The viewer cleans each message: a bare `NaN` or `Infinity` (Python's `json.dumps` writes them by default) no longer blanks the frame, and a bad number drops only the field or object it is in. Numeric strings such as `"12"` are not converted; they count as bad values. The limits per field are in [docs/01-viewer.md](docs/01-viewer.md). The template uses `websockets.broadcast`, which the Jetson's apt package (version 9) probably lacks, so use `pip install websockets` there.

### 4.4 Use the ROS 2 bridge

The bridge is `bridge/ros2_bridge.py`. All its settings are in `bridge/bridge_params.yaml`, listed in full in [docs/04-configuration.md](docs/04-configuration.md). The first four to change are:

1. `lidar.mount`: where the LiDAR sits relative to the origin (the ground point under the cameras). The shipped values are guesses; the ground check refines height, roll and pitch.
2. `ego.length` and `ego.width`: your vehicle's size (they size the bridge's self-return filter; the viewer draws the go-kart at its own size and measures the lead gap from its nose).
3. `ego.odom_source`: `kiss_icp` (default, needs `pip install "kiss-icp>=1.3.0"`), `topic`, or a fixed speed with `ego.fixed_speed` for tests.
4. `ws_host`: `0.0.0.0` lets anyone on the network watch; use `127.0.0.1` for a screen on the Jetson itself. Keep `ws_check_origin: true` (the default): it refuses other web pages in a browser, not scripts. If your viewer is refused, add its origin to `ws_origins` or the name to `ws_hosts`. A host name with a domain suffix, such as `jetson.lan` (a router's name), is refused until it is listed in `ws_hosts`.

Every setting is checked when the bridge reads it. A bad *value* stops the bridge at start: it prints one line, `av_viz_bridge: cannot start: <setting>: <value> is not valid; use <what>` (for example `rate_hz: 'fast' is not valid; use a number from 0.1 to 1000`), and exits with code 2. This covers the four word settings (`ego.odom_source`, `ego.odom_frame`, `lidar.msg_type`, `zed.velocity_source`), every number (with its allowed range), every true/false flag, every mount list (6 numbers, each between -1000 and 1000), topic names (ROS naming rules), camera names (letters, digits and `_`, so no hyphen), and the text settings `ws_host` and `ui_dir` (not empty). Accepted: a whole number where a decimal is wanted (`rate_hz: 10`), a whole-valued decimal where a whole number is wanted (`lidar.max_points: 8000.0`), and a flag written as true/false or the text `"true"`/`"false"` in any case. Refused: numbers written as text (`"8765"`), `1`/`0` for a flag, NaN, infinity, and a bare number or text where a list goes. This is stricter than the first version, which converted with `float()`, `int()` and `bool()`. The full table of ranges is in [docs/04-configuration.md](docs/04-configuration.md) and in [bridge/README.md](bridge/README.md). A setting is checked where it is used, so for example the `ego.kiss_*` values are only checked when KISS-ICP will run and `zed.min_confidence`, `zed.drop_classes`, `cameras` and `camera.<name>.*` only with `zed.objects_enabled: true`. The exception: `ws_check_origin`, `ws_origins` and `ws_hosts` never stop the bridge: a bad value is logged as an error and skipped, and the Origin check stays on.

Ports and the rest of start-up: a port that cannot be opened (`ws_port` or `ui_port` already in use) gives a one-line message with the operating system's own text (for `ws_port`: `WebSocket server could not start on <host>:<port>: <text>. Is another program using port <port>? Change ws_port`) and exit code 2. A `ws_host` that is not an address of this machine says so. `ws_port` must be a whole number from 1 to 65535 (0 is not accepted), `ui_port` from 0 to 65535 (0 = no built-in UI), and `ui_port` may not equal `ws_port` (other than `ui_port: 0`). `strict_settings` itself must be a real `true` or `false`. If the `ui_dir` has no `index.html` (and `ui_port` is not 0) the bridge only warns that the built-in UI will answer 404; the WebSocket feed is not affected. If start-up fails after the servers were started, the bridge stops the servers, the camera-label thread and the node, so no port or thread is left behind. An error that is not a setting error (a bug, say) prints `cannot start: unexpected <Type>: <message>  (not a setting error; details below)` and the Python traceback, with exit code 1. A refused ROS 2 start-up argument or node is reported in one line (exit code 2). Ctrl-C during start-up is a quiet exit with code 130. All of this was run against the stub ROS modules only; which exception types real ROS 2 raises for these refusals is not verified.

More groups do not stop the bridge on a bad value, because the layers are optional. The newest: the `crowns.*` settings (a bad `crowns.enabled` leaves the crowns layer off; any other bad value uses its default), the `tracker.*` settings (a bad `tracker.foliage_tidy` leaves the tidy off, a bad `tracker.grey_gate` leaves the grey gate ON) and the `lidar_objects.vehicle_evidence*` settings (a bad flag uses true, a bad `vehicle_evidence_seconds` uses 0.7). The older ones: the `ground.*` settings (a bad `ground.enabled` leaves the layer off, a bad `ground.rate_hz` uses 2.0) and the `structures.*` settings (a bad `structures.enabled` leaves the layer off; a bad `structures.max_range`, `structures.min_height` or `structures.suppress` uses its default, 40, 3.4 and true), each with an error line in the log.

The `labels.*` settings other than `labels.enabled` are an exception too: a bad value there turns camera labels off (logged as `camera labels are off: <setting>: ...`) and the bridge runs on the LiDAR classes. A bad `labels.intrinsics` is logged and ignored. `labels.unconfirmed` and `labels.miss_limit` fall back to `keep` and `8` with an error line (only when `labels.enabled` is true). If KISS-ICP is installed but fails to start, the bridge logs the error and runs with the ego speed at 0.

A mistyped setting *name* (for example `ego.odom_sorce`) is logged at start as an error with a "did you mean" suggestion, and the bridge carries on without that setting. Set `strict_settings: true` to make it stop with exit code 2 instead. Limits: this check reads a private list inside `rclpy` (Humble is believed to have no public way to read it), and it has only been tried against the stub ROS modules, never on real ROS 2. If `rclpy` cannot give the list, the bridge logs one warning and skips the check, unless `strict_settings` is true, in which case it stops with exit code 2 (a check that cannot run should not pass silently). A YAML written under the wrong node name is noticed only through one warning at start, ``no settings were given to this node (av_viz_bridge): running on the built-in defaults. Check --params-file and that the YAML starts with `av_viz_bridge:` / `ros__parameters:` ``; the node name applies to the whole file, so all settings arrive or none do, and a `/**` wildcard section works too. The bridge then runs on its built-in defaults. A value can be inside its range and still wrong for your car (the ground check catches some of this), so also check the start-up line `lidar=... ego_source=...`.

### 4.5 Run the tests

From the project folder, one suite at a time (they use fixed ports):

```
python -m unittest discover -s bridge/tests                                          # bridge: 569 runs; 1 skipped in the last full run (all 569)
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/sanitize.test.mjs  # viewer cleaning: 150 tests, about 26 s, no ports
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/structures.test.mjs  # viewer structures arithmetic: 43 tests, about 2 s, no ports
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/viewer_filter.test.mjs  # viewer object filter: 10 tests, under 1 s, no ports
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/trees.test.mjs      # viewer tree and bush drawing, simulator foliage: 20 tests, about 7 s, no ports
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON tests/viewer_e2e.mjs             # viewer in headless Chrome: 391 assertions, scenarios S0 to S22
```

The Python tests need `numpy` and `websockets`, not ROS. The five Node scripts need no npm packages (run with Node v24.12.0; older versions not checked). The end-to-end script needs Chrome or Edge installed, starts its own static server and uses ports 38901, 38902 and 38909. Options (`--chrome`, `--only S8,S12`, `--shot`) and what each scenario covers: [docs/07-testing.md](docs/07-testing.md). The bridge tests use ports 38765 to 38849 plus 38770, 38772, 38773, 38774 and 38071.

## 5. How to deploy it on the Jetson

The full runbook with every command, expected log lines and a tick-box acceptance list is [docs/05-deployment.md](docs/05-deployment.md). The order is:

1. **Prerequisites.** Jetson with JetPack 6 (Ubuntu 22.04), ROS 2 Humble, the MID-360 on its own Ethernet link, a browser device.
2. **Network.** Give the Jetson a static address on the LiDAR's subnet, set the LiDAR and host addresses in the Livox driver's config.
3. **Livox driver.** Build `livox_ros_driver2` for Humble and launch it with `xfer_format = 0` (PointCloud2). Check with `ros2 topic hz /livox/lidar`. The deployment guide says the upstream launch files set it inside the file (read as text, not run), so you edit or copy one.
4. **Python packages.** A virtual environment that can see the system packages, with `numpy<2`, `websockets` and `kiss-icp>=1.3.0`; optional `scipy`, and `onnxruntime` for camera labels.
5. **Copy the project** to the Jetson (all of it: the bridge serves `index.html`, `app.js`, `sanitize.js`, `sim.js`, `vendor/` and `models/`) and start the bridge in a shell where ROS is sourced:
   ```
   python3 bridge/ros2_bridge.py --ros-args --params-file bridge/bridge_params.yaml
   ```
   Open `http://<jetson-ip>:8000/?ws=auto` from another machine. The log prints the literal `<this-host>`; use the real address.
6. **Calibrate.** Park on flat open ground and copy the suggested `lidar.mount` from the `ground check:` log line. Check x, y and yaw by eye: the ground check cannot measure them.
7. **Odometry.** Start with KISS-ICP and compare the speed with the car's speedometer.
8. **Camera labels (optional).** `python3 bridge/fetch_detector.py`, install `onnxruntime`, start the ZED wrapper, set `labels.enabled: true`, then apply the `camera mount check` suggestion and restart.
9. **Run at boot** with the systemd templates in the deployment guide (untested), and choose a display: a browser on another device, or Chromium in kiosk mode on the Jetson.
10. **Secure it.** There is no password. Use a private network, a firewall rule, or `ws_host: "127.0.0.1"`. The bridge also refuses connections from web pages that are not its own (`ws_check_origin`, on by default); if the pill stays on `WAITING` and the log has `refused a WebSocket connection`, add the page to `ws_origins` or the name to `ws_hosts` (see the deployment guide, step 10).
11. **Accept it.** Walk the checklist at the end of the deployment guide, stage by stage: the LiDAR topic at about 10 Hz, ground flat at z = 0 after the mount is applied, a person in front shows as a pedestrian and a parked car as a car box with a near-zero speed, standing still reads speed 0, driving reads within about 1 m/s of the speedometer, no processing warnings in a 10 minute run, and the services come back after a reboot. Also try once a deliberately bad value (for example `rate_hz: fast`) and a busy port, and check you get the one-line `cannot start` message with exit code 2 and no traceback (the checks have only run against stub ROS modules).

When something goes wrong, [docs/08-troubleshooting.md](docs/08-troubleshooting.md) lists every warning and error the bridge can print, with the cause and the fix.

## 6. Problems found in the project while writing this documentation

These are real and not fixed unless noted. None stops the simulator or demos.

- **Fixed after the first version of these docs** (all checked by unit tests against the stub ROS modules only, not on a real ROS 2):
  - a mistyped `ego.odom_source`, `ego.odom_frame`, `lidar.msg_type` or `zed.velocity_source` stops the bridge with a clear message (exit code 2);
  - an occupied `ui_port` (like an occupied `ws_port`) gives a clear message and a clean exit (code 2); `ui_port: 0` runs without the built-in UI;
  - an unknown setting *name* (for example `ego.odom_sorce`) is logged as an error with a "did you mean" suggestion, and `strict_settings: true` stops the bridge. Honest limits: it depends on a private `rclpy` list that real Humble may not provide as assumed (then one warning is logged and the check is skipped); a YAML under the wrong node name is noticed only through the "no settings were given" warning (when nothing at all reached the node); with `strict_settings: true` an `rclpy` that cannot list the settings stops the bridge, otherwise one warning is logged and the check is skipped;
  - a port outside its range (`ws_port` 1-65535, `ui_port` 0-65535), or `ui_port` equal to `ws_port` (unless `ui_port: 0`), stops the bridge with a clear message (exit code 2); `strict_settings` must be a real `true` or `false`;
  - every other setting is now type- and range-checked when read (numbers, flags, mounts, topic names, camera names, text): a wrong kind of value, such as `rate_hz: fast`, gives a one-line message and exit code 2 instead of a traceback; a busy `ws_port` gives the operating system's text instead of a Python `OSError(...)` repr; a `ws_host` that is not an address of this machine and a `ui_dir` without `index.html` are reported; a failed start closes the servers and the label thread; a bug during start-up prints one line plus the traceback (exit code 1); KISS-ICP failing to start no longer stops the bridge;
  - `cameras` is cleaned: a repeated name is used once (real ROS 2 refuses to declare the same setting twice, and the stub now does too), and a single name written without a list counts as one camera;
  - `labels.miss_limit` must be a whole number from 1 to 1 000 000 (text such as `"8"` is not accepted); a bad `labels.miss_limit` or `labels.unconfirmed` falls back to 8 or `keep` independently, with an error line when labels are on.
- **Still open, settings:** a YAML written under the wrong node name (not `av_viz_bridge`) is never given to the bridge; the only sign is the "no settings were given to this node" warning, which depends on the same private `rclpy` list (stub-tested only). Everything the settings check does was run against the stub ROS modules only, so which exception types real ROS 2 raises for a refused node, start-up argument or topic name is unverified (the code catches any `Exception` at those places, but a refusal raised anywhere else, for example when a setting is declared, would show as the "unexpected" line with a traceback, exit code 1). A number written as text and a flag written as `1`/`0` are refused rather than converted; a hyphenated camera name is refused; an empty YAML list arrives from rclpy as nothing, so `cameras: []` and `zed.drop_classes: []` silently mean the defaults; a wrong-typed `labels.*` value (other than `labels.enabled`) only turns the labels off; and the "did you mean" suggestion can be missing for short names.
- **`zed.velocity_source` is shared with the LiDAR tracks.** Setting it to anything but `differentiate` makes every LiDAR object read the car's own speed.
- **The origin trap.** The shipped config puts the origin under the cameras, but the viewer and the own-body filter assume it is at the vehicle's centre. If the cameras are not near the middle of the car, add the offset to every mount x. [docs/00-overview.md](docs/00-overview.md#coordinate-frames-and-units) explains it.
- **Fixed after the first version of these docs (viewer): input validation.** Before, a non-numeric `ego.speed` or object position made values stay NaN until the page reloaded, an infinite or huge lane coordinate hung the tab, a message with `NaN` or `Infinity` was dropped whole, and an exception in the render callback froze the picture for good. Now every message goes through `sanitize.js`; a bad value drops only itself; the render loop and the camera repair themselves; and the status pill shows `DATA ERRORS · ` for 1 s after anything was dropped (totals in `window.__viz.world.badTotal` and `badKinds`). The bridge never wrote `NaN` or `Infinity` anyway (`allow_nan=False` in `ros2_bridge.py`). Checked by the tests listed in section 4.5, on the PC, in headless Chrome 159 only.
- **Still open, viewer:** the feed is trusted (no login; the bridge's Origin check keeps other web pages out, not other programs, see below). The cleaning protects the viewer; it does not make the numbers true. A sender that sends only unusable messages never turns the pill LIVE: it stays on `WAITING` (or shows `NO DATA` if good data came earlier), with the `DATA ERRORS` flag. A dropped lane, path or point is silent except for the flag and the counters. `yaw` and `steer` beyond 1000 are refused, not wrapped. `ego.speed: null` is read as missing (0), not as unknown. A feed that is legitimately above a cap (more than 200 objects per message) shows the flag all the time. Behaviour that changed on purpose: objects longer than 60 m, wider than 30 m or taller than 15 m (or below 0.01 m) get the class default size; an object without an id is dropped (before, all such objects shared one slot); a duplicate id in one message keeps the first (before, the last won). Not run on real hardware or in browsers other than Chrome 159 headless with software WebGL.
- **A dead sensor is not shown.** The status stays `LIVE` and the scene empties. With odometry lost, parked objects read as moving.
- **Fixed after the first version of these docs: the Origin check.** The feed did not check the browser `Origin`, so any web page that could reach the bridge could read it. It now does (`ws_check_origin`, on by default; refused connections are closed with code 1008). Tested with stubs and a real feed server, with `websockets` 15.0.1, plus one check made by hand in headless Chrome on Windows (not an automated test); no Jetson. Still open: no login (a script can read the feed), no TLS, `ws_host` still defaults to `0.0.0.0`, and an attacker on the same local network who can answer name lookups can get past the DNS-rebinding defence (see the deployment guide, step 10). A host name with a domain suffix such as `jetson.lan` is refused until it is listed in `ws_hosts`.
- **The tests use fixed ports** (`test_node.py` 38765 to 38869; `test_server.py` 38770, 38772, 38773, 38774, 38851 to 38855 and 38071; the viewer end-to-end script 38901, 38902 and 38909), so two runs at once fail. One flaky pair (two runs on the same port back to back) was fixed.
- **Not an error, but easy to miss:** the lead-vehicle warning in the viewer fires for any box in the path corridor, whatever its class (walls, benches, trees, bushes included; a tree or bush is judged by the crowns drawn, and a drawn crown can reach into the corridor), and for any structure outline that comes within 1 m of the planned path. This is kept on purpose. The gap and the corridor use the box turned by its yaw.
- **Structures need the ego motion and can hide a real box.** Without odometry the structures layer publishes nothing (a warning says so). With `structures.suppress` (default) a vehicle-class box within 0.6 m of an outline is removed (silently: no log line, no counter; the crowns and the visible-extent boxes of a vehicle that has not yet earned its label get the same test), so a car parked against a wall can vanish as a box. Details: [docs/08-troubleshooting.md](docs/08-troubleshooting.md).

Details and file names are in [docs/06-status-and-roadmap.md](docs/06-status-and-roadmap.md#known-limitations-and-risks).

## 7. Where everything is

| Document | Read it to |
|---|---|
| [docs/README.md](docs/README.md) | find your way around, with three reading orders |
| [docs/00-overview.md](docs/00-overview.md) | understand the architecture, frames, files and licences |
| [docs/01-viewer.md](docs/01-viewer.md) | use or modify the viewer; the message schema |
| [docs/02-bridge-lidar.md](docs/02-bridge-lidar.md) | understand the LiDAR pipeline |
| [docs/03-camera-labels.md](docs/03-camera-labels.md) | set up camera labelling |
| [docs/04-configuration.md](docs/04-configuration.md) | look up any setting, command-line option or URL parameter |
| [docs/05-deployment.md](docs/05-deployment.md) | deploy to the Jetson |
| [docs/06-status-and-roadmap.md](docs/06-status-and-roadmap.md) | see what is done, what is left, and the risks |
| [docs/07-testing.md](docs/07-testing.md) | run and understand the tests (bridge and viewer) and demos |
| [docs/08-troubleshooting.md](docs/08-troubleshooting.md) | fix a warning or an error |
| [bridge/README.md](bridge/README.md) | the bridge's own readme (shorter, older) |
| [CREDITS.md](CREDITS.md) | third-party code, models and licences |

Where the existing `bridge/README.md` and the `docs/` disagree, trust `docs/`: it was checked against the code later.
