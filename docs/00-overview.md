# Overview, architecture and file map

## In brief

- The project draws the cars, people and bikes around your vehicle as a 3D scene in a web browser.
- It has two parts. The viewer (`index.html`, `app.js`, `sanitize.js`, `sim.js`) runs in a browser and has a built-in simulator. Every message is cleaned in `sanitize.js` before it is drawn. The bridge (`bridge/`) is a ROS 2 node for a Jetson. It turns a Livox MID-360 point cloud into a JSON "world state" and sends it to the viewer over a WebSocket.
- A ZED X One GS camera is optional and is used only to put a class label (car, person, bicycle) on a LiDAR box. Boxes, positions, speeds and the ego speed all come from the LiDAR.
- All the software is written. It has been run only on a Windows PC: unit tests, stub ROS modules, a no-hardware demo, a replay of two recorded sessions through the bridge by hand, Node tests of the viewer's input cleaning, and a scripted headless-Chrome run of the viewer. Nothing has run on a Jetson, on real ROS 2, on a real LiDAR or camera, or with a real vehicle.
- The real YOLOX detector was run on one photograph only (per `bridge/README.md`; not repeated for this documentation).
- Newer parts, all checked on the simulator and stubs and, for the detector rules, by replaying two real recordings that contain no road vehicles: a vehicle gate (a cluster must look like a road vehicle to be called one), names for things that are not vehicles (tree, bush, pole, structure), an experimental ground layer (paved versus grass, off by default), 12 more street-object classes in the viewer, and a structures layer (one outline per building or facade, drawn as one prism, on by default; checked on stub ROS and on replays of the same two recordings), a vehicle label that is **earned** (per-frame signs plus evidence over time, about 0.5 to 1 s; until then the track is shown as the visible part or not at all), and tree crowns (an accumulated crown map, drawn in the viewer as bounded crowns with no footprint plate; the first crowns appear after about 3 to 5 s). The vehicle evidence, the crowns, the tracker's foliage tidy and the grey gate (an `unknown` or small `structure` box is drawn only after it has earned it; real small objects appear later) are on by default; the off switches are `lidar_objects.vehicle_evidence`, `lidar_objects.vehicle_evidence_time`, `crowns.enabled`, `tracker.foliage_tidy` and `tracker.grey_gate`. **Real vehicles were never used to check any of it**; see [LiDAR bridge: honest limits](02-bridge-lidar.md#honest-limits-of-the-vehicle-label-and-the-tree-crowns).
- The sensor heights (about 60 cm) and the LiDAR offset (about 20 cm behind the cameras) are rough guesses from memory. The default origin is under the camera, but the viewer and the self-filter assume the origin is the middle of the vehicle. Read "The origin/footprint trap" below before you mount anything.
- This is a development display. It is not a safety system.

## Contents

- [What this is, and what it is not](#what-this-is-and-what-it-is-not)
- [Status at a glance](#status-at-a-glance)
- [Architecture](#architecture)
- [Coordinate frames and units](#coordinate-frames-and-units)
- [Data flow and timing](#data-flow-and-timing)
- [File map](#file-map)
- [Technology and licences](#technology-and-licences)
- [Glossary](#glossary)
- [How to read this documentation](#how-to-read-this-documentation)
- [Not verified in this overview](#not-verified-in-this-overview)

## What this is, and what it is not

This project shows the cars, people and bikes around your vehicle as a 3D scene in a web browser. It has two parts.

- **The viewer** (`index.html`, `app.js`, `sanitize.js`, `sim.js`, `vendor/`, `models/`). It runs in a browser, draws a "world state" that it receives as JSON, and has a built-in simulator so it works with no data source. `sanitize.js` cleans each message first: a bad number is dropped or replaced by a default instead of reaching the scene. See [Viewer](01-viewer.md).
- **The bridge** (`bridge/`). It runs on the Jetson as a ROS 2 node. It reads the Livox MID-360 point cloud, finds and tracks objects in it, measures the vehicle's own speed from the cloud, and sends the result to the viewer over a WebSocket. It can also read one ZED X One GS image and use a 2D detector (YOLOX) to put a class label (car, person, bicycle) on a LiDAR box. See [LiDAR bridge](02-bridge-lidar.md) and [Camera labels](03-camera-labels.md).

What it is not:

- It is not a self-driving stack. It has no planning and no control output. It sends nothing to the vehicle. The bridge ignores what a browser sends to it: the handler only waits for the connection to close, and a message larger than 4096 bytes makes the server close that connection (checked by running `FeedServer` and sending 10,000 bytes: close code 1009).
- It does not draw lanes. The bridge always sends an empty lane list (`"lanes": []`, `build_world_state` in `bridge_core.py`).
- The camera is not the main sensor. A ZED X One is a single (mono) camera, so ROS gets one image and no depth. Boxes, positions, sizes, velocities, ego speed and the path arc all come from the LiDAR. The camera only decides what a LiDAR box is called.
- It is not affiliated with or endorsed by Tesla or any automaker. A search of all text files in the project folder (not the `docs/` folder, not the minified three.js file, not the binary model files) finds the word "Tesla" only in the disclaimers in `CREDITS.md` and `DOCUMENTATION.md`. The project folder itself is named `Tesla 3d visualiser`. The page title is "AV Surround Visualiser".

**Safety caveat (said once, here).** This is a display for development. It is not a safety system. The LiDAR detector has only ever seen a simulated MID-360 (see below). It can miss objects, invent objects (walls and hedges can still read as vehicles, although the vehicle gate removes many of them) and give wrong classes, and the gate may in turn reject a real vehicle (never tested), and the picture lags reality by an amount nobody has measured. The viewer also colours the nearest object ahead inside the planned path amber or red from a time-to-collision estimate; that is a drawing aid, not a collision warning. Do not use any of it to make driving decisions.

**Where the project stands, in one paragraph.** All the software described here is written. The unit tests, the viewer tests and the no-hardware demo pass on a Windows PC (details below). Nothing has run against real ROS 2, a real Livox, a real ZED or a Jetson. So what is left is: put it on the Jetson, check the mounting numbers, check the detector on real scenes, and do the items marked [NOT-DONE] in the table below. See [Status and roadmap](06-status-and-roadmap.md).

## Status at a glance

How the three labels are used here.

This is the one definition of the labels. The other documents use them the same way and point back here.

- [DONE-TESTED]: pure arithmetic, parsing, protocol or server logic. The tests or a demo can settle whether it is correct, and they passed. It needs no real sensor, real ROS or Jetson.
- [DONE-UNTESTED-ON-HARDWARE]: implemented, but whether it works depends on real sensors, real ROS, a real model, real scenes or the Jetson. It was exercised only with simulated data, stubs or by reading the code. Code that was tuned on simulated data (the tracker, the camera matching) is in this group even where unit tests pass.
- [NOT-DONE]: not implemented.

What was run for this documentation, on a Windows PC with Python 3.12.6, numpy 2.2.6, websockets 15.0.1, scipy 1.16.1, onnxruntime 1.23.2 and OpenCV (`cv2` reports 5.0.0) installed, and `kiss-icp` and `rclpy` not installed:

- `python -B -m unittest discover -s bridge/tests`: **569 test runs**. The whole suite was run in one go on the final code (`python -B -m unittest discover -s tests` from `bridge/`, in the project folder with the original test ports (nothing else was using them)): `Ran 569 tests`, `OK (skipped=1)`; the one skipped test needs `kiss-icp`. The first full run (260 tests, 89.7 s) was made before the structures layer existed; `test_crowns.py` alone takes about 4 minutes and `test_structures.py` about 50 s. The output contains a line "[feed] websocket server stopped: OSError(10048 ...)". It is expected: `test_port_in_use_raises` starts a second server on a used port on purpose.
- `bridge/tests/demo_fake_sensors.py` (LiDAR only) and with `--with-camera`, each for 14 to 55 s, with a WebSocket client reading the output. In these demos the ego speed is a fixed 10 m/s (`ego.fixed_speed`), not a measurement; KISS-ICP is not used. All three demos (LiDAR only, `--with-camera`, `--with-zed`) were run again after the latest start-up changes and printed no error, warning or traceback lines.
- `sim.js` stepped in Node (message shape and content; 100 to 3000 steps in different checks, see [Viewer](01-viewer.md)).
- `node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/sanitize.test.mjs` (from the project root): **150 tests, about 26 s** (about 44 s on a busy PC). It tests `sanitize.js` alone, with no browser and no ports: every field's bad values, the repair of NaN and Infinity in message text, the caps at both ends, lane and point handling, getters that throw, huge sparse arrays (run in child processes with a 20 s kill), run-time guards (each under 1.5 s), a seeded fuzz of thousands of mutated messages, 3000 simulator steps with and without noise (zero bad values expected and seen), a bridge-shaped message (zero bad values), the limits of the optional `ground` grid and of the optional `structures` list. About 46 deliberate breakages of a copy of `sanitize.js` were tried by hand and each was caught by at least one test; not every one was run again after the last small edits to the code. Node's version was not recorded for this page.
- `node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/structures.test.mjs`: **43 tests, about 2 s**. It tests the structures drawing arithmetic of `app.js` (the block between `// <viewer-structures>` and `// </viewer-structures>`, cut out and run in Node, no browser, no ports): the mitred wall strip, ear-clipping triangulation, the follow with the exact ego arc, the fade, the lead search and the simulator's buildings. Run again for this update: all passed.
- `node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/viewer_filter.test.mjs`: **10 tests, under 1 s**. It tests the viewer's object filter (the block of `app.js` between `// <viewer-filter>` and `// </viewer-filter>`, cut out of the file and run in Node): no drift behind a fixed object at speed, a wobbling fixed object drawn with less than half the path, the velocity of a fixed object ignored, a fixed object that starts to move followed, a turning ego with and without `ego.yaw_rate`, the fast fade of an id that was replaced by a new neighbour (and no fast fade for an object that only misses a message or two next to an old neighbour), a non-finite offset healed, the class thresholds. No browser, no ports.
- `node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/trees.test.mjs`: **20 tests, about 7 s**. It tests how the viewer draws trees and bushes (the block of `app.js` between `// <viewer-trees>` and `// </viewer-trees>`, cut out and run in Node with the filter block: one crown for a box of one crown, a row for a wide box, at most 11 per row and 55 in all, the clamps, the fade, no plate under a tree, bush or pole, the lead search by the drawn crowns) and the simulator's `?foliage=clean|messy|off`. Run for this update: all passed.
- `node tests/viewer_e2e.mjs`: **391 assertions** (the last run, on the final code). It needs only Node (no npm packages). It starts its own static file server and an idle WebSocket listener, starts headless Chrome 159 with software WebGL (SwiftShader), and drives the real page over the DevTools protocol (ports 38901, 38902, 38909). Its scenarios S0 to S22 cover poisoned messages, text with NaN, a render frame that throws, NaN planted in the camera and in the smoothed state, the speed hold, the object cap, huge yaw, the `VIEWER ERROR` pill, NaN inside `OrbitControls` (real mouse events), an exception while applying a message from a real WebSocket, the sanitizer limits as seen through the viewer, and the `DATA ERRORS` prefix in other pill states (S0 to S15), the experimental ground layer (S16), one object of every class (S17), the side-by-side camera video (S18, 22 checks when run alone) the structures layer (S19, 45 assertions), trees and bushes as crowns (S20, 26 checks by a static count) the ego go-kart (S21), and the shipped default, the kart as the ego, run through the real pipeline (S22). S0 to S20 deliberately load the page with `&ego=sedan`, because software WebGL draws the 233k-triangle kart at about 6 frames/s and breaks their timing; a real GPU does not have that problem. Twelve deliberate breakages of copies of `app.js` were each failed by at least one scenario. The exit code is 0 only if every assertion passes. It was run on Windows with Chrome only (Chrome 159 for the earlier counts; the version was not read again for the latest run). Neither Node file needs ROS. [Testing](07-testing.md) has the details.
- `feed_example.py`: its `main()` run with the port replaced by a wrapper script (the port is hard-coded in the file), and a client read its output (29 messages in 3 s, see [Viewer](01-viewer.md)).
- The viewer was loaded in headless Chromium-based browsers with software rendering (Microsoft Edge 159 for the detailed checks in [Viewer](01-viewer.md), which used the simulator and a stub WebSocket; Chrome 159 for earlier checks). Seen: the simulator, the HUD, the ego go-kart (and the sedan fallback), the path ribbon, the point cloud, the keys V, P and U, and the status pill text, with the simulator or synthetic messages. One load against the bridge demo's own feed showed the pill `LIVE` and the cloud and path drawn; a second attempt took its screenshot before the feed connected (pill `WAITING`). After the input cleaning was added, one more load against the bridge demo's feed showed the pill `LIVE · 9 Hz`, 0 bad values, 5 objects, 7573 points drawn and no console errors. So live bridge data in a browser was seen only in these few loads: check it first on your own display. The scripted run above uses synthetic messages, not the bridge. Browsers other than Chrome 159 and Edge 159 (headless, software rendering), touch devices, the Jetson's own browser and normal frame rates were not checked. The files were also fetched directly from the bridge's file server (HTTP 200 for the UI files, now including `/sanitize.js` in `test_server.py`; 404 for `/bridge/ros2_bridge.py`, `/bridge_params.yaml`, `/README.md`, `/feed_example.py` and directory listings).
- `cv2` version note: both `opencv-python` 4.12.0.88 and `opencv-python-headless` 5.0.0.93 are installed on this PC. The headless package is the one `import cv2` finds, which explains the 5.0.0.

| # | Feature | Status | Evidence and caveat |
|---|---|---|---|
| 1 | Browser 3D viewer (`index.html`, `app.js`, `sanitize.js`) drawing simulated or synthetic messages | [DONE-TESTED] | Seen in headless Chromium-based browsers (see above and [Viewer](01-viewer.md)), and driven by the scripted run `tests/viewer_e2e.mjs` (391 assertions in the last run, headless Chrome, software WebGL, Windows). Not checked on the display you will actually use, nor in other browsers. |
| 1a | The viewer drawing live data from the bridge's own server | [DONE-UNTESTED-ON-HARDWARE] | Seen in a few loads against the bridge demo only (see above). The server side is row 5, the viewer side is row 1. Check this first on the Jetson. |
| 1b | Viewer street-object classes and models: `tree`, `bush`, `pole`, `bench`, `wall`, `building`, `fence`, `barrier`, `bin`, `planter`, `sign`, `bollard` (aliases such as `lamp_post`, `hedge`, `structure`, `dumpster`), eight Kenney CC0 GLB models in `models/street/`, procedural fallbacks | [DONE-TESTED] | `tests/viewer_e2e.mjs` scenario S17 creates one object of every class and checks its size and placement. The sign model is stretched most (about 4.6 times in height, 2.6 times in length) and the bush looks spiky (cosmetic). Any class can be the lead vehicle of the lead-gap warning, on purpose. A tree or bush is drawn as one bounded crown (or a row of crowns for a wide box: at most 11 in a row and 55 in all, no footprint plate under a tree, bush or pole), not as the box it comes in; `tests/trees.test.mjs` (20 tests) and e2e S20. Not looked at on your display. |
| 1c | Viewer side-by-side camera video (`?video=<address of the current picture>`, `video_on=0`, `lag=`, keys `B`, `,` and `.`): the picture on the left half (drawn on a canvas), the 3D view on the right | [DONE-TESTED] | `tests/viewer_e2e.mjs` scenario S18 (22 checks when run alone, headless Chrome, a picture from the test's own server). The picture is only shown, never fed to the bridge. The replay tool can serve a recording's own pictures for it (`--video`, row 6a). Not run on a Jetson, with a live camera source, in another browser or over `https://`. See [Viewer](01-viewer.md#side-by-side-camera-video). |
| 2 | Lead-vehicle distance label and time-to-collision tint in the viewer | [DONE-TESTED] | `updateObjects` in `app.js`. Checked with synthetic messages in the headless runs, all three colour states ([Viewer](01-viewer.md)). The object lead is not driven by the automated viewer tests (a search of `viewer_e2e.mjs` found nothing for it), but a structure as the lead is: e2e S19 and `tests/structures.test.mjs` (the structure counts as the lead when its outline comes within 1 m of the planned path). Not mentioned in either README. Same caveat as row 1. |
| 3 | Built-in simulator `sim.js` | [DONE-TESTED] | Ran headless in Node: it produces messages with `t, ego, objects, lanes, path, lights, points`. `tests/sanitize.test.mjs` steps it 3000 times with and without noise and expects zero bad values. Its use inside the viewer (its output goes through the same cleaning) is covered by row 1. |
| 3a | Viewer input cleaning (`sanitize.js`, and its use in `app.js`: parsing of NaN and Infinity, per-field drops and caps, the `DATA ERRORS` flag, NaN-safe smoothing, a render loop that survives an exception, camera self-repair) | [DONE-TESTED] | 150 Node tests on `sanitize.js` and the headless-Chrome scenarios of `tests/viewer_e2e.mjs`, both described above. Before this change the viewer had no input validation: one non-numeric `ego.speed` or object `x`/`y` stayed `NaN` until reload, an infinite lane coordinate hung the tab, a message with a bare `NaN` was rejected whole, and an exception in the render callback froze the picture. The cleaning protects the viewer; it does not make the numbers true, and the feed is still trusted. Only Chrome 159 headless on Windows was used. |
| 4 | WebSocket feed template `feed_example.py` | [DONE-TESTED] | Ran on a PC with websockets 15.0.1 (port replaced by a wrapper): 4 objects, 4 lane lines, no `points` or `lights`. It uses `websockets.broadcast` and a one-argument handler; `feed_server.py` says Ubuntu 22.04's apt package is websockets 9 and writes its own handler for it. Whether `feed_example.py` runs on version 9 was not checked (likely not). |
| 5 | WebSocket + UI file server (`feed_server.py`) | [DONE-TESTED] | `test_server.py` (36 tests; the static-file check includes `/sanitize.js`; they also cover a busy WebSocket port, a busy UI port, a `ws_host` that is not an address of this machine, a `ui_port` of 70000 and the Origin check: the rules as a table and real handshakes with `Origin` and `Host` headers; the check is on by default, see [Deployment, step 10](05-deployment.md#10-security-and-exposure)), `test_node.py`, and the demo runs (UI files 200; `/bridge/ros2_bridge.py` and `/bridge_params.yaml` 404). |
| 6 | No-hardware demo `bridge/tests/demo_fake_sensors.py` | [DONE-TESTED] | Ran with and without `--with-camera`; the output was valid JSON at about 9 messages per second. It is not a test of any real sensor. |
| 6a | Replay of a recorded LiDAR run through the real bridge code, `bridge/tests/replay_recording.py` | [DONE-UNTESTED-ON-HARDWARE] | Run by hand on two real recordings (no ROS needed). No automated test. It is where the evidence for rows 10a to 10c and 11 comes from. `--video [left|right]` also serves the recording's own camera pictures (`bridge/tests/replay_video.py`, its own process, 127.0.0.1 only, 12 unit tests; lag -0.04 s and offset 0.0 s set from a measurement on the two recordings, see Testing) for row 1c; they are only shown. [Testing](07-testing.md#replaying-a-recording). |
| 7 | Mount maths, range and height filter, own-body removal, thinning (`bridge_core.py`) | [DONE-TESTED] | `test_core.py`. |
| 7a | PointCloud2 decoding of real Livox messages (`cloud_xyz`) | [DONE-UNTESTED-ON-HARDWARE] | `test_core.py` decodes messages built by the tests in the 26-byte layout (x, y, z, intensity, tag, line, timestamp) that the code's docstring describes. Real driver output was never seen. |
| 8 | Livox `CustomMsg` input (`lidar.msg_type: custom`) | [DONE-UNTESTED-ON-HARDWARE] | `on_livox_custom` in `ros2_bridge.py`. No test covers it, not even with stubs (the stubs do not define `livox_ros_driver2`). |
| 9 | Ground-plane check and mount suggestion | [DONE-UNTESTED-ON-HARDWARE] | Tested on simulated clouds only (the ground-check tests in `test_core.py`). |
| 10 | LiDAR object detector (`lidar_objects.py`) | [DONE-UNTESTED-ON-HARDWARE] | Tested on a simulated MID-360 only (rays in random directions, not the real scan pattern). |
| 10a | Vehicle gate (`vehicle_veto`; settings `lidar_objects.vehicle_gate`, `lidar_objects.vehicle_max_height`) | [DONE-UNTESTED-ON-HARDWARE] | 9 simulator tests, and a replay of two real recordings with no vehicles in them: on one, sampled every 4th frame, boxes called truck fell from 1461 to 109, bus from 63 to 7, all vehicle-class boxes from 1742 to about 172. **Real vehicles were never checked.** A box truck over 3.6 m reads as `structure` until you raise `vehicle_max_height`. |
| 10b | Object kinds (`cluster_kind`: tree, bush, pole, structure; setting `lidar_objects.kinds`) | [DONE-UNTESTED-ON-HARDWARE] | 6 simulator tests. Foliage versus solid: about 0.8 balanced accuracy across the two recordings, measured against pseudo-labels from a camera segmentation model (research licence, used only to measure, not shipped). No evidence for tree versus bush, pole, bench or cones. |
| 10c | Experimental ground layer: paved versus grass cells from the LiDAR's `intensity` (`ground_surface.py`; settings `ground.enabled` (off by default), `ground.rate_hz`; optional `ground` field of the message; key `G`) | [DONE-UNTESTED-ON-HARDWARE] | 29 + 5 + 15 Python tests, Node tests of the grid limits, scenario S16 in the browser. Balanced accuracy on cells about 0.82 to 0.86 across the two recordings, grass precision 0.1 to 0.4, about 0.5 beyond 16 m. A footpath cannot be told from a road. Never run on a real Livox cloud or a Jetson. |
| 10d | Structures layer: one continuous outline per building or facade (`structures.py`; settings `structures.enabled` (on by default), `structures.max_range`, `structures.min_height`, `structures.suppress`; optional `structures` field of the message; the viewer's prisms, the fade and the lead warning) | [DONE-UNTESTED-ON-HARDWARE] | 48 + 16 Python tests, 43 Node tests of the drawing arithmetic, the cleaning tests in `sanitize.test.mjs`, scenario S19 in the browser. Replays of two recordings with no road vehicles (six windows, thresholds tuned on the same windows, an offline reference that is not ground truth): about 87% of the outline length on reference walls (boxes alone 38%), about 6% over trees and clutter, about 6 ms a frame on a desktop PC. Needs the ego motion; removes the boxes that are pieces of an outline, which can include a car against a wall. Never run on a real vehicle, real ROS or a Jetson. [LiDAR bridge, 8b](02-bridge-lidar.md#8b-the-structures-layer-building-and-facade-outlines). |
| 10e | Vehicle evidence: a vehicle label is earned. Per frame (`vehicle_evidence.py`, `lidar_objects.vehicle_evidence`) and over time (`bridge_core.VehicleEvidence`, `lidar_objects.vehicle_evidence_time`, `lidar_objects.vehicle_evidence_seconds`), with the visible-extent box drawn until it is earned (`lidar_objects.alt_view`, `ros2_bridge._vet_alt`); on by default | [DONE-UNTESTED-ON-HARDWARE] | 21 + 64 Python tests on hand-made clusters, ray-cast scenes and the node's wiring. A project-specific design (no published algorithm); the thresholds were chosen on two recordings with no vehicle and on simulated vehicles. **No real vehicle was ever seen.** A real parked vehicle can be drawn as a tree-like or grey piece for about 0.5 to 1 s, some moving vehicles at 15 to 20 m can be missed (simulated recall about 99 %, about 95 % with the real vehicle models). See "Honest limits" in [LiDAR bridge](02-bridge-lidar.md#honest-limits-of-the-vehicle-label-and-the-tree-crowns). |
| 10f | Tree crowns (`crowns.py`; settings `crowns.*`, on by default): foliage returns accumulated in a ground-fixed grid, one `tree` / `bush` box per crown with a stable id | [DONE-UNTESTED-ON-HARDWARE] | 39 Python tests on ray-cast scenes, synthetic foliage points and the node's wiring; replays of two recordings. Thresholds tuned on those two with no held-out set; the reference it was judged against is LiDAR-only; crowns appear after about 3 to 5 s and need the ego motion. |
| 10g | Tracker foliage tidy and per-message limit (`tracker.*`, on by default): minimum age, duplicate merge, coast, sticky class, size cap | [DONE-UNTESTED-ON-HARDWARE] | 21 Python tests on synthetic detections. A project-specific design, no published algorithm. |
| 10h | Grey gate (`grey_gate.py`, `Tracker._grey_gate`; settings `tracker.grey_gate`, `tracker.grey_age`, on by default): an `unknown` box or a `structure` box under 3 m is drawn only when it has earned it (points, age, not hanging, not a piece of a person, tree, building outline or wall, touching grey boxes merged; a slender post needs fewer points and is not "on a wall" of its own) | [DONE-UNTESTED-ON-HARDWARE] | 53 Python tests on the rules, on synthetic detections and on simulated clusters, three node tests and one test each of the two context queries. A project-specific design, no published algorithm. On the 9 replay windows of the two recordings (no road vehicles in them) the unknown boxes per message fell from 2.27 to 0.41 and the small structure boxes from 4.32 to 0.69 (evaluation tool outside the project, not repeated by a test). **Costs, from a small-obstacle simulator:** a real `unknown` object appears later (median about 0.7 s, up to about 2.1 s at 20 m beside the road), a small object within about 1 m of a wall is shown about 9% less often, a post at 14 m appears later, and kerbs, bins and planters may be hidden. Off: `tracker.grey_gate: false`; sooner: a smaller `tracker.grey_age`. Thresholds were set on two recordings and the simulator with no held-out set; no real obstacle on a road was ever seen. |
| 11 | Tracker: stable ids, velocity, class vote | [DONE-UNTESTED-ON-HARDWARE] | `test_core.py`, `test_camera.py` and `test_node.py` pass on simulated boxes. The gates and smoothing were tuned on simulation. For LiDAR tracks there is a steadiness layer (harder smoothing, a ground-fixed anchor that holds still things, heading and class hysteresis; a class vote weighted by point count; a shadow rule that hides a slow box inside a bigger shown one; a 1.2 s coast for fixed boxes; dead zones on the published position, heading and size; 30 tests in `LidarTrackSteadiness`, `LidarTrackLifetime`, `LidarClassVote` and `PublishedOutputHysteresis`). In an offline replay of three windows of two recordings with no vehicles it cut position jitter in the ego frame (90th percentile 22 to 24 cm before, 8 to 12 cm after), heading steps of more than 30 degrees (63 to 90, then 3 to 12) and class changes (138 to 243, then 64 to 113); the price is more ghost boxes (10 to 14% of drawn object-frames before, 16 to 23% after), a lag of up to the dead zone on slow movers, and a later name for a truck first seen as something else. The harness that measured this is not in the project; see [LiDAR bridge](02-bridge-lidar.md#steadiness-of-lidar-tracks). Real vehicles were never checked, and nothing ran on real hardware. |
| 12 | Ego speed and yaw rate from poses, path arc, fixed speed | [DONE-TESTED] | `test_core.py` `EgoTests`; `test_node.py` `test_fixed_speed_source`. |
| 13 | KISS-ICP LiDAR odometry (`lidar_odometry.py`) | [DONE-UNTESTED-ON-HARDWARE] | `kiss-icp` is not installed on this PC, so the one test that uses it (`test_kiss_icp_source`) was skipped and this code was never run here. The accuracy numbers in `bridge/README.md` say they come from ad hoc runs during development that were not repeated and are not in the test suite; they were not checked here. |
| 14 | Odometry from a ROS topic (`ego.odom_source: topic`) | [DONE-UNTESTED-ON-HARDWARE] | Tested with stub messages only (`test_end_to_end` in `test_node.py`). |
| 15 | Camera labels: match 2D detections to projected LiDAR boxes, vote on the class, `unconfirmed` policy | [DONE-UNTESTED-ON-HARDWARE] | Unit-tested on synthetic scenes (`test_camera.py`, `test_node.py`) and the demo `--with-camera` ran with a stand-in detector. The projection arithmetic is exact in the tests; the thresholds were never tried on a real camera. |
| 16 | YOLOX wrapper: image decode, letterbox, grid decode, NMS, worker thread (`camera_detector.py`) | [DONE-TESTED] | `test_camera_detector.py` with synthetic network output. |
| 17 | The real YOLOX model on a real picture, on CPU, GPU or TensorRT | [DONE-UNTESTED-ON-HARDWARE] | `bridge/README.md` says the real models were run on one photo on a desktop. That was not repeated here: no model file is in the folder (`bridge/detector_models/` does not exist). Nothing was run on a Jetson, on a GPU or with TensorRT. The README's timings are not verified. |
| 18 | Model download script `fetch_detector.py` | [DONE-UNTESTED-ON-HARDWARE] | `--help` was run. The download itself was not run (no network was used). The pinned SHA-256 values and the URL are unverified. |
| 19 | Camera mount check (log line suggesting yaw and pitch) | [DONE-UNTESTED-ON-HARDWARE] | Simulated only. In one demo run with `--with-camera --yaw-error 5` the log gave "detections sit +2.3 deg (yaw) / -0.3 deg (pitch) ...": the right sign, about half the true error. |
| 20 | Stereo ZED object detections path (`zed.objects_enabled`) | [DONE-UNTESTED-ON-HARDWARE] | Tested with stubs only; not needed for your single-camera setup. |
| 21 | The ROS 2 node itself (`ros2_bridge.py`) on real ROS 2 Humble | [DONE-UNTESTED-ON-HARDWARE] | Tested only against stand-in ROS modules (`tests/ros_stubs.py`: `rclpy`, `rcl_interfaces`, `sensor_msgs`, `nav_msgs`, `zed_msgs`) that model just the calls the bridge makes. This includes the start-up checks: every setting is read through a typed reader, so a wrong kind of value, an out-of-range number, a bad mount, topic name or camera name, a bad word-choice value, a busy or impossible port, a `strict_settings` that is not true or false, unknown setting names and the "no settings were given" warning (the last two read a private `rclpy` list that only the stub is known to provide) are all handled, and so are the `main()` exit codes (2 for a setting problem, 1 for an unexpected error, 130 for Ctrl-C during start-up). What real `rclpy` hands over for a number, a list or an empty list, and which exception types it raises when it cannot create the node or refuses a topic name, was not seen: the checks assume them. |
| 22 | Lane detection | [NOT-DONE] | The bridge sends `"lanes": []` always. |
| 23 | Traffic lights from the bridge | [NOT-DONE] | The viewer can draw them; only `sim.js` sends them. |
| 24 | Steering angle | [NOT-DONE] | The bridge sends `steer: 0.0`; the viewer stores it and does not use it. |
| 25 | Live wheel speed input | [NOT-DONE] | Only LiDAR odometry, an odometry topic, or a fixed number. |
| 26 | Tracking through occlusion | [NOT-DONE] | A track the LiDAR loses for more than 0.8 s is dropped and a new id is issued on return. |
| 27 | Tilted boxes | [NOT-DONE] | Boxes are assumed level after the mount transform. |
| 28 | Camera correcting box size or position; second camera or depth | [NOT-DONE] | Camera is used for class labels only. |
| 29 | ROS package, launch file, autostart service | [NOT-DONE] | There is no `package.xml`, `setup.py`, launch file or service file in the folder. The bridge is run as a plain script. [Deployment](05-deployment.md) contains systemd templates; they are text in the document, not tested on a Jetson. |
| 30 | Login or encryption for the feed | [NOT-DONE] | Anyone who can reach the ports can watch with a script (a web page in a browser is refused by the Origin check, see row 5). Bind to `127.0.0.1` to limit that. The viewer does not check where a message came from; the feed is trusted (the cleaning in row 3a only keeps bad numbers out of the scene). |
| 31 | Validation on the Jetson with the real MID-360 and ZED X One GS | [NOT-DONE] | Never done. |
| 31a | Footpath versus road | [NOT-DONE] | Not identifiable from the LiDAR. A camera segmentation model with permissive weights would be the route; not built. |

Totals: 12 [DONE-TESTED], 22 [DONE-UNTESTED-ON-HARDWARE], 11 [NOT-DONE], 45 rows (counted by script from the table; the earlier total of 41 was one short of the rows that were already there). [Status and roadmap](06-status-and-roadmap.md) lists the same components in more detail (56 finer rows, same labels).

## Architecture

### Main path (LiDAR to browser)

Ports and rates are the defaults in `bridge/bridge_params.yaml` and the code. "assumed" means the code or the tests assume it and it has not been checked against a real driver.

```
 SENSORS               DRIVERS / ROS 2 TOPICS (QoS best-effort, keep last 3)
 -------               ---------------------------------------------------
 Livox MID-360  --->  livox_ros_driver2  --->  /livox/lidar   sensor_msgs/PointCloud2   (~10 Hz, assumed)
 (Ethernet)                                    (xfer_format = 0; or lidar.msg_type: custom
                                                for Livox CustomMsg on the same topic name)
 ZED X One GS   --->  zed-ros2-wrapper     --->  .../rgb/color/rect/image        (only if labels.enabled)
                                               .../rgb/color/rect/camera_info
 (optional)    nav_msgs/Odometry (default /Odometry) only if ego.odom_source: topic
 (optional)    zed_msgs/ObjectsStamped only if zed.objects_enabled (stereo ZED, not your setup)

                                    |
                                    v
 BRIDGE: one process, `python3 bridge/ros2_bridge.py --ros-args --params-file bridge/bridge_params.yaml`
 ----------------------------------------------------------------------------------------------------
 MAIN THREAD (rclpy.spin; all ROS callbacks and timers run here, one after another)
   on_cloud ............ PointCloud2 -> xyz (numpy)                              ros2_bridge.py
   KISS-ICP ............ pose per frame -> EgoEstimator -> speed, yaw rate       lidar_odometry.py
   to_ego .............. sensor frame -> ego frame (lidar.mount), range 0.15..40 m,
                         z -1..6 m, own body removed                            bridge_core.py
   ground_surface ...... only with ground.enabled: paved/grass grid from intensity   ground_surface.py
   lidar_objects.detect  ground removal, clustering, rectangle fit, class, vehicle
                         gate, the signs of one frame against a vehicle label,
                         kinds (tree, bush, pole, structure)                     lidar_objects.py
                         (vehicle_evidence.py)
   crowns .............. on by default: foliage accumulated in a ground-fixed grid, one
                         tree / bush box per crown; per-frame tree boxes on a crown
                         are dropped                                             crowns.py
   structures .......... on by default: wall outlines over several frames, boxes that are
                         pieces of an outline removed (structures.suppress)      structures.py
   Tracker.update ...... ids, smoothing, velocity, class vote, foliage tidy, and the
                         vehicle label earned over time (VehicleEvidence)        bridge_core.py
   thin + flatten ...... voxel 0.25 m, at most 8000 points -> list of numbers
   ground_check ........ every 15 s, log line only
   timer tick, 10 Hz ... Tracker.snapshot + predicted_path + build_world_state (+ structures if on, + ground if on)
                         -> json.dumps -> FeedServer.broadcast                  ros2_bridge.py
   timer status, 5 s ... log line; warns about silent topics
 THREAD "feed-ws"   asyncio loop: websockets server, sends each frame to every client     feed_server.py
 THREAD "feed-http" ThreadingHTTPServer: serves only the UI files                         feed_server.py
 THREAD "camera-detector"  (only if labels.enabled) see the second diagram
 (KISS-ICP and onnxruntime also start their own native worker threads; ego.kiss_threads
  default 4, labels.threads default 2)

                                    |  WebSocket, plain text JSON, no TLS, no login (Origin check on: refuses other web pages)
                                    |  ws://<jetson>:8765   (ws_host 0.0.0.0, ws_port 8765)
                                    |  one message per tick, 10 Hz, about 120 KB each
                                    v
 BROWSER (any device on the network)
   http://<jetson>:8000/?ws=auto      (ui_port 8000; served by the bridge itself)
   app.js: WebSocket client -> parseFeed + cleanMessage (sanitize.js) -> ingest() -> per-frame smoothing
           and extrapolation -> three.js render
   (if the page was not served by the bridge, ?ws=ws://HOST:PORT names the feed; &wsport=N changes
    the port that ?ws=auto uses)
```

Checks behind the diagram:

- Message rate: `rate_hz` 10.0 (read in `Bridge.__init__`; the tick timer is created in `Bridge._setup`, both in `ros2_bridge.py`). In a demo run (LiDAR only) a client received 73 messages in 8 s (about 9 per second; the demo paces itself with its own Python loop, so this is not a ROS timer measurement), 122,747 bytes per message on average, 7,447 points on average. Other demo runs gave 112,000 to 126,000 bytes; `bridge_params.yaml` and `bridge/README.md` say about 130 KB. At that size one viewer receives about 1.2 MB per second (roughly 10 Mbit/s), which matters on a weak Wi-Fi link. This is the authoritative size figure; the other documents point here.
- With `ground.enabled: true` a message carries a `ground` field about every 5th tick (`ground.rate_hz` 2.0, rounded to the 10 Hz tick): 80 x 48 = 3840 characters plus a few numbers, so about 4 KB on top of the usual size, and only while the grid is under 0.5 s old. A message without it means no change.
- A frame is sent only if at least one client is connected (`Bridge.tick`). Tracks still expire in that case.
- At most 8 WebSocket clients (`max_clients=8` in `FeedServer`); the 9th is closed with code 1013 ("too many viewers"). `test_server.py` tests this with a cap of 2.
- Origin check: by default (`ws_check_origin: true`) a WebSocket connection from a web page is closed with code 1008 unless the page is on this machine (`localhost`), is listed in `ws_origins`, or is the bridge's own page opened by an IP address, a short name, a `.local` name or a name listed in `ws_hosts`. A client that sends no `Origin` header (a script) is still served: it is not a login, and `ws_host` still defaults to `0.0.0.0`. Rules in [LiDAR bridge, section 12](02-bridge-lidar.md); setups and settings in [Deployment, step 10](05-deployment.md#10-security-and-exposure). Tested with stubs and a real `FeedServer` only.
- A new client gets the last frame at once if it is under 1 s old.
- `ui_port: 0` turns the file server off. `ws_host: "127.0.0.1"` keeps everything on the Jetson (both servers bind to `ws_host`). If `ws_port` or `ui_port` is already in use, is not a whole number in range (`ws_port` 1 to 65535, so 0 is refused; `ui_port` 0 to 65535), if `ws_host` is not an address of this machine, or if `ui_port` equals `ws_port` (and is not 0), the bridge prints one line (`av_viz_bridge: cannot start: ...`, naming the setting to change) and exits with code 2; a half-started WebSocket server is shut down first (`test_server.py`, `test_node.py`; stub ROS only). The busy-`ws_port` message now carries the operating system's own text, not a Python `OSError(...)` representation; the separate log line `[feed] websocket server stopped: OSError(...)` still appears before it. With `ui_port` not 0 and a `ui_dir` that has no `index.html`, the bridge logs a warning (the built-in UI would answer 404; the WebSocket feed is not affected).
- Every other setting is checked when it is read: a number must be a real number inside its range, a flag must be true or false, a mount must be 6 finite numbers, a topic must be a valid ROS topic name. A bad value stops the bridge with one line and exit code 2. The exception is the `labels.*` settings other than `labels.enabled`: there a bad value only turns the camera labels off (or, for `labels.unconfirmed` and `labels.miss_limit`, falls back to the default) and says why in the log. The accepted forms and the limits are in [Configuration](04-configuration.md); the list of what was tested is in [Status and roadmap](06-status-and-roadmap.md#start-up-checks-of-settings-and-ports).
- The viewer's `?ws=auto` means `ws://<page host>:8765` (`WS_URL` at the top of `app.js`). The WebSocket is `ws://`, not `wss://`, so the page must also be plain `http://`.
- Not checked: that `rclpy.spin(node)` uses a single-threaded executor. As far as is known that is the default, so the callbacks above run one at a time; there was no ROS to confirm.

### Camera-label path (optional, `labels.enabled: true`)

```
 ZED X One image  (sensor_msgs/Image, bgra8 in the demo; decoder accepts bgr8, rgb8, bgra8, rgba8, mono8)
     |
     v
 on_image  [main thread]      keep at most labels.max_fps (default 5) pictures per second; skip while
     |                        the detector is still loading; picture time t_img = now - age
     |                        (age = ROS clock - header stamp; 0.15 s assumed if the stamp is not on this
     |                        clock; plus labels.latency)
     v
 DetectorWorker  [thread "camera-detector"]   holds only the NEWEST picture (older ones are dropped and counted)
     |   decode -> letterbox to the model's input size (read from the model; 416 px for tiny and nano, 640 px
     |   for s, per fetch_detector.py) -> onnxruntime YOLOX -> decode grid
     |   -> class-aware NMS -> [Det2D(name, score, box)]                          camera_detector.py
     v
 camera_poll  [main thread, timer every 0.05 s]   takes the latest result once
     |   needs camera intrinsics (from camera_info, or labels.intrinsics)
     v
 Tracker.states_at(t_img)   LiDAR tracks moved BACK to the picture's time along their velocity
     v
 camera_fusion.fuse         8 corners of each LiDAR box -> pinhole projection (labels.mount, K)
     |                      -> 2D rectangle; IoU match with detections (>= 0.25, or 0.40 if the two
     |                      disagree on the kind of object); one-to-one, best first
     |                      also -> offsets for the mount check
     v
 Tracker.apply_camera       vote on the track's class; count clear-view misses
     v
 next tick: Tracker.shown_class = merge_class(LiDAR class, camera class), or per labels.unconfirmed
            (keep / unknown / drop) for boxes the camera clearly should see and does not   -> "cls" in the JSON
 every 60 s at most: "camera mount check" log line with a suggested labels.mount yaw/pitch
                     (only when the suggested correction is over 1 degree)
```

Each box was checked against `ros2_bridge.py`, `camera_detector.py`, `camera_fusion.py` and `bridge_core.py`. The `--with-camera` demo ran this path end to end with a stand-in detector (the log showed "camera detector ready", 35 to 43 pictures processed per 5 s, and 1.4 to 3.2 LiDAR boxes matched per picture). The real YOLOX model was not run in this path. Only the six COCO classes person, bicycle, motorcycle, car, bus and truck, and the three street-furniture names bench, potted plant (`planter`) and stop sign (`sign`), give a class; any other detection still confirms that a LiDAR box is a real object but names nothing (`COCO_TO_UI` in `camera_fusion.py`). The furniture names are weak: they never overrule a LiDAR vehicle, person or tree. More detail is in [Camera labels](03-camera-labels.md).

## Coordinate frames and units

**The ego frame.** x forward, y left, z up. Metres. Angles in radians in the JSON, **degrees in the parameter file**. Yaw is counter-clockwise seen from above: 0 means pointing along +x, positive means turning to the left, the value is wrapped to -pi..pi (`wrap` in `bridge_core.py`; box corners in `box_corners` in `camera_geometry.py`). The viewer rotates each model about z by that same value (`updateObjects` in `app.js`) and its models point their nose along +x, so the two agree.

**Velocity in the JSON.** `vx`, `vy` are the object's velocity over the ground, written along the ego axes (a parked car has `vx = 0`). The viewer subtracts the ego speed itself. `ego.speed` is in m/s. The message format is in [Viewer](01-viewer.md).

**Where the origin is.** The origin is on the ground (z = 0). In x and y it is *whatever point you choose when you write the mount numbers*. The code makes two assumptions about it that you must not miss:

1. The viewer draws the ego vehicle (the project owner's go-kart, `models/gokart.glb`, 1.653 x 1.295 m; the sedan if the file is missing) **centred on the origin** (`main()` in `app.js` puts it at (0, 0); its model is centred in x and y). It is drawn at its true size whatever `ego.length` / `ego.width` say, and with the kart drawn the lead-gap label is measured from the DRAWN kart's nose (half its own length, 0.827 m), so the 4.7 default does not misplace the label. Those two numbers then only size the bridge's self-return box (next point) and the sedan fallback; for the go-kart they should still be set to about 1.65 and 1.3 so the box matches the vehicle, but the defaults (4.7 x 1.95) are unchanged in the project and changing them alters which returns the detector sees.
2. The bridge removes the car's own LiDAR returns in a box **centred on the origin**: points with |x| < length/2 + 0.15 and |y| < width/2 + 0.15 and z < 2.0 are dropped (`to_ego` in `bridge_core.py`). With the defaults (4.7 m by 1.95 m) that is |x| < 2.5 m and |y| < 1.125 m.

**The origin/footprint trap.** `bridge_params.yaml` (see its comment under "EGO FRAME") defaults to an origin on the ground *under the camera*, with the LiDAR at x = -0.20. That is a good origin for the camera maths, but the viewer and the self-filter both assume it is the middle of the vehicle. If the camera is *c* metres ahead of the middle of the vehicle, then:

- the real body spans x from -(L/2 + c) to (L/2 - c) (L = `ego.length`), but the self-filter covers -(L/2 + 0.15) to +(L/2 + 0.15). The rear *c* - 0.15 m of the body is not removed (if *c* is more than 0.15 m), and the LiDAR can report it as an object behind you. At the front the opposite happens: real objects up to *c* + 0.15 m ahead of the real front bumper are removed with the car's own returns (if they are lower than 2 m);
- the viewer draws the car *c* metres too far forward, so the "gap" label to the car ahead (`updateObjects` in `app.js`, measured from the drawn front of the car) is *c* metres shorter than the true gap.

The fix, as `bridge/README.md` says: add the camera's distance ahead of the vehicle's middle (*c*) to every x in every mount in the params file, so that the origin sits at the vehicle's middle. The owner's numbers (sensors about 60 cm above ground, LiDAR about 20 cm behind the cameras) are guesses from memory, and *c* is not known yet. The box sizes above were derived by reading the code; the effect was not measured on a real car.

**What a mount means.** Both `lidar.mount` and `labels.mount` are `[x, y, z, roll, pitch, yaw]`: x, y, z in metres, roll, pitch, yaw in degrees. A mount is the **pose of the sensor's own frame expressed in the ego frame**, and it converts sensor points to ego points with

```
p_ego = R @ p_sensor + t          R = Rz(yaw) @ Ry(pitch) @ Rx(roll),   t = [x, y, z]
```

(`rot_rpy` and `Mount` in `bridge_core.py`). So `t` is where the sensor is, and z is the sensor's height above the ground. Signs (worked out from the rotation matrices in `rot_rpy`): positive yaw turns the sensor to the left; positive pitch tilts the sensor's forward axis **down**; positive roll lifts its left side. The viewer shows nothing of the mounts; they only matter inside the bridge.

- `lidar.mount` (default `[-0.20, 0.0, 0.60, 0.0, 0.0, 0.0]`): the MID-360's own frame. Which way its +X faces is something you check by eye on the real unit (`bridge/README.md` says it is marked only in a figure in the Livox manual; not checked here).
- `labels.mount` (default `[0.0, 0.0, 0.60, 0.0, 0.0, 0.0]`): the camera's **body** frame, written the ROS way: x forward out of the lens, y left, z up. The bridge converts that internally to the image frame (z forward, x right, y down) with `p_optical = (-y_body, -z_body, x_body)` and the usual pinhole `u = fx*X/Z + cx` (docstring of `camera_geometry.py`).
- `camera.<name>.mount` (stereo ZED path only, default `[0.0, 0.0, 0.60, 0.0, 0.0, 0.0]`): per `bridge_params.yaml`, the camera's left optical-centre frame (`<name>_left_camera_frame`). Not needed for your setup, and not checked against the ZED documentation.
- The LiDAR detector also uses the LiDAR's position (x, y of `lidar.mount`) to decide which side of a box the sensor cannot see (`LidarCfg.origin` in `lidar_objects.py`, set in `Bridge._setup`).

Defaults are rough guesses and the code says so. The bridge checks the LiDAR height and tilt for you (a log line every 15 s; see [LiDAR bridge](02-bridge-lidar.md) and [Deployment](05-deployment.md)).

**Odometry frames.** KISS-ICP poses are taken as the LiDAR's own frame (`Bridge._setup`: `odom_R = self.lidar_mount.R`). An odometry topic is read as the LiDAR's frame unless `ego.odom_frame: camera` is set.

**Other units.** Point clouds: metres. Image coordinates: pixels of the rectified image. Times inside the bridge: seconds on Python's monotonic clock; the `t` field in the JSON is `time.time()` (wall clock). The viewer does not read `t` (a search of `app.js` finds no use of it).

## Data flow and timing

Rates and limits below are from the code. Timings measured on the PC are marked as such; none was measured on a Jetson.

### Stage by stage

| Stage | Rate or limit | Where | Notes |
|---|---|---|---|
| LiDAR frames in | about 10 Hz, assumed | driver | The code and demo assume a 100 ms frame. The real driver rate was not checked. |
| Frame processing | one frame at a time, on the main thread | `Bridge._take_cloud` | The detector's per-cluster work (box fit, vehicle gate, kinds) costs about 1.6 ms per cluster on the PC, so 100 or more clusters in one frame can pass 100 ms. In the demo runs (PC, fake sensors, no KISS-ICP) the status line showed 16 to 36 ms per frame as "cloud processing", against a budget of 100 ms (other programs were running on the PC). Not measured on a Jetson. |
| Warning if too slow | above 80% of the frame interval (80 ms at 10 Hz) | `Bridge._status` | At most once per 30 s. |
| Odometry | once per LiDAR frame | `Bridge._take_cloud` | Speed is smoothed (alpha 0.35), reads 0 after 1.0 s without new poses, and a sample implying more than 60 m/s (`MAX_SPEED`) or 3 rad/s (`EgoEstimator.MAX_YAW_RATE`) is rejected (`EgoEstimator.update_pose` in `bridge_core.py`). With `ego.fixed_speed` there is no odometry: the yaw rate is 0 and the path arc is straight. |
| Points sent | at most 8000 per message, voxel 0.25 m | `lidar.max_points`, `lidar.voxel` in `bridge_params.yaml` | Dropped from the message if the last cloud is older than 0.5 s (`Bridge.tick`). The viewer draws at most 30,000 (`MAX_PTS` in `app.js`); more valid points are cut silently. |
| Tracker | updated per LiDAR frame | `Tracker` in `bridge_core.py` | Tracks need 2 updates before they are shown (`min_hits=2`; LiDAR tracks 3). A track with no update for 0.8 s is deleted (`timeout=0.8`; LiDAR tracks 0.64 s). |
| World-state tick | 10 Hz (`rate_hz`) | `Bridge.tick` | Each object is moved forward by the time since its last update, at most 0.3 s (`Tracker.snapshot`). |
| Path arc | per tick | `predicted_path` in `bridge_core.py` | Constant-curvature arc from the measured yaw rate; points every 3 m, up to 60 m, at most a quarter turn; empty while reversing faster than 0.3 m/s. |
| Ground check | every 15 s (`lidar.ground_check_period`) | `Bridge._take_cloud`, `Bridge.ground_check` | Log line only (the mounting check; not the ground layer). |
| Ground layer (experimental, off by default) | one update per LiDAR frame, one grid sent about every 0.5 s (`ground.rate_hz` 2.0) | `Bridge._ground_update`, `Bridge._attach_ground`, `ground_surface.py` | On the development PC: classify 1.6, 3.4 and 7.3 ms and update 2.8, 4.7 and 8.5 ms for 9k, 20k and 50k points, included in the cloud processing time and shown separately in the status line. Not measured on a Jetson. |
| Structures layer (on by default) | one update per LiDAR frame (a fit is spread over several frames, one stage per frame); the outlines go into every message that has a fresh cloud, advanced to the send time by at most 0.3 s | `Bridge._struct_update`, `Bridge._attach_structures`, `structures.py` | On the development PC: mean 6.0 ms, 99th percentile 12.9 ms, worst 16.6 ms per frame for the layer's update alone; grid 11.5 MB at the default range. Included in the cloud processing time and shown separately in the status line. Not measured on a Jetson. |
| Status log | every 5 s | `Bridge._status` | Counts per topic, tracks, speed, processing time, clients; warns about silent topics (at most every 30 s per topic). |
| Camera pictures to the detector | at most `labels.max_fps` (5; the code never goes below 0.5) | `Bridge._init_labels`, `Bridge.on_image` | Newest picture only. |
| Camera results taken | polled every 0.05 s | `Bridge.camera_poll` | |
| Detector speed | `bridge/README.md` gives about 60 ms (Tiny, 2 threads) on a desktop; not verified here. | | The demo's stand-in detector sleeps about 30 ms and the status line showed 33 to 42 ms for it; that is the stand-in, not YOLOX. Not measured on a Jetson. |
| Viewer input cleaning | once per message | `cleanMessage` in `sanitize.js` | Limits per list and per value are in [Viewer](01-viewer.md). Cost measured in Node on a worst-realistic message (30,000 points, 200 objects, 4 lanes): about 0.8 ms median, against about 8.8 ms for `JSON.parse` of the same text. Not measured in a browser or on a Jetson. |
| Viewer | one render per display refresh (three.js animation loop) | `main()` in `app.js` | The README says 60 fps; not measured. The drawn position is the extrapolated message position plus an offset that decays at 8 per second (3 for objects judged fixed); an object is treated as lost after 0.35 s without an update, then fades out in about 0.25 s (`updateObjects`). Each frame is wrapped: a frame that throws is counted and the next one still runs. |
| Viewer connection | reconnects every 1 s after a drop | `connectWS` in `app.js` | Status pill: "WAITING <url>" before the first message (also what stays when the Origin check refuses the page: the bridge closes the connection with code 1008 and the page retries), "NO DATA" after 1 s without one, "RECONNECTING" if the socket closed while data was still recent (`updateStatus`). For 1 s after anything was dropped the pill starts with `DATA ERRORS · `, in every state. `VIEWER ERROR · see console` shows while frames throw. |

### Delays the code accounts for, and the ones it does not

Accounted for:

- **Camera picture age.** The ZED wrapper is expected to stamp pictures at capture time on the computer's clock (`bridge/README.md`, from the wrapper's source; not tested with a camera). The bridge computes `age = ROS clock - stamp`. If the age is outside -0.05 s to 1.5 s, or there is no stamp, it logs a warning and assumes 0.15 s. `labels.latency` is added in both cases (`Bridge._image_time`).
- **LiDAR tracks moved back to the picture's time** before matching (`Tracker.states_at`, limited to 1.5 s).
- **Motion during a LiDAR scan.** KISS-ICP is given per-point timestamps (`deskew` on by default) when the point cloud has a usable `timestamp` field (`cloud_timestamps` in `bridge_core.py`; `KissOdometry.register` in `lidar_odometry.py`).
- **Time since the last update**, both in the bridge (up to 0.3 s per object) and again in the viewer (up to 0.3 s: it moves each object by its velocity minus ego speed, and shifts lanes and path back by ego speed; `updateObjects` and the animation loop in `app.js`). The viewer uses the optional `ego.yaw_rate` for objects and structures only (lanes, path, lights and points ignore it).
- **Clock differences between sensors.** Odometry uses the message's own stamp (so jitter in callback timing does not matter); tracking uses arrival time (`Bridge._take_cloud`).

Not accounted for:

- The time a LiDAR frame takes to build (up to 100 ms), the driver and DDS delay, and the bridge's own processing time (16 to 36 ms in the PC demos) are not subtracted from LiDAR detections. A detection is stamped when the callback starts.
- Network delay, JSON parsing and rendering in the browser.
- No end-to-end latency has been measured anywhere in this project.

## File map

Line counts were taken with `wc -l` on the files as they stand. Every source file below that existed in the first version of this page was opened and read, except the 3D model and image binaries, the three.js library files and the four JavaScript test files in `tests/` (`sanitize.test.mjs`, `viewer_filter.test.mjs`, `trees.test.mjs`, `viewer_e2e.mjs`). The files added or changed by the vehicle-evidence and crowns update (`crowns.py`, `vehicle_evidence.py`, their four test files, and the changed parts of `app.js`, `sim.js`, `bridge_core.py`, `ros2_bridge.py`, `lidar_objects.py` and `bridge_params.yaml`) were read in the parts named in these documents and checked by search against the text, not read line by line for this page. For the 3D model and library files the header and (for `.glb`) the embedded JSON were read. For the JavaScript test files only the header comments and the lists of scenarios or test titles were read for this page; their line counts come from `wc -l`, and the counts of tests and assertions come from the test runs, not from reading the files. Line counts drift when files change; function names are the stable references.

### Directory tree

```
Tesla 3d visualiser/
  index.html            page shell
  app.js                viewer
  sanitize.js           cleans each message before it is drawn (no DOM; also runs in Node)
  sim.js                built-in simulator
  feed_example.py       generic WebSocket feed template
  README.md             project README (see note on its first line, below)
  CREDITS.md            third-party code, assets, references
  DOCUMENTATION.md      documentation entry page (links into docs/)
  bridge/
    README.md           bridge README (long)
    bridge_params.yaml  ROS parameters
    ros2_bridge.py      the ROS 2 node (entry point)
    bridge_core.py      geometry, classes, tracker, ego motion, point clouds, message
    lidar_objects.py    LiDAR-only object detector (vehicle gate, kinds)
    ground_surface.py   experimental ground layer: paved vs grass from intensity (off by default)
    structures.py       building / facade outlines from wall evidence over several frames (on by default)
    crowns.py           tree crowns: an accumulated crown map, one bounded box per crown (on by default)
    grey_gate.py        the grey gate: which unknown / small structure boxes are drawn (rules only, no numpy; on by default)
    vehicle_evidence.py the per-frame signs against a vehicle label (the evidence over time is in bridge_core.py)
    lidar_odometry.py   KISS-ICP wrapper
    camera_geometry.py  pinhole projection of boxes
    camera_fusion.py    match 2D detections to LiDAR boxes
    camera_detector.py  YOLOX through onnxruntime, worker thread
    fetch_detector.py   download a YOLOX model with a hash check
    feed_server.py      WebSocket server + UI file server
    detector_models/    (does not exist until fetch_detector.py runs)
    tests/
      test_core.py  test_camera.py  test_camera_detector.py
      test_lidar_objects.py  test_ground_surface.py  test_structures.py  test_node.py  test_server.py  test_replay_video.py
      test_vehicle_evidence.py  test_vehicle_evidence_time.py  test_foliage_tidy.py  test_crowns.py  test_grey_gate.py
      ros_stubs.py  lidar_sim.py  drive_sim.py  demo_fake_sensors.py
      replay_recording.py   plays a recorded LiDAR run through the bridge (a tool, not a test)
      replay_video.py       serves the recording's camera pictures for replay_recording.py --video
  tests/
    sanitize.test.mjs   150 Node tests of sanitize.js
    structures.test.mjs  43 Node tests of the structures arithmetic cut out of app.js
    trees.test.mjs      20 Node tests of the tree and bush drawing (cut out of app.js) and of sim.js foliage
    viewer_filter.test.mjs  10 Node tests of the object filter cut out of app.js
    viewer_e2e.mjs      391 assertions (scenarios S0 to S22): the real page in headless Chrome
  tools/
    stl_to_glb.py       converts the owner's chassis CAD (an STL file, private, not in the project) to models/gokart.glb
  models/
    sedan.glb suv.glb van.glb delivery.glb cone.glb          (Kenney)
    pedestrian.glb rider.glb bicycle.glb                      (Quaternius)
    gokart.glb                                                (the ego vehicle: the project owner's go-kart, from their CAD; tools/stl_to_glb.py)
    Textures/colormap.png
    KENNEY-LICENSE.txt  QUATERNIUS-POSED-HUMANS-LICENSE.txt
    street/             8 Kenney CC0 GLB models in four kit folders (nature, roads, suburban, retro), each with its License.txt
  vendor/
    three.module.min.js  THREE-LICENSE.txt
    OrbitControls.js
    loaders/GLTFLoader.js
    utils/BufferGeometryUtils.js
```

There is no `__pycache__` folder because everything was run with `python -B`. The `docs/` folder (this documentation) is not shown.

### Viewer and top level

| File | Lines | What it is |
|---|---|---|
| `index.html` | 50 | Page shell. A full-window canvas, the heads-up display (speed in the middle, unit, a fixed "P R N D" row with D highlighted, a status pill, a help line, a gap label, the hidden camera-video panel), and an import map that points `three` at `./vendor/three.module.min.js`. Loads `app.js` as a module. |
| `app.js` | 1815 | The viewer. Builds the scene, loads the GLB models and greys them, opens the WebSocket (or starts `sim.js` when no `?ws=` is given), passes every message through `parseFeed` and `cleanMessage` from `sanitize.js`, counts what was dropped and shows it in the status pill, smooths and extrapolates objects with a feed-forward filter (the extrapolated message position plus a decaying offset; the block marked `// <viewer-filter>`; NaN-safe), draws lanes, path, lights and the point cloud, runs the camera and keys (V views, P points, G ground, B video, U units, double-click reset), and computes the lead-vehicle gap and tint (any class can be the lead, on purpose), draws the optional `ground` grid as one textured plane (key `G` toggles it, hidden 3 s after the last grid), draws the optional `structures` list as one extruded shape per building or wall (the block marked `// <viewer-structures>`: follow, fade, lead search; and the prisms below it), and draws the 12 street-object classes (`tree`, `bush`, `pole`, `bench`, `wall`, `building`, `fence`, `barrier`, `bin`, `planter`, `sign`, `bollard`, with aliases) from `models/street/` or procedural fallbacks. Each render frame is wrapped so one exception does not stop the loop, and a camera that has gone non-finite is reset (the `OrbitControls` object is recreated if needed). Six URL parameters beyond `ws`: `wsport`, `noise=0` and `foliage=clean\|messy\|off` for the simulator, and `video` / `video_on=0` / `lag` for the optional side-by-side camera video panel (left half of the page; each picture is requested as a plain image about every 100 ms and drawn on a canvas, the last one kept for up to 1 s; keys `B`, `,` and `.`). Since the crowns update it also draws a tree or bush as bounded crowns (the `<viewer-trees>` block: `CROWN`, `CROWN_SPEC`, `NO_PLATE`; one uniform-scale crown, a wide box as a row on a fixed lattice, at most 11 per row and 55 in all, no footprint plate under a tree, bush or pole) and searches for the lead object by the crowns it draws. |
| `sanitize.js` | 372 | Pure ES module, no DOM, no three.js. `parseFeed(text)` (accepts bare NaN and Infinity by replacing them with a marker), `cleanMessage(raw, {maxPoints})` (per-field checks and caps, including the optional `ground` grid, which is dropped whole when bad, and the optional `structures` list (at most 64 shapes of 64 vertices; a structure with one bad vertex is dropped whole); returns a new object and a count of what was dropped, by kind; never throws), `LIMITS`, `NONFINITE_MARK`. Imported by `app.js` and by the Node tests. The bridge's file server must serve it (`UI_FILES` in `feed_server.py`), and so must any other copy of the UI. |
| `sim.js` | 404 | `Sim` class: a three-lane curving road (four lane lines), traffic driven by the Intelligent Driver Model, cut-ins, a crossing pedestrian, a cyclist, a traffic light, buildings and walls beside the road (sent as `structures`), and fake LiDAR points. Emits one message per step; `start(10)` runs it at 10 Hz. It has no DOM use and also runs in Node (Node printed a harmless module-type warning). Its objects carry an extra `speed` field that the bridge does not send. It also puts a 14 m hedge of 10 bushes, two lone trees and a stand of 6 trees in every 420 m of road, with LiDAR points on the crowns, in three modes chosen by `?foliage=clean\|messy\|off` (`clean` is the default). |
| `feed_example.py` | 74 | Template feed: a fake straight road at 10 Hz on `ws://127.0.0.1:8765` (hard-coded; the start-up message prints `localhost`). Replace `build_world_state()` with your own source. Needs `websockets`. |
| `README.md` | 125 | Project README. It says the viewer does no perception and that the bridge in `bridge/` does a simple LiDAR-based detection and tracking, and its file list names the bridge files. |
| `CREDITS.md` | 77 | Third-party code, assets, references, the disclaimer. |
| `DOCUMENTATION.md` | 217 | Entry page: what exists, how much is proven, what is left, how to run and deploy it, with links into `docs/`. |

### Bridge (`bridge/`)

| File | Lines | What it is |
|---|---|---|
| `ros2_bridge.py` | 1357 | The ROS 2 node `av_viz_bridge`, the only file that imports ROS. Reads every setting through typed readers (`_num`, `_text`, `_topic`, `_ident`, `_seq`, `_strings`, `_mount`, `_camera_list`, `_flag`, and `_choice` for the four word-choice settings); a bad value raises `ConfigError`. Also checks port numbers, unknown setting names and `strict_settings`, then starts the servers. `Bridge.__init__` does that and calls `Bridge._setup`, which subscribes (QoS best-effort, depth 3) and creates the timers (tick, camera poll, status); if anything fails after the servers started, `Bridge._abort` stops the servers, the camera-label worker thread and the node, so no port or thread is left. `main()` turns start-up failures into one stderr line and an exit code (2 for a setting problem, 1 plus a traceback for an unexpected error, 130 for Ctrl-C). The optional layers have their own parts in this file: `_init_ground`, `_ground_update` and `_attach_ground` for the ground layer, and `_init_structures`, `_struct_motion`, `_struct_update` and `_attach_structures` for the structures layer (a `structures` field in every message that has outlines and a fresh cloud). All logic is delegated to the files below. Run as a script; it is not a ROS package. It also builds the crowns layer, the vehicle-evidence flags and the tracker foliage settings from the `crowns.*`, `lidar_objects.vehicle_evidence*` and `tracker.*` settings (a bad value of these never stops the bridge), vets the `alt` boxes (`_vet_alt`) and adds the crowns figure to the status line. |
| `bridge_core.py` | 1440 | No ROS imports, only numpy. `Mount` and rotation helpers; ZED label mapping (`map_label`) and `merge_class`; `detections_from_zed`; `Tracker` (with the LiDAR steadiness rules, see [LiDAR bridge](02-bridge-lidar.md#steadiness-of-lidar-tracks)); `EgoEstimator`; `predicted_path`; point-cloud parsing (`cloud_xyz`), `to_ego`, `thin`; `fit_ground` and `suggest_mount`; `cloud_intensity`, `to_ego_with` and `ego_motion` (support for the ground layer); `build_world_state`. It also holds `VehicleEvidence` (a vehicle label earned over time) and the tracker's foliage tidy (`FOL_*` constants: minimum age, nest merge, coast, sticky class, size and count caps). |
| `structures.py` | 1476 | The structures layer, numpy only, no ROS: `StructureMap` (a ground-fixed 0.25 m evidence grid in four height bands, a staged line fit by structure tensor and a sequential Hough transform, a segment tracker with hysteresis, chains with corners and steps, rings only when every wall was seen from outside, a 60 m window, `suppresses`, `advance`), `StructCfg` (every threshold). See [LiDAR bridge, 8b](02-bridge-lidar.md#8b-the-structures-layer-building-and-facade-outlines). |
| `crowns.py` | 959 | The tree-crown layer, numpy only, no ROS: `CrownCfg` and the crown map (foliage at least 1.5 m above the ground accumulated in a 0.5 m ground-fixed grid with a 40 s time constant, h-maxima split into crowns, strips cut into pieces, a size cap and a relief that clips overlapping boxes), `Det.fixed`, and the suppression of the tracker's tree and bush boxes under a crown. Needs the ego motion. Sends no field of its own: the crowns go out as ordinary `tree` / `bush` objects with their own ids. |
| `grey_gate.py` | 237 | The grey gate, plain Python (no numpy, no ROS): `GreyCfg` (every threshold), `decide` (why a grey box is not drawn yet, or None), `merge` (two touching grey boxes are one), `gap` (the true distance of two rectangles), `in_path` / `time_to_contact` (the car's predicted path, the same arc as `core.predicted_path`). Used by `Tracker._grey_gate` in `bridge_core.py`. |
| `vehicle_evidence.py` | 114 | The signs of one frame against a vehicle label, numpy only: too few points, too narrow, too tall, not a slab, foliage-like scatter (`assess`, and the fields of `vehicle_aux`). The evidence over time is `VehicleEvidence` in `bridge_core.py`. |
| `lidar_objects.py` | 467 | LiDAR-only detector: per-cell ground removal, 2D clustering of occupied cells (scipy if present, else a built-in union-find), a rectangle fit, class from footprint and height, the vehicle gate (`vehicle_veto`), the naming of non-vehicles (`cluster_kind`, `eigen_features`, `rect_planarity`) and completion of partly seen vehicle boxes to a typical size (van, truck and bus only with 20 or more points). Class sizes in `NOMINAL`; all thresholds in `LidarCfg`. It also builds the visible-extent `alt` box of a vehicle-shaped cluster that has not yet earned its label (`alt_view`) and calls the per-frame signs in `vehicle_evidence.py`. |
| `ground_surface.py` | 307 | The experimental ground layer, numpy only: `classify_ground` (one frame), `SurfaceMap` (votes moved with the ego motion), `encode_ground` / `decode_ground` (the `ground` message field). Reads no ROS. |
| `lidar_odometry.py` | 49 | `KissOdometry`: calls the `kiss-icp` library in-process and returns a pose per frame. Raises `ImportError` with an install hint if the library is missing. |
| `camera_geometry.py` | 147 | `Intrinsics` (from `CameraInfo`), `CameraModel` (project points and boxes), `box_corners`, `iou`, `overlap_frac`. |
| `camera_fusion.py` | 246 | `fuse()` (match LiDAR boxes to 2D detections), `merge_riders`, `MountCheck`, `FusionCfg` (all matching thresholds), `COCO_TO_UI` (the nine COCO names that give a class). |
| `camera_detector.py` | 314 | `decode_image` (ROS Image to BGR array, no `cv_bridge`), letterbox, YOLOX output decode, NMS, `pick_providers` (CPU, CUDA, TensorRT), `YoloxOnnx`, and `DetectorWorker` (the background thread; its `stop()` is safe on a worker that was never started). |
| `fetch_detector.py` | 78 | Downloads `yolox_tiny.onnx` (default), `yolox_s.onnx` (`--model s`) or `yolox_nano.onnx` (`--model nano`) into `bridge/detector_models/` and checks a pinned SHA-256; a download that does not match is deleted and never moved into place. Options: `--model {nano,s,tiny}`, `--dest`. |
| `feed_server.py` | 356 | `FeedServer`: websockets server (with the Origin check: `check_origin()`, close code 1008) and a minimal HTTP server that serves only `/`, `/index.html`, `/app.js`, `/sim.js`, `/sanitize.js`, `/vendor/...` and `/models/...`, with `Cache-Control: no-store` and no directory listings. A start failure (busy port, `ws_host` that is not an address of this machine, impossible `ui_port`) is raised as a plain-text `RuntimeError` that names the setting to change. |
| `bridge_params.yaml` | 221 | Every parameter with its default (node name `av_viz_bridge`); its header comment says what a bad value does. See [Configuration](04-configuration.md). |
| `README.md` | 319 | Bridge README. Setup, mounting, limits, camera labels, testing, exposure. |

### Tests and demo (`bridge/tests/`)

| File | Lines | What it is |
|---|---|---|
| `test_core.py` | 823 | Mount maths, ZED parsing, tracker, ego motion, point clouds and the ground check, plus regression tests, the support code of the ground layer and `LidarTrackSteadiness` (6), `LidarTrackLifetime` (8: carried-along fixed boxes, which keep their place and heading while the ego turns, the 1.2 s coast, the shadow rule), `LidarClassVote` (8) and `PublishedOutputHysteresis` (8: dead zones and slew of the published position, heading and size), all on synthetic detections, plus a test that the message carries `ego.yaw_rate`. 73 tests in all. Also defines helpers other tests import. |
| `test_camera.py` | 422 | Camera geometry, `merge_class`, the fusion logic, and the tracker's camera votes. |
| `test_camera_detector.py` | 251 | Image decoding, YOLOX decode and NMS with synthetic output, the worker thread. |
| `test_lidar_objects.py` | 256 | The LiDAR detector on simulated MID-360 frames: boxes, classes and speed, the vehicle gate and the object kinds (25 tests). |
| `test_structures.py` | 855 | The structures layer on simulated scenes (48 tests: walls, an alley, an L corner, a recessed bay, ego turns, odometry jumps, rings and the rule for closing them, the window and the caps, the staged fit, the segment tracker, `suppresses`, `advance`), through the same `process_cloud` and detector as the bridge. About a minute on a busy PC. |
| `test_vehicle_evidence.py` | 265 | 21 tests of the signs of one frame (`Scenes` 9, `Rules` 7, `AuxAndAlt` 5). |
| `test_vehicle_evidence_time.py` | 703 | 64 tests of the evidence over time: the moved, steady and fast routes, loss, the `alt` box, the settings. |
| `test_foliage_tidy.py` | 236 | 21 tests of the tracker's foliage tidy. |
| `test_grey_gate.py` | 688 | 53 tests of the grey gate: the rules as functions with an edge on both sides of every threshold, the tracker's use of them (points, lowest point, hold, path, merge), what the detector gives it (`Det.npts`, `Det.lo` from `lidar_objects.detect` on a simulated cluster) and the two context queries of the crown and structure maps. |
| `test_crowns.py` | 689 | 39 tests of the crowns layer on ray-cast scenes (about 4 minutes in all). |
| `test_ground_surface.py` | 499 | The ground layer on synthetic frames: classification, low-score and obstacle flags, ego-motion registration, the wire format, odd input, timing (29 tests). |
| `test_node.py` | 1872 | The real `Bridge` class with stub ROS modules and the real WebSocket server: ZED path, LiDAR-only drives, camera labels, and the start-up checks (a wrong kind of value, an out-of-range number, a bad mount, topic name or camera name, tried with dozens of bad values, with the servers checked to be closed again; bad choice values; busy or impossible ports; unknown setting names; `strict_settings`; the "no settings were given" warning; duplicate camera names; bad `labels.*` settings turning labels off; the `labels.miss_limit` fallback; ROS refusing a topic name; a failed start stopping the servers, the label worker and the node; KISS-ICP that will not start; a `ui_dir` without `index.html`; and `main()` printing one line and exiting with code 2, or 130 for Ctrl-C, or one line plus a traceback and exit code 1 for an unexpected error). It also holds the ground-layer tests (`GroundLayerTest`, 15) and the structures-layer tests (`StructuresLayerTest`, 16) and imports `CloudTests` from `test_core.py`, so those 4 tests run twice; that is why the loader counts 569 runs while the files define 4 fewer distinct tests (`test_camera.py` 41, `test_camera_detector.py` 16, `test_core.py` 73, `test_crowns.py` 39, `test_foliage_tidy.py` 21, `test_grey_gate.py` 53, `test_ground_surface.py` 29, `test_lidar_objects.py` 25, `test_node.py` 91 (that includes the 4 imported ones), `test_replay_video.py` 12, `test_server.py` 36, `test_structures.py` 48, `test_vehicle_evidence.py` 21, `test_vehicle_evidence_time.py` 64); the last full run is described in the first section of this page. Its ports are 38765 plus an offset of up to 85 (38850 is the last of these), and 95 to 104 for the Origin-settings tests (38860 to 38869); `test_server.py` uses 38851 to 38855 for its Origin tests. In those runs: `NodeTest` 2, `LidarOnlyTest` 3, `CameraLabelsTest` 39, `GroundLayerTest` 15, `StructuresLayerTest` 16, `OriginSettingsTest` 12 and the 4 imported `CloudTests`; the newest are the tracker-settings test (`CameraLabelsTest`) and the vehicle-evidence setting test (`StructuresLayerTest`). |
| `test_server.py` | 646 | `FeedServer`: the Origin check (the rules as a table, real handshakes, no frame for a refused page), only UI files served, port in use raises (with the operating system's text, not a Python `OSError(...)` repr), a `ws_host` that is not an address of this machine raises a clear error, UI port in use raises and leaves no WebSocket server running (the test waits up to 3 s for the WebSocket port to be free again), a `ui_port` of 70000 gives the same clear error, stale frame not replayed, viewer cap. |
| `test_replay_video.py` | 163 | 12 tests of `ReplayVideo` on a temporary folder of fake pictures: nearest picture, none only before the first or after the last picture, a gap between pictures is never black, the clock running on between calls, the page's own lag, the HTTP answer (200, 204, 404 for anything but `/current.jpg`), 127.0.0.1 only, the separate process on the shared clock, a start error reported, refused inputs. |
| `ros_stubs.py` | 81 | Stand-ins for `rclpy` (including `rclpy.executors`), `rcl_interfaces`, `sensor_msgs`, `nav_msgs`, `zed_msgs`. Model only the calls the bridge makes. `FakeNode` lists the given settings through the private `_parameter_overrides` property (name to object with `.value`, as Humble is believed to do; not confirmed) and, like real `rclpy`, refuses to declare the same setting twice (`ParameterAlreadyDeclaredException`). A separate test covers a newer `rclpy` with a public `get_parameter_overrides()`. |
| `lidar_sim.py` | 48 | Ray-cast simulator of a MID-360 (360 degrees by -7 to +52 degrees, about 20,000 returns per 100 ms, 40 m reach, random ray directions, not the real scan pattern). |
| `drive_sim.py` | 39 | A static world (walls, parked cars, poles) viewed from a moving ego, for odometry tests. |
| `replay_recording.py` | 337 | Plays an exported LiDAR recording (and its odometry) through the real `Bridge` class on the stub ROS modules and serves the viewer. Options include `--start`, `--seconds`, `--loop`, `--speed`, `--merge`, `--mount`, `--set NAME=VALUE`, `--ground` and `--video [left|right]` (with `--video-port`, default 28001, `--video-lag`, default -0.04, and `--video-offset`, default 0.0: the recording's own camera pictures for the viewer's side-by-side panel). Uses ports 28765 and 28000. The recording is only read. After a replay that does not loop ends, the picture clock stays at the last scan played; a `--video` start that fails releases the clock's shared memory. See [Testing](07-testing.md#replaying-a-recording). |
| `replay_video.py` | 203 | `ReplayVideo`: for `replay_recording.py --video`. Reads `<export>/zed_left/` (or `zed_right/`) `index.npz` (stamps and file names) and serves the picture nearest in time to the replayed moment (the clock runs on between scans and, after a replay that does not loop has ended, stays at the last scan played; the nearest picture while the camera was running, however far away) at `http://127.0.0.1:<port>/current.jpg` (204 only more than 0.5 s before the first or after the last picture). The server is its own process; the replayed time reaches it through shared memory. Only that one URL, 127.0.0.1 only, the recording is only read. On Windows the server no longer sets `SO_REUSEADDR`, so a taken port is an error instead of a silent second bind. |
| `demo_fake_sensors.py` | 263 | Runs the whole bridge on fake sensors with the stub ROS modules and serves the viewer. Options (from `--help`): `--seconds`, `--ws-port` (default 28765), `--ui-port` (default 28000), `--with-camera`, `--with-zed`, `--yaw-error` and `--unconfirmed {keep,unknown,drop}` (both only with `--with-camera`). Ego speed is fixed at 10 m/s. |

### Viewer tests (`tests/`)

| File | Lines | What it is |
|---|---|---|
| `sanitize.test.mjs` | 2234 | 150 `node:test` tests of `sanitize.js` alone: bad values per field, `parseFeed` repair, caps and limits at both ends, lane strips, path stopping, the points buffer, getters that read once or throw, sparse arrays of length 4294967295 (child processes, 20 s kill), run-time guards, a seeded fuzz, the simulator and a bridge-shaped message. No ports. About 26 s. |
| `structures.test.mjs` | 655 | 43 `node:test` tests of the viewer's structures arithmetic: the block of `app.js` between `// <viewer-structures>` and `// </viewer-structures>` is cut out of the file and run in Node (vertex clean-up, mitred strips, ear-clipping triangulation, the prism faces, the follow with the exact ego arc, the fade, hostile input, a timing test, the lead search, the simulator's buildings). No browser, no ports. About 2 s. |
| `trees.test.mjs` | 300 | 20 `node:test` tests of the tree and bush drawing (the `<viewer-trees>` block of `app.js` cut out and run in Node: the crown spec, the lattice, the caps of 11 per row and 55 in all, the plate rule) and of the simulator's foliage in `sim.js` (`clean`, `messy`, `off`). No browser, no ports, about 7 s. |
| `viewer_filter.test.mjs` | 194 | 10 `node:test` tests of the viewer's object filter: the block of `app.js` between `// <viewer-filter>` and `// </viewer-filter>` is cut out of the file and run in Node. No browser, no ports, under 1 s. |
| `viewer_e2e.mjs` | 2130 | 391 assertions in scenarios S0 to S22 (S22 the shipped default, the kart as the ego, through the real pipeline; S21 the ego go-kart; S16 the ground layer, S17 one object of every class, S18 the side-by-side camera video, S19 the structures layer, S20 the trees and bushes drawn as crowns; the total is from the last run on the final code). Starts its own static server (38901), headless Chrome or Edge with remote debugging (38902) and software WebGL, and an idle WebSocket listener (38909), then drives the page over the DevTools protocol. Needs Node only (global `WebSocket` and `fetch`, no npm packages). About 60 s in an earlier run (S0 to S20); not timed since S21 and S22 were added. Options: `--root`, `--port`, `--debug-port`, `--ws-port`, `--chrome <path>` (default `C:\Program Files\Google\Chrome\Application\chrome.exe`, or Edge), `--shot <png>`, `--timeout`, `--only S8,S12`. It kills only the Chrome it started. Run only on headless Chrome here (159 in earlier runs). |

How to run them (from the project folder). More in [Testing](07-testing.md).

```bash
python3 -m unittest discover -s bridge/tests
python3 bridge/tests/demo_fake_sensors.py --seconds 30
node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/sanitize.test.mjs
node tests/viewer_e2e.mjs
```

The tests use fixed ports on 127.0.0.1 (38765 to 38869 for `test_node.py`; 38770, 38772, 38773, 38774 and 38071 for the older tests of `test_server.py` and 38851 to 38855 for its Origin tests; 38901, 38902 and 38909 for `viewer_e2e.mjs`; the exact list is in [Testing](07-testing.md)). Two test runs at the same time collide, so never run two suites at once. `sanitize.test.mjs` and `viewer_filter.test.mjs` use no ports. The demo and the replay tool use 28765 and 28000 by default; use `--ws-port` and `--ui-port` to change them.

### Tools (`tools/`)

| File | Lines | What it is |
|---|---|---|
| `stl_to_glb.py` | 429 | Converts the project owner's go-kart chassis CAD (a binary STL in millimetres; private, not in the project) to the compact `models/gokart.glb`: welds vertices, drops degenerate triangles and stray fragments, turns the kart's front to +x, removes the CAD assembly's yaw, levels the kart (a plane through the four tyre bottoms is made horizontal by one rigid rotation, about 2.13 degrees of pitch; `--no-level` skips it), decimates each part with quadric decimation, splits normals at sharp edges and writes a one-material GLB. Needs numpy, scipy and `fast_simplification` (`--lib DIR`). Run with `python -B -I`; it takes one to two minutes (66 and 93 s in two runs, about 45 s in the latest). Not needed to run the viewer. See `CREDITS.md` for how it was run and the licences. |

### Assets

| File | Size (bytes) | What it is |
|---|---|---|
| `models/sedan.glb`, `suv.glb`, `van.glb`, `delivery.glb`, `cone.glb` | 172,216; 207,572; 175,664; 240,264; 16,696 | Kenney Car Kit models for car, SUV, van, truck (delivery), cone. The `GLB` table in `app.js` maps class to file. |
| `models/gokart.glb` | 6,911,980 | The ego vehicle: the project owner's go-kart chassis, converted from their CAD by `tools/stl_to_glb.py` (233,197 triangles, 1.653 x 1.295 x 0.337 m). Loaded by `loadEgoKart` in `app.js`; the sedan is the fallback. See [Viewer](01-viewer.md#the-ego-vehicle) and `CREDITS.md`. |
| `models/Textures/colormap.png` | 12,371 | The Kenney colour map the car models use. |
| `models/pedestrian.glb`, `rider.glb`, `bicycle.glb` | 66,576; 66,576; 216,876 | Quaternius models, converted to GLB with a local script (the GLB headers say `obj2glb (local converter)`). The rider is placed on the bicycle in `app.js`. |
| `models/street/nature/` (`tree_oak.glb`, `plant_bushLarge.glb`), `models/street/roads/` (`construction-barrier.glb`, `road-sign-street.glb`), `models/street/suburban/` (`planter.glb`), `models/street/retro/` (`detail-bench.glb`, `detail-dumpster-closed.glb`, `wall-fence.glb`) | 14,644; 6,436; 7,052; 15,948; 20,368; 10,260; 5,056; 5,724 | Kenney Nature Kit 2.1, City Kit Roads 2.2, City Kit Suburban 2.0 and Retro Urban Kit 2.0 (CC0), for `tree`, `bush`, `barrier`, `sign`, `planter`, `bench`, `bin` and `fence`. Each kit folder has its own `License.txt`, and some have a `Textures/` folder. |
| `models/KENNEY-LICENSE.txt`, `QUATERNIUS-POSED-HUMANS-LICENSE.txt` | 696; 526 | Licence texts. |
| `vendor/three.module.min.js` | 670,681 | three.js r160 (the file's revision constant is "160"), minified. |
| `vendor/OrbitControls.js`, `loaders/GLTFLoader.js`, `utils/BufferGeometryUtils.js` | 29,868; 108,522; 31,906 | three.js examples, unminified. `GLTFLoader.js` imports `BufferGeometryUtils.js`, which is why the latter is vendored. |
| `vendor/THREE-LICENSE.txt` | 1,081 | MIT licence text. |

The viewer needs no internet: everything it loads is in `vendor/` and `models/`. Bus, motorcycle, `unknown`, `pole`, `bollard`, `wall` and `building` objects have no model and are drawn with simple shapes built in `app.js`; the other street classes use their GLB and fall back to a simple shape if it is missing.

## Technology and licences

The licence column is what the project's own files say, plus what could be read from packages installed on this PC. Nothing was looked up on the internet, so anything marked "not checked" is just the claim in `CREDITS.md`. This is not legal advice.

| Piece | What it is used for | Licence | Source of the statement |
|---|---|---|---|
| three.js r160 | 3D rendering | MIT | `vendor/THREE-LICENSE.txt` (copyright 2010-2023 three.js authors) and the SPDX header of `three.module.min.js`. |
| `OrbitControls.js`, `GLTFLoader.js`, `BufferGeometryUtils.js` (from three.js `examples/jsm`) | Camera control, model loading | MIT, same as three.js | **Weak source.** These three files have no licence header of their own (checked by searching them). The statement rests on `CREDITS.md` and the general `THREE-LICENSE.txt`. |
| Kenney Car Kit v3.1 | Car, SUV, van, truck, cone models | CC0 1.0 | `models/KENNEY-LICENSE.txt` inside the pack. Strong source. `CREDITS.md` says the pack was downloaded from an OpenGameArt listing (kenney.nl blocks scripted downloads), but the licence text is Kenney's own. |
| Quaternius LowPoly Posed Humans (`Male_Standing`, `Male_Sitting`) | Pedestrian and bicycle rider | CC0 1.0 | **Weak source.** `CREDITS.md` says the OpenGameArt listing states CC0. The licence file in `models/` is the CC0 text from Quaternius's Knight Pack and its heading reads "Knight Pack by Quaternius", so it does not name this pack. |
| Quaternius LowPoly Public Transport (`Bicycle`) | Bicycle | CC0 | **Weak source.** The OpenGameArt listing only; the downloaded zip has no licence file (`CREDITS.md`). |
| YOLOX (Megvii) code | Basis for the pre- and post-processing and NMS in `camera_detector.py` | Apache-2.0 | `CREDITS.md` and the docstring of `fetch_detector.py`. Not checked upstream. The project does not copy the code; it writes its own versions and credits it. |
| YOLOX ONNX weights (downloaded by `fetch_detector.py`) | The 2D detector | Not separately stated | `CREDITS.md` says the weights carry no separate licence in the project and were trained on COCO (annotations CC BY 4.0). Not checked. **Weak.** Decide this before you ship the weights in a product. |
| ONNX Runtime | Runs the detector | MIT | `onnxruntime` 1.23.2 package metadata on this PC says "MIT License". |
| KISS-ICP | LiDAR odometry | MIT | `CREDITS.md`. Not installed here, so not checked. The bridge calls it as a library; nothing is copied. |
| numpy | Arrays | BSD | Package metadata on this PC (2.2.6; BSD-style text). |
| scipy (optional) | Faster clustering | BSD | Package metadata (1.16.1; classifier "BSD License"). |
| websockets | WebSocket server | BSD-3-Clause | Package metadata (15.0.1). `feed_server.py` says it is written to work with versions 9 to 15; only 15.0.1 was tested here. |
| OpenCV (optional) | Faster image resize | Apache-2.0 for the `opencv-python` packages | Package metadata for `opencv-python` 4.12.0.88 and `opencv-python-headless` 5.0.0.93 on this PC. `bridge/README.md` says to use JetPack's own OpenCV on the Jetson; that build's licence was not checked. |
| ROS 2 Humble (`rclpy`, `sensor_msgs`, `nav_msgs`, `rcl_interfaces`) | Message transport | Not stated | `CREDITS.md` only says to see each project. Not checked. |
| `livox_ros_driver2` and Livox-SDK2 | MID-360 driver (you install it) | Not stated | `CREDITS.md` says "see the repo for its licence". Not checked. Only the message formats are used; no code is copied. |
| `zed-ros2-wrapper`, `zed-ros2-interfaces` (Stereolabs) | ZED driver (you install it) | Apache-2.0 | `CREDITS.md`. Not checked. The wrapper needs the Stereolabs ZED SDK, which `CREDITS.md` does not mention; its terms are a separate matter that was not checked. |
| Autoware `autoware_image_projection_based_fusion` | Idea only (project a 3D box into the image, match by IoU, camera class overrides) | Apache-2.0 | `CREDITS.md`. No code used. |
| Intelligent Driver Model (Treiber, Hennecke, Helbing, 2000) | Traffic in `sim.js` | Published equations | `CREDITS.md`. |
| Kenney Nature Kit 2.1, City Kit Roads 2.2, City Kit Suburban 2.0, Retro Urban Kit 2.0 (8 GLB models in `models/street/`) | Tree, bush, bench, fence, bin, barrier, sign and planter in the viewer | CC0 | `License.txt` in each kit folder under `models/street/`; the OpenGameArt listings are named in `CREDITS.md`. |
| Weinmann et al. 2014 / 2015 and Demantke et al. 2011 (eigenvalue shape features) | Foliage versus solid in `lidar_objects.eigen_features`; the foliage sign in `vehicle_evidence.py`; the scatter in `crowns.py` | Published method | `CREDITS.md`. Reimplemented from the paper's definitions; no code copied. Citation not verified against the publisher. |
| Smith 1961 (3 x 3 eigenvalues), Vincent 1993 and Soille 1999 (h-maxima, reconstruction), Beucher and Lantuejoul 1979 (watershed), Borgefors 1986 (distance transform), Lloyd 1982 (k-means), Sutherland and Hodgman 1974 (polygon clipping), Zhang et al. 2017 (rectangle fit) | The crowns layer (`crowns.py`) and the rectangle fit (`lidar_objects.py`) | Published methods | `CREDITS.md`. Reimplemented from the descriptions; no code copied. Each citation was written from memory or from code comments and is marked there as not verified against the publisher. The tracker's foliage tidy and the evidence-over-time vehicle gate have no published algorithm. |
| A camera segmentation model (research licence) | Measuring the detector on the author's machine only (pseudo-labels for the foliage-versus-solid and ground-layer numbers) | Research licence | Not shipped, not a dependency, nothing in the project imports it; named in `CREDITS.md`. |
| FAST-LIO / FAST-LIO2 (HKU-MARS) | An optional odometry source the owner could install | GPL-2.0 | `CREDITS.md`. |

**On FAST-LIO2 (GPL-2.0).** It is not included in this project and no project code imports or calls it (a search of all `.py`, `.yaml` and `.js` files finds only comments and parameter notes in `ros2_bridge.py` and `bridge_params.yaml`). The bridge can *read an odometry topic* that FAST-LIO2 publishes if you run FAST-LIO2 yourself, as a separate ROS node that you install yourself. That is only an option, not a dependency, and it is not the default. `bridge/README.md` says FAST-LIO2 needs the Livox CustomMsg format (not checked upstream), which is a path no test covers (table row 8), so this option is more work than the default. Check what the GPL means for you before you do it.

**Licence items to settle before you share or sell this**: the three weak sources above (the three `examples/jsm` files, the Quaternius models, the YOLOX weights), the unchecked Livox, ROS and Stereolabs licences, and the folder name that contains "Tesla".

## Glossary

- **Ego frame / ego vehicle.** Your own vehicle. The frame is x forward, y left, z up, in metres, with the origin on the ground at a point you choose (see above).
- **World state.** One JSON message: the ego speed, a list of objects, lanes, a path and optionally lights, points and (with `ground.enabled`) a `ground` grid. It is what the viewer draws. The bridge never sends lights.
- **Cleaning (`cleanMessage`) and the `DATA ERRORS` prefix.** The viewer checks every number in every message before drawing. The smallest bad thing is dropped (a field, one object, one lane point), not the whole message, and it is counted by kind. For 1 s after anything was dropped the status pill starts with `DATA ERRORS · `. Totals are in `window.__viz.world.badTotal` and `badKinds`.
- **Vehicle gate.** The rule set in `vehicle_veto` (`lidar_objects.py`): a cluster is called a vehicle only if it is not too tall, not floating, not too low for its class and not a stub. Otherwise it becomes `unknown` (or is dropped over 6 m). Settings `lidar_objects.vehicle_gate` and `lidar_objects.vehicle_max_height`.
- **Vehicle evidence.** The second part of the vehicle label: five signs of one frame (`vehicle_evidence.py`) and the evidence over time (`VehicleEvidence` in `bridge_core.py`). A track is shown as a vehicle only after it has earned the label (about 0.5 to 1 s); until then it is shown as the visible part (`tree`, `bush`, `structure`, `pole`, `unknown`) in an `alt` box, or not at all. Settings `lidar_objects.vehicle_evidence`, `vehicle_evidence_time`, `vehicle_evidence_seconds`.
- **Crown.** The bounded shape the viewer draws for a tree or bush (one crown, or a row of crowns on a fixed lattice for a wide box; at most 11 per row and 55 in all). On the bridge side a crown is one box from the crowns layer (`crowns.py`) with its own id. Settings `crowns.*`; `?foliage=clean|messy|off` changes only the simulator's trees.
- **Kind.** What the detector calls a cluster that is not a vehicle, person or cone: `tree`, `bush`, `pole` or `structure` (`cluster_kind`). Foliage is told from a solid by how its points scatter in 3D (eigenvalue features after Weinmann et al. 2014).
- **Structure (outline).** An entry of the optional `structures` field: one polygon for one building or facade (an open line for the side the LiDAR sees, a ring only when every wall was seen from outside), with a height `h` and an id of its own. Not to be confused with the class `structure` (a wall box from the detector). The viewer draws it as one prism.
- **Ground layer.** The experimental, optional `ground` field: a 80 x 48 grid of 0.5 m cells in the ego frame marking paved, grass or unknown ground, from the LiDAR's reflectivity. Off by default. Not a footpath detector.
- **Object.** One thing to draw: `id, cls, x, y, yaw, l, w, h, vx, vy` (position of its centre, heading, length, width, height, velocity over the ground).
- **Track.** The bridge's memory of one object across frames. It smooths the position (LiDAR tracks hold still things in place), estimates velocity and keeps the class vote. A track is shown after 2 updates and deleted after 0.8 s without one (LiDAR tracks: 3 updates and 0.64 s, or 1.2 s when judged fixed to the ground).
- **`gid` / `id`.** The tracker's global id for a track. It is the `id` in the JSON. It stays the same while the track lives. A new track gets a new id. A **local id** is a sensor's own id (the ZED's `label_id`); LiDAR detections have none (-1) and are matched by position.
- **Mount.** The six numbers `[x, y, z, roll, pitch, yaw]` that say where a sensor is and how it points, in the ego frame.
- **Odometry.** The vehicle's own motion, here its forward speed and yaw rate, computed from how successive LiDAR scans line up.
- **KISS-ICP.** An open-source LiDAR odometry library (`pip install "kiss-icp>=1.3.0"`; the code comment says 1.3.0 is the first release with Linux aarch64 wheels, not checked). It needs no IMU. Called in-process by `lidar_odometry.py`.
- **FAST-LIO2.** Another LiDAR-inertial odometry package (GPL-2.0). Only an optional external source here.
- **Deskew.** Correcting the points of one scan for the vehicle's motion during the scan, using per-point timestamps.
- **Voxel thinning.** Keeping one point per small cube (0.25 m by default) so the message stays small.
- **Clustering / BEV.** Grouping nearby obstacle points into objects, in the bird's-eye view (looking down, x and y only).
- **Ground fit (RANSAC).** Finding the road plane in the cloud to check the LiDAR mount height and tilt.
- **YOLOX.** A neural network that finds objects in an image and outputs boxes with a class and a score. Here it comes in Nano, Tiny and S sizes, trained on COCO.
- **COCO.** The dataset whose 80 classes YOLOX knows. Only person, bicycle, motorcycle, car, bus and truck, plus bench, potted plant and stop sign, are used for labels.
- **ONNX / onnxruntime.** A model file format, and the library that runs it. **Provider** is the hardware backend it uses: CPU, CUDA (GPU) or TensorRT.
- **TensorRT.** NVIDIA's inference optimiser. According to the code comments, the first start builds an engine, which takes minutes, and the result is cached. Not run here.
- **IoU.** Intersection over union: the overlap of two rectangles divided by the area they cover together. 1 is identical, 0 is no overlap. Used to match a LiDAR box's image rectangle to a detection.
- **NMS.** Non-maximum suppression: removing duplicate detection boxes that cover the same object.
- **Class vote.** The camera's class for a track is a decayed sum of detection scores per class. A label shows once it reaches 0.9.
- **`unconfirmed` / `miss_limit`.** What to do with a LiDAR box that the camera should see but never detects (keep, show as grey `unknown`, or drop) and after how many pictures. `miss_limit` must be a whole number from 1 to 1 000 000 (text such as `"8"` is rejected); a bad value of either setting falls back to `keep` or 8 and is logged as an error when labels are on.
- **Rectified (`rect`) image.** A camera image with the lens distortion removed. The label maths assumes it.
- **Intrinsics / `camera_info`.** The camera's focal lengths and centre (fx, fy, cx, cy) and image size. They come from the `CameraInfo` message.
- **PointCloud2.** The standard ROS 2 point-cloud message. The Livox driver publishes it when `xfer_format = 0` (per the project's comments; the driver was not available to check).
- **CustomMsg.** Livox's own message (`xfer_format = 1`) with per-point time offsets. Needs the Livox driver workspace sourced; slower in the bridge (per `bridge_params.yaml`).
- **MID-360.** The Livox LiDAR. The test simulator models it as 360 degrees around and -7 to +52 degrees up and down; this was not checked against Livox's documents.
- **ZED X One GS.** Stereolabs' single (mono) global-shutter camera. Here it gives images only.
- **JetPack 6 / Humble.** Nvidia's Jetson software release, and the ROS 2 release the bridge targets (Ubuntu 22.04, which ships Python 3.10; not checked here). The code was run only on Python 3.12.
- **chrony / PTP.** Ways to keep the clocks of different computers or devices in step.
- **Time-to-collision (TTC).** Gap to the object ahead divided by the closing speed. The viewer tints the lead object (the nearest one ahead inside the planned-path corridor) amber below 3.5 s and red below 1.8 s or a gap under 3 m (`updateObjects` in `app.js`).
- **Hysteresis.** The viewer changes an object's class only after 5 consecutive messages with the same new class, to stop flicker (`CLASS_SWITCH_FRAMES` in `app.js`).

## How to read this documentation

| Document | Read it if |
|---|---|
| [Documentation index](README.md) | you do not know where to start: it has reading orders for deploying, understanding the code and fixing a fault. |
| This overview | everyone, first. It tells you what exists, what is untested, and the origin trap. |
| [Viewer](01-viewer.md) (the viewer, controls, URL parameters, message format) | you write your own data source, or change the viewer. |
| [LiDAR bridge](02-bridge-lidar.md) | you want to know how the point cloud becomes boxes, speed and the path, and what the log lines mean. |
| [Camera labels](03-camera-labels.md) (YOLOX, model download, GPU, limits) | you turn `labels.enabled` on. |
| [Configuration](04-configuration.md) (every ROS parameter, script option and URL parameter) | you edit `bridge_params.yaml` or run a script. |
| [Deployment](05-deployment.md) (driver, Python packages, running the bridge, calibration, opening the viewer) | you are putting it on the Jetson. Read it with the status table above next to you. |
| [Status and roadmap](06-status-and-roadmap.md) | you want the list of what is done, untested and left. |
| [Testing](07-testing.md) | you change code, or want to see it work before the Jetson. |
| [Troubleshooting](08-troubleshooting.md) | something looks wrong in the viewer or the log. |

The shortest path to a first picture on the Jetson: this overview, then [Deployment](05-deployment.md) (which includes the mounting steps). Everything else is optional until that works.

## Not verified in this overview

- The MID-360 and driver frame rate and point layout (the 26-byte layout is assumed), and the `xfer_format` values.
- That `rclpy.spin` is single-threaded.
- Real behaviour of any ROS 2, Livox, ZED, KISS-ICP, onnxruntime-GPU or TensorRT component.
- The `bridge/README.md` numbers for odometry accuracy, detector timing and detection range, and its one-photo test of the real YOLOX models.
- The SHA-256 values and the download URL in `fetch_detector.py` (the script was not run).
- Every licence marked "not checked".
- Python 3.10 compatibility, and whether `feed_example.py` runs on websockets 9.
- How the viewer looks and performs on any browser or device other than headless Chrome 159 (and earlier Edge 159) with software WebGL on a Windows PC. The five Node test files were run on that PC only (the browser test in a run on the build before its last review fixes).
- How the viewer's input cleaning behaves on a real feed, beyond the one bridge-demo load described above. It protects the viewer from bad numbers; it does not make the numbers true. The feed is trusted (no login; the Origin check keeps other web pages out, not other programs). A sender that sends only unusable messages (not JSON, not text, not an object) shows `WAITING` with the `DATA ERRORS` flag if it never sent a good message, or `NO DATA` with the flag if it did earlier. A dropped lane, path or point is visible only as the flag and the counters. A feed that legitimately exceeds a cap (for example more than 200 objects in one message) will show the flag all the time.
- Any latency, frame-rate or CPU figure on a Jetson (none was measured). This includes the detector's 1.6 ms per cluster (box fit, vehicle gate, kinds), the ground layer's few ms per frame and the structures layer's 6 ms per frame, which are PC figures; no figure is quoted for the evidence, the crowns or the tidy.
- The structures layer on a real scene with vehicles, on real ROS and on a Jetson (the measured numbers come from two recordings with no vehicles, with thresholds tuned on the same windows, against an offline reference that is not ground truth), and its drawing on a real display.
- The vehicle evidence (the signs, the evidence over time, the 0.5 to 1 s delay, the 99% and 95% simulated recall) and the tree crowns on real vehicles and real trees. The crowns' reference is LiDAR-only (not ground truth); about 6% of the tree-box area lay on walls; the thresholds were tuned on two recordings with no held-out set; the costs were measured on a desktop PC only. `test_node.py` and `test_server.py` were not run on the final code.
- The vehicle gate, the object kinds and the ground layer on real vehicles, a real MID-360 cloud (including its `intensity` field) or a Jetson. The numbers behind them come from two recordings with no vehicles in them, and the foliage-versus-solid and ground figures were measured against pseudo-labels from a segmentation model, not hand labels.
- The unknown-setting-name check on real ROS 2 Humble: it reads `rclpy`'s private `_parameter_overrides` (a public getter is believed absent in Humble; not confirmed), and was run only against the stub. A YAML under the wrong node name is noticed only through the "no settings were given to this node" warning (when nothing at all reached the node), which uses the same private list. Value types and ranges are checked (status table row 21), but only against the stub: what real `rclpy` hands over for a number, a list or an empty list, and which exception types it raises when it cannot create the node or refuses a topic name, was not seen. An empty list in the YAML (`cameras: []`, `zed.drop_classes: []`) reaches the bridge as nothing and silently means the default.
- The sensor heights and offsets (guesses from memory) and therefore the size of the origin/footprint effect on the real vehicle.
