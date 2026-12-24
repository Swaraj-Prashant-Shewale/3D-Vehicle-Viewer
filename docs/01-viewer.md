# The viewer (front end) and the world-state protocol

## In brief

- The viewer is a static web page: `index.html`, `app.js`, `sanitize.js`, `sim.js`, `vendor/` and `models/`. No build step and no Node.js are needed (Node.js is needed only to run the viewer's tests). It draws a "world state" that something else produces: your own car in the middle, other road users, lane lines, a planned path, traffic lights and a LiDAR point cloud. It does no perception.
- Open it from an HTTP server (`python -m http.server 8000`, then `http://localhost:8000/`). With no URL parameters it runs a built-in traffic simulator. `?ws=ws://HOST:PORT` (or `?ws=auto`) connects to a live WebSocket feed instead. Opening the page as a `file://` path does not work (see "Why not `file://`").
- The feed is one JSON object per WebSocket text message, 10-20 Hz, in the ego frame (x forward, y left, z up, metres). Every field is optional for the viewer's code.
- Every message is cleaned by `sanitize.js` before anything is drawn. The smallest wrong thing is dropped (one object, one lane point, one field), never the whole frame; coordinates must be finite and within +-1000 m; lists have size caps; bare `NaN` / `Infinity` in the text (Python's `json.dumps` writes them by default) are repaired instead of rejecting the message. Whatever was dropped is counted by kind, and the status pill shows `DATA ERRORS · ` in front of its text for 1 s afterwards. A frame that throws is caught, so the picture cannot freeze for good, and a non-finite camera is reset. The full rules are under "World-state message schema". The cleaning protects the viewer; it does not make the numbers true.
- It knows 22 object classes: the 10 vehicle and people classes, and 12 static things (tree, bush, pole, bench, wall, building, fence, barrier, bin, planter, sign, bollard) that the bridge's LiDAR detector can name. See "Models per class" and "Class names and aliases". It can also draw an optional, **experimental** ground layer (paved or grass, from the LiDAR's reflectivity), which is off unless the feed sends a `ground` field; key `G` hides it. See "Ground layer".
- It can also show a camera picture beside the 3D view (`?video=<address of the current picture>`, key `B`, keys `,` and `.` for the lag), for comparing the drawing with what the camera saw. It only shows the picture; nothing is fed to the bridge. See "Side-by-side camera video".
- It can draw **buildings and walls as one shape each** (the optional `structures` field: a closed footprint or an open wall line plus a height, drawn as a grey prism that is calm between messages and fades in and out), and a structure in the planned path gets the same gap label and warning colours as an object. No key; the simulator sends some. See "Structures (buildings and walls as one shape)".
- A drawn object is its message position (extrapolated with its velocity and the ego motion, including the optional `ego.yaw_rate`, which the structures use too) plus a decaying offset, so a new message does not make it pop and nothing trails by `speed / 12` metres as before; objects judged fixed ignore small moves. See "How a drawn object follows the feed".
- Tested on a Windows PC only: the simulator, a stub WebSocket, the real `feed_example.py` and the real `.glb` models in headless Microsoft Edge (earlier checks), 150 Node tests for the input cleaning, 43 for the structures drawing arithmetic, 20 for the tree drawing, 10 for the object filter and a headless-Chrome test with scenarios S0 to S22 (input handling, the ground layer, one object of every class, the side-by-side video, the structures, the trees, the ego go-kart, the shipped default through the real pipeline; 391 assertions passed in its last run, on the final code; see "How this was checked"). All with software rendering. Not tested on a Jetson, with real ROS, in another browser, or for frame rate on real graphics hardware. The ROS bridge's fake-sensor demo (no ROS) fed the page once.
- Known gaps: no gear or steering display, no point-cloud motion compensation between messages, no TLS or authentication (the feed is trusted; the bridge's Origin check refuses other web pages but not other programs), a `ws=` URL is not validated.

Status labels: [DONE-TESTED], [DONE-UNTESTED-ON-HARDWARE] and [NOT-DONE] are defined in [Overview](00-overview.md#status-at-a-glance). In this file [DONE-TESTED] means run or observed on the Windows PC with the simulator or synthetic messages (never on a Jetson; the bridge's live feed was seen once, from the fake-sensor demo). [DONE-UNTESTED-ON-HARDWARE] means implemented and read, but not run in the way described.

## Contents

- [How this was checked](#how-this-was-checked)
- [Files in this part of the project](#files-in-this-part-of-the-project)
- [How to open it](#how-to-open-it)
- [URL parameters](#url-parameters)
- [Controls](#controls)
- [Side-by-side camera video](#side-by-side-camera-video)
- [What is drawn](#what-is-drawn), including [the ego vehicle](#the-ego-vehicle), [models per class](#what-is-drawn), the [lead-vehicle gap label](#lead-vehicle-gap-label), the [structures](#structures-buildings-and-walls-as-one-shape) and the [ground layer](#ground-layer-experimental)
- [Smoothing, extrapolation and timeouts](#smoothing-extrapolation-and-timeouts), including [how a drawn object follows the feed](#how-a-drawn-object-follows-the-feed)
- [Limits](#limits)
- [Built-in simulator (`sim.js`)](#built-in-simulator-simjs)
- [`feed_example.py`: a template feed](#feed_examplepy-a-template-feed)
- [World-state message schema](#world-state-message-schema)
  - [What the viewer does with bad data](#what-the-viewer-does-with-bad-data), including [reading the counters and the console warnings](#reading-the-counters-and-the-console-warnings)
- [Browser requirements](#browser-requirements)
- [Performance notes](#performance-notes)
- [Known problems in the viewer](#known-problems-in-the-viewer)
- [Status of each viewer feature](#status-of-each-viewer-feature)
- [Not verified](#not-verified)

The ROS 2 bridge that feeds the viewer on the Jetson is covered in [LiDAR bridge](02-bridge-lidar.md). Start-up, ports and exposure are in [Deployment](05-deployment.md). The URL parameters are also listed in [Configuration](04-configuration.md). Symptoms are in [Troubleshooting](08-troubleshooting.md).

## How this was checked

The viewer has four automated test files, all run by hand on the Windows PC and none needing ROS (`bridge/tests/` is Python and covers the bridge; see [Testing](07-testing.md)). The statements in this file come from these checks:

1. All of `index.html`, `app.js`, `sanitize.js`, `sim.js` and `feed_example.py` were read against the text.
2. `sim.js` was run in Node (v24) for 3000 simulated steps, several times, and the messages were measured.
3. The viewer was loaded over HTTP from a scratch copy in headless Microsoft Edge 159 on the Windows dev PC (software rendering), driven through the DevTools protocol. A stub replaced `WebSocket`, so synthetic messages could be sent to the page. Screenshots were looked at, the HUD text was read, and synthetic key events were sent. This gave the numbers marked "measured" or "headless run" below. These scripts are not part of the project and were deleted. They were run against the version of `app.js` from before input cleaning was added; the statements marked "checked" that are about drawing, smoothing, the lead gap and the status pill were not all re-run afterwards. The statements about bad data now come from checks 6 and 7.
4. `feed_example.py` was run from a scratch copy with only the port changed, and a Python `websockets` client received 3 s of its output.
5. The page's own network requests were listed (before `sanitize.js` existed): only `app.js`, `sim.js`, files in `vendor/` and `models/` (all eight `.glb` files and `colormap.png`). All were from the same server. `sanitize.js` is imported by `app.js` from the same server; the list was not taken again.
6. [`tests/sanitize.test.mjs`](../tests/sanitize.test.mjs): 150 `node:test` tests, about 26 s on an idle PC and about 44 s on a busy one (run again for this update: 150 passed), no ports. Run from the project root with `node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/sanitize.test.mjs`. It tests `sanitize.js` alone (150 since the `structures` list was added; 131 before): the `ground` field (limits, bad grids, a grid together with every other list at its cap), the `structures` list (every limit and every counter kind, a list at its caps next to every other field at its cap, a seeded fuzz of 3000 lists), every field's bad values, the `NaN` / `Infinity` repair (including `NaN` inside strings, which is left alone), each cap at both ends, lane strips, path stopping, the points buffer, getters that are read once or throw, sparse arrays of length 4294967295 (run in child processes with a 20 s kill), time limits (each under 1.5 s), a seeded fuzz of thousands of mutated messages, and the simulator (3000 steps with and without noise) plus a bridge-shaped message, both producing zero bad values. About 46 deliberate breakages of a copy of `sanitize.js` were made by hand and each was caught by at least one test; not every one was re-run after the last small edits to `sanitize.js`.
7. [`tests/viewer_e2e.mjs`](../tests/viewer_e2e.mjs): scenarios S0 to S22 (391 assertions, all passed in the last run on the final code), Node only (no npm packages). It starts its own static server (port 38901), launches headless Chrome 159 with software WebGL (SwiftShader) and remote debugging (port 38902), runs a WebSocket listener on port 38909 that sends nothing (so the pill can reach `LIVE`; only scenario S13 makes it send a few frames, and S15 makes it refuse connections for a while), and drives the page over the DevTools protocol. Scenarios: poisoned messages, the text path with `NaN`, the render loop surviving an exception, camera self-heal, `NaN` planted in the smoothed state, the speed hold, the object cap, huge yaw, the `VIEWER ERROR` pill, `NaN` inside OrbitControls (real mouse events), exception counting through a real WebSocket message, the sanitizer limits seen through the viewer, and the `DATA ERRORS` prefix in other pill states. S16 is the ground layer (texture, cell colours, real pixels from a screenshot, motion with the car, the 3 s expiry, the `G` key, bad grids). S17 sends one object of each of the 22 classes and checks that each is created without a fallback warning, that its drawn box equals `l` x `w` x `h` and sits on z = 0, that no Kenney model is drawn turned sideways, that the lead gap follows the yaw (a wall across the road), and that a static class changes only after 5 consistent messages. S18 is the side-by-side video (22 checks when it is run alone, two of them about the console: panel and half-width 3D view, polling about 8 times a second, `B`, the `,` and `.` keys and their limit, `&lag=`, no picture, refused addresses). S19 is the structures layer (45 assertions): a closed ring and an open polyline become meshes, the pill and the bad-data counters stay clean, both fade out after the feed drops them, a hostile `structures` field is counted and costs no frame, the number of GPU geometries returns to its baseline after 300 messages with changing ids, and a wall across the path is the lead (label and tint) like the same wall sent as a box. S20 is the trees and bushes (26 checks by a static count): one crown for a 3 x 3 x 5 m tree, a row for a 14 m hedge and a 7.5 m cluster, at most 55 crowns for a 40 m box, no footprint plate under a tree, a bush or a pole, fade in, the instance buffers freed and the GPU geometry count back to its baseline after 300 messages, 60 trees at most 2 draw calls an object, and the lead search by the drawn crowns. S21 is the ego go-kart: the ego has its own template and is drawn at its true size whatever `ego.length` / `ego.width` say, the plate is 6% larger, it stands on z = 0 centred on the origin with its engine behind the centre and on the right, the lead gap is measured from the drawn kart's nose whatever `ego.length` the message sends, the warning tint never reaches the ego and the traffic is still the sedan, the path ribbon is as wide as the kart, all four camera presets keep the whole kart in the picture, and with `gokart.glb` answered by 404 the ego is the sedan as before with exactly one console warning (and `?ego=sedan` gives the sedan with none). S22 runs the shipped default (the page loaded without `&ego=sedan`, so the kart is the ego) through the real pipeline. S0 to S20 deliberately load the page with `&ego=sedan`: the kart is 233k triangles and software WebGL draws it at about 6 frames/s against about 11 with the sedan, which breaks the timing of S16, S19 and S20 (a real GPU does not have that problem). These checks say nothing about how the models look. 12 deliberate breakages of copies of `app.js` were made by hand and each failed at least one scenario. Exit code 0 only if every assertion passes. It kills only the Chrome it started. Never run it at the same time as another test suite (ports).
8. One run of the page against the bridge's fake-sensor demo (real bridge code, real WebSocket, no ROS), opened in headless Chrome 159: the pill read `LIVE · 9 Hz`, the bad-value counter was 0, 5 objects and 7573 points were drawn, and the console had no errors. This was seen once. It is not part of the automated tests.
9. Cost of the cleaning, measured in Node on the PC: `cleanMessage` on a worst-realistic message (30000 points, 200 objects, 4 lanes) took about 0.8 ms median; `JSON.parse` of the same text took about 8.8 ms. Not measured in a browser or on a Jetson.
10. [`tests/viewer_filter.test.mjs`](../tests/viewer_filter.test.mjs): 10 `node:test` tests of the object filter (the block between `// <viewer-filter>` and `// </viewer-filter>` in `app.js`, cut out of the file and run in Node; no browser, no ports, under 1 s). Run with `node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/viewer_filter.test.mjs`. What the filter does to real recordings was measured separately, in an offline harness that is not part of the project (see "How a drawn object follows the feed").
11. [`tests/structures.test.mjs`](../tests/structures.test.mjs): 43 `node:test` tests (1.6 s when run for this update), no browser, no ports. Run with `node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/structures.test.mjs`. Like the object filter, it cuts the block between `// <viewer-structures>` and `// </viewer-structures>` out of `app.js` (plain arithmetic on number arrays, no three.js) and runs it in Node. It covers: cleaning a vertex list (`prepareVerts`), `projectOnChain`, the outline of a wall as a mitred strip (`outlineOf`), ear-clipping triangulation (`triangulateRing`: an L shape, about 200 random star-shaped rings and 100 combs with an exact area, and degenerate rings that must not hang), the face directions and the foot shade of the prism, the follow (a fixed ring seen from a car at 13 m/s with 2 cm of noise per message, a turning car with and without `yaw_rate`, a wall that grows, a polyline sent in the other direction, a real change of shape), the fade, hostile input, a timing test, the lead search against a brute-force sampling of 600 random shapes, and the simulator's buildings. The timing test passed its 25 ms bound with 5.16 ms per message (one message, six frames and the lead search for 64 structures of 64 vertices, in Node on the PC; the GPU and the mesh building are not in it). It does not look for allocations (the code allocates nothing per frame by construction; a heap test would be too noisy).

Nothing was run on a Jetson, with real ROS, a real ZED camera or a real Livox LiDAR. The only browser used for the checks in 6 to 8 is headless Chrome 159 with software WebGL on Windows; the earlier checks used headless Edge 159. The viewer was not tried in Firefox or Safari. Mouse input was exercised only by the e2e test's drag (used to put `NaN` into OrbitControls), not to judge how orbit, zoom or touch feel. Each place where this matters is marked.

## Files in this part of the project

| File | What it is |
|---|---|
| [index.html](../index.html) | Page shell: canvas, HUD (speed, unit, status pill, gear letters, help line), lead-gap label, the optional camera-video panel (`#video`, hidden unless `?video=` is given), and the import map `three` -> `./vendor/three.module.min.js`. The status pill does not wrap and has a maximum width (half the window minus 90 px; longer text is cut with an ellipsis). |
| [app.js](../app.js) | All viewer logic (1551 lines, CRLF line endings): scene, models, the ground layer, the structures, message ingest, smoothing, HUD, camera, WebSocket client, the optional side-by-side video, per-frame error handling. It imports `parseFeed` and `cleanMessage` from `sanitize.js`. |
| [sanitize.js](../sanitize.js) | Input cleaning (372 lines): `parseFeed(text)`, `cleanMessage(raw, {maxPoints})`, `LIMITS`, `NONFINITE_MARK`. It also cleans the optional `ground` grid and the optional `structures` list. A pure ES module with no DOM and no three.js, so it runs in Node for the tests. **Copy it with the other viewer files**: `app.js` does not start without it. |
| [sim.js](../sim.js) | Built-in traffic simulator (325 lines). Pure JavaScript with no DOM; it runs in Node as well. |
| [tests/sanitize.test.mjs](../tests/sanitize.test.mjs), [tests/structures.test.mjs](../tests/structures.test.mjs), [tests/trees.test.mjs](../tests/trees.test.mjs), [tests/viewer_filter.test.mjs](../tests/viewer_filter.test.mjs), [tests/viewer_e2e.mjs](../tests/viewer_e2e.mjs) | The viewer's tests (150 Node tests for the cleaning; 43 for the structures arithmetic; 20 for the tree drawing; 10 for the object filter; the headless-Chrome scenarios S0 to S22, 391 assertions in the last run). See "How this was checked" and [Testing](07-testing.md). |
| [feed_example.py](../feed_example.py) | Minimal Python WebSocket server that streams a fake scene. A template for your own feed. |
| `vendor/three.module.min.js` | three.js. Its header says `Copyright 2010-2023 Three.js Authors` and the code defines the revision constant as `"160"`, so it is r160. |
| `vendor/OrbitControls.js`, `vendor/loaders/GLTFLoader.js`, `vendor/utils/BufferGeometryUtils.js` | three.js add-ons. They carry no version string. [CREDITS.md](../CREDITS.md) says they come from the r160 `examples/jsm`; that was not checked independently. `GLTFLoader.js` imports `BufferGeometryUtils.js`. |
| `vendor/THREE-LICENSE.txt` | MIT licence for three.js. |
| `models/*.glb` | 3D models: `sedan`, `suv`, `van`, `delivery`, `cone` (Kenney), `pedestrian`, `rider`, `bicycle` (Quaternius), and `gokart` (the ego vehicle: the project owner's go-kart, see "The ego vehicle" below; made by `tools/stl_to_glb.py`). Which one is used for which class is in the table under "What is drawn". `models/Textures/colormap.png` is the shared texture of the Kenney models. |
| `models/street/<kit>/*.glb` | Eight more Kenney models for the static classes, from four CC0 kits: `nature/` (`tree_oak`, `plant_bushLarge`; Nature Kit 2.1), `roads/` (`construction-barrier`, `road-sign-street`; City Kit Roads 2.2), `retro/` (`detail-bench`, `detail-dumpster-closed`, `wall-fence`; Retro Urban Kit 2.0) and `suburban/` (`planter`; City Kit Suburban 2.0). Each kit folder has its own `License.txt` (CC0) and the textures its models use. No other file in the kits was copied. |
| `models/KENNEY-LICENSE.txt`, `models/QUATERNIUS-POSED-HUMANS-LICENSE.txt` | Licence texts. [CREDITS.md](../CREDITS.md) notes that the Quaternius file's heading names a different pack ("Knight Pack"), so the licence of the two human models rests on the download page's CC0 listing. |
| [CREDITS.md](../CREDITS.md) | Third-party code, assets and references. States that the project is not affiliated with Tesla. |

No Tesla name or branding is used in the page: the title is "AV Surround Visualiser".

## How to open it

### On the dev PC (simulator, no data source needed)

You need Python 3 and a current browser with WebGL. Nothing else: no `pip install`, no Node.js, no build. If you copy the viewer to another machine, copy `index.html`, `app.js`, `sanitize.js`, `sim.js`, `vendor/` and `models/` (without `sanitize.js` the page stays blank). Open a terminal **in the project folder** (the folder that contains `index.html`; if you start the server somewhere else, the page is a 404) and run:

```
python -m http.server 8000
```

Open `http://localhost:8000/`. Stop the server with Ctrl-C in that terminal. On Windows, `py -m http.server 8000` also works if `python` is not on the PATH. With no URL parameters the page runs the built-in simulator (the status pill shows `SIM · 10 Hz`). [DONE-TESTED] (served this way, simulator ran in headless Edge).

Server check, run for this document on the Windows PC (Python 3.12.6, port 29810 in place of 8000; before `sanitize.js` was added, so `/sanitize.js` was not in that list; it is a plain static file and the page loaded it in the later tests): `/`, `/index.html`, `/app.js`, `/sim.js`, `/models/sedan.glb`, `/vendor/three.module.min.js`, the other three scripts in `vendor/` and `models/Textures/colormap.png` all returned `200`. `.js` files came back as `text/javascript`, which browsers need for ES modules. If the page stays blank on some Windows PCs, look at the browser console for a "MIME type" error: Python takes `.js` types from the Windows registry there, and a wrong entry (`text/plain`) would block the modules. That is general knowledge and was not seen here.

`python -m http.server` binds to all interfaces by default (`python -m http.server --help` says so; `--bind 127.0.0.1` restricts it). It serves the whole folder, including `bridge/` (checked: `/bridge/ros2_bridge.py` returned `200`). Use it for development only.

### With a live feed

```
pip install websockets
python feed_example.py                                  # serves ws://127.0.0.1:8765
python -m http.server 8000                              # in another terminal, in the project folder
# open http://localhost:8000/?ws=ws://localhost:8765
```

`feed_example.py` listens on `127.0.0.1` only (in `main()`), so only a browser on the same machine can reach it. Change that address if the browser is elsewhere. The script has no `--seconds` option and a fixed port 8765 (stop it with Ctrl-C). Its first output line is `feed on ws://localhost:8765 at 10 Hz`, which matches the `ws=` value in the link above. It was checked by running a copy with the port changed (see "`feed_example.py`: a template feed"; run again for this document on port 29813: a client received messages with the keys `t`, `ego`, `objects`, `lanes`, `path` and 4 objects). The browser page was not connected to `feed_example.py` itself; a stub socket stood in for it. (The page was later connected to real WebSocket servers: the e2e test's listener and the bridge demo, see "How this was checked".) Once the page is connected the status pill reads `LIVE · 10 Hz`; if it stays on `WAITING ws://...`, the feed script is not running or the port in `ws=` is wrong.

### On the PC with the real bridge code and fake sensors (no ROS)

This runs the real bridge, which serves the page and the WebSocket itself, so you do not start `http.server`. It needs `pip install numpy websockets`:

```
python -B bridge/tests/demo_fake_sensors.py --seconds 60
```

It prints a link on its first line, for example `http://127.0.0.1:28000/?ws=ws://127.0.0.1:28765`, and the bridge's own log line then prints the second form, `http://127.0.0.1:28000/?ws=auto&wsport=28765`. Both open the same live view (ports are the defaults 28000 and 28765; `--ui-port` and `--ws-port` change them). The demo stops itself after `--seconds`. [DONE-TESTED] on the PC for the printed links, the HTTP files and the WebSocket frames (run for this document on ports 29811 and 29812: 74 messages in 8 s). The page itself was not opened in a browser in that run. In a later single run it was: headless Chrome 159 showed `LIVE · 9 Hz` against this demo, with 0 bad values, 5 objects and 7573 points drawn and no console errors (see "How this was checked"). See [Deployment](05-deployment.md), "Developing on a PC without hardware".

### On the Jetson

The bridge can serve the viewer itself. `bridge/feed_server.py` (docstring and code) serves only `index.html`, `app.js`, `sanitize.js`, `sim.js`, `vendor/` and `models/` on the UI port (`bridge/tests/test_server.py` checks that `/sanitize.js` is served), and the WebSocket on port 8765. The page is then at:

```
http://<jetson-ip>:8000/?ws=auto
```

`bridge/README.md` gives the same URL. Not checked on hardware: neither the bridge nor this server was started on a Jetson. See [LiDAR bridge](02-bridge-lidar.md) and [Deployment](05-deployment.md) for how to start it, the ports, and the exposure warning (there is no authentication). The bridge also checks which page connects (the Origin check): the page's address must be an IP address, `localhost`, a short name or a `.local` name, or be listed in `ws_origins` / `ws_hosts`; otherwise the pill stays on `WAITING`. In short: the bridge must already be running (Deployment step 4 or the boot service in step 8), `<jetson-ip>` is what `hostname -I` prints on the Jetson, the viewing device must be on the same network, and a firewall on the Jetson must allow TCP 8000 and 8765 (the bridge's default ports). Leave out `?ws=auto` and you get the built-in simulator, not your sensor.

### Why not `file://`

`index.html` loads `app.js` as an ES module and uses an import map. Modules and `fetch()` of the `.glb` models need `http://` (or `https://`).

Checked in headless Edge 159: opening the page by a `file://` path without any flag did not start the app. The status pill stayed at the HTML default `SIM`, the speed stayed `0` and `window.__ready` never became true. With the Chromium flag `--allow-file-access-from-files` the same page started, and the `.glb` models loaded. Do not rely on that flag; serve the page over HTTP.

### Secure pages

`?ws=auto` always builds a `ws://` URL (never `wss://`). `feed_server.py` calls `websockets.serve` with no TLS settings. A page served over `https://` cannot normally open a plain `ws://` socket (general browser rule, not tested here). Serve the page over plain `http://` on the vehicle network. The bridge's Origin check does not read the page's `ws=` value; it checks the page that opens the socket: from a copy of the viewer on another machine, add that page's origin to `ws_origins` (see [Deployment, step 10](05-deployment.md#10-security-and-exposure)); a `file://` copy is refused.

## URL parameters

`app.js` reads exactly eight query parameters: `ws`, `wsport`, `noise`, `foliage`, `ego`, `video`, `video_on` and `lag`. There are no others.

| Parameter | Effect |
|---|---|
| `ws=ws://HOST:PORT` | Connect to this WebSocket and draw what it sends. Any string is passed straight to `new WebSocket(...)`; it is **not validated** (the input cleaning covers the messages, not this URL). A string the browser rejects as a WebSocket URL makes `new WebSocket` throw during start-up; by code reading the pill then shows `ERROR: <message>` (not tried). |
| `ws=auto` | Connect to `ws://<host that served the page>:<wsport>`. Default port 8765. If the page has no host name (for example `file://`), it uses `localhost`. Checked: `?ws=auto&wsport=9999` opened `ws://127.0.0.1:9999` when served from `127.0.0.1`, and `?ws=auto` opened `ws://127.0.0.1:8765`. |
| `wsport=N` | Port for `ws=auto`. Ignored for any other `ws` value. |
| `foliage=clean\|messy\|off` | Simulator only. What the simulator sends for trees and bushes: `clean` (the default) = one box per crown, as the bridge's crown map sends them; `messy` = one box for a whole cluster (a 14 m hedge or a 15 m stand is one box, with a new id every 8 s), what the bridge sent before the crown map; `off` = no trees or bushes. The value is not case sensitive; anything else logs `foliage=... is not clean, messy or off: using clean` in the browser console and uses `clean`. Ignored with `ws`. |
| `ego=sedan` | Draw the ego as the Kenney sedan instead of the go-kart (no request for `models/gokart.glb`, no warning). Any other value draws the go-kart. See "The ego vehicle". |
| `noise=0` | Simulator only. Turns off the injected position and yaw jitter and the car/SUV class flicker. Any other value (or none) leaves noise on. Ignored when `ws` is set. The Node run with `noise: false` worked; the URL parameter itself was read from the code and not tried in the browser. |
| `video=http://HOST:PORT/path.jpg` | Show the camera picture that this address returns beside the 3D view (see "Side-by-side camera video"). Only `http:` and `https:` addresses are accepted; anything else is ignored with the console warning `video: ignored, not an http(s) address`, and the help line then has no `B: video`. Works together with `ws` or the simulator. |
| `video_on=0` | Start with the video hidden (press `B` to show it). Ignored without `video`. |
| `lag=SECONDS` | Starting lag asked of the video source (sent as `&lag=` with every picture request; the keys `,` and `.` change it from there). Ignored without `video`. An empty or non-numeric value means no lag was asked for (the source keeps its own); a number is rounded to 0.01 s and limited to -2 to 3 s, at start and by the keys. |

If `ws` is missing or empty (`?ws=`), the simulator runs (checked: `?ws=` opened no socket and showed `SIM · 10 Hz`). The WebSocket is opened only after the models have finished loading (or failed), so nothing is received before that.

For debugging, the app exposes `window.__viz` (`objs`, `world`, `ground` (read-only state of the ground layer, for the tests), `video()` (`{url, shown, fetched, lag}`: the accepted address or null, whether the panel is shown, how many picture requests were made, and the lag set so far or null), `ingest`, `onFeedText`, `setView`, `scene`, `camera`, `controls`, `setLookX`) and sets `window.__ready = true` when started. In the browser console, `__viz.ingest({...})` pushes an already parsed message by hand (it is cleaned like any other), and `__viz.onFeedText('{"ego":{"speed":NaN}}')` pushes raw text through the same path as a WebSocket message. `__viz.world` holds the bad-data counters (see "Reading the counters and the console warnings"). If the OrbitControls instance has to be recreated (see "Smoothing, extrapolation and timeouts"), `__viz.controls` is updated to the new one.

## Controls

All keys are read from one `keydown` handler on the window. Only these seven keys do anything (`V`, `P`, `G`, `B`, `U`, `,` and `.`). The key is lower-cased, so `v` and `V` are the same. Modifier keys are not checked.

| Input | Action | Status |
|---|---|---|
| `V` | Cycle the camera preset: chase -> wide -> top -> close -> chase. | [DONE-TESTED] (synthetic key events; the camera went through four distinct positions and back) |
| `P` | Show or hide the point cloud. While it is hidden, incoming points are not copied into the buffer; when shown again the cloud from before it was hidden reappears until the next message arrives. | [DONE-TESTED] (key event handled; the hide/show detail is from reading the code) |
| `G` | Show or hide the experimental ground layer (see "Ground layer"). Starts shown, but nothing is drawn until the feed has sent a `ground` grid. While the layer is hidden by `G`, new grids are still taken in and stay hidden; pressing `G` again shows the newest one if it is under 3 s old. | [DONE-TESTED] (real key events in the e2e test, scenario S16, headless Chrome) |
| `B` | Show or hide the camera-video panel (see "Side-by-side camera video"). Does nothing, and is not listed in the help line, unless a valid `?video=` was given. | [DONE-TESTED] (real key events in the e2e test, scenario S18, headless Chrome) |
| `,` and `.` | Change the lag asked of the camera-video source by 20 ms a press (`,` lower, `.` higher; see "Side-by-side camera video"). Do nothing, and are not in the help line, unless a valid `?video=` was given. | [DONE-TESTED] (real key events, scenario S18) |
| `U` | Switch the speed readout between KM/H and MPH. | [DONE-TESTED] (10 m/s showed 36 in KM/H and 22 in MPH) |
| Double-click on the canvas | Reset to the chase preset (always preset 1, not the current one). | [DONE-UNTESTED-ON-HARDWARE] (code read; not clicked) |
| Left-drag | Orbit around the point ahead of the car. | [DONE-UNTESTED-ON-HARDWARE] (OrbitControls. The e2e test sends real mouse drag events through the DevTools protocol to put `NaN` into OrbitControls and checks that the viewer recovers; how the orbit looks and feels was not judged.) |
| Mouse wheel, or middle-button drag | Zoom, limited to 6-90 m from the target. Middle-button drag is the OrbitControls default for dolly. | [DONE-UNTESTED-ON-HARDWARE] (not exercised) |
| One-finger drag / two-finger pinch | Orbit / zoom (OrbitControls touch defaults, pan disabled). | [DONE-UNTESTED-ON-HARDWARE] (code read only) |

Things that do not work, by design in the code: panning is turned off (`enablePan = false`), so right-drag and Ctrl/Shift/Meta + left-drag do nothing (in the vendored OrbitControls both are pan gestures that return early when panning is off; Ctrl/Shift/Meta + right-drag orbits, by code reading); the arrow keys do nothing (`listenToKeyEvents` is never called). Vertical orbit is limited to between 0.05 rad from straight overhead (`minPolarAngle`) and 0.04 rad (about 2 degrees) above the horizon (`maxPolarAngle = pi/2 - 0.04`), so you cannot look from below the ground. Orbit has damping 0.08.

The four presets (distance in metres behind the look-at point, pitch in radians above the ground, look-at point that many metres ahead of the car):

| Preset | Distance | Pitch | Look-at ahead |
|---|---|---|---|
| chase (start) | 12 | 0.4 | 4.5 |
| wide | 22 | 0.62 | 8 |
| top | 32 | 1.5 | 10 |
| close | 8 | 0.3 | 2.5 |

These distances are set for the 1.65 m go-kart (they were 19 / 34 / 55 / 12 m away and looked 9 / 12 / 14 / 6 m ahead for the 4.7 m sedan): each keeps the whole kart in the lower part of the picture with the road ahead above it (e2e S21 projects the kart's box through the camera in all four presets and checks it is inside the picture; the close preset's look-ahead was nudged from 3 to 2.5 m because 3 put the kart's rear at 96% of the picture height, under the hint line). The minimum zoom distance is 3 m (it was 6 m). The camera has a 48 degree field of view, near plane 0.3 m, far plane 400 m. It follows the planned path sideways: its look-at point slides to 0.7 times the path's lateral offset at 20 m ahead, limited to +/-6 m, with rate 3 per second. With no path it stays centred. The help line in the page footer lists the same controls.

## Side-by-side camera video

[DONE-TESTED] on the PC (e2e scenario S18, headless Chrome). An optional panel that shows the camera picture next to the 3D view, so you can check by eye what the drawing says against what the camera saw. It shows the picture only: nothing is read from it and nothing is sent to the bridge (so it does not turn camera labels on).

- **Switch on.** `?video=<address>`, for example `http://127.0.0.1:28001/current.jpg`. The address must return the CURRENT picture of the camera each time it is asked (a JPEG or PNG the browser can show); `204` or `404` means "no picture now". Only `http:` and `https:` addresses are used. Anything else is ignored with the console warning `video: ignored, not an http(s) address`; the page then behaves as before and its help line has no `B: video`.
- **Layout.** With the video on, the page splits 50/50: the picture on the left (black background, the whole picture fitted inside the half, not cropped), the 3D view on the right. The 3D canvas and the camera aspect follow the right half (S18 checks canvas width, view width and aspect). The panel has a small label. Until the first picture has loaded it is the text in `index.html`, `camera video (B: hide)`; the first picture that loads (or a press of `,` or `.`) rewrites it with `videoText()` to `camera video (B: hide, , . = lag)`, and once a lag has been set it reads `camera video · lag 0.02 s (B: hide, , . = lag)`.
- **Keys and parameters.** `B` hides or shows the panel (and the 3D view goes back to the full width). `&video_on=0` starts it hidden. While it is hidden nothing is requested. `.` raises and `,` lowers the **lag** that the page asks the picture source for, by 20 ms a press: the picture shown is the one from the moment `replayed time - lag`, so a higher lag shows an earlier picture. The first press starts from -0.04 s, which is the replay tool's own default (the page cannot know another source's default, so against another source the first press may jump); the value is rounded to 0.01 s and limited to -2 to 3 s. Once a lag is set, every request carries `&lag=<seconds>`; before that no lag is sent and the source uses its own. `&lag=<seconds>` in the page address sets a starting lag: an empty or non-numeric value means no lag requested (as if it were absent), and a number is rounded to 0.01 s and limited to -2 to 3 s like the keys (that last rule is from reading `app.js`; S18 checks a starting lag of 0.4, not the empty, text or out-of-range cases). S18 checks the keys, the limit, the label and the starting lag.
- **How the picture is fetched.** The page asks for the address with `new Image()` (a plain image request, not `fetch`, so the picture server does not need to send CORS headers) and, when the picture has loaded, draws it on the `<canvas id="vid">` with `drawImage`. It does not show the address in an `<img>` element: an `<img>` loads the address a second time to display it (the replay server sends `Cache-Control: no-store`) and the panel flashed black between pictures. One request at a time, a counter `n=<number>` appended to the address so the browser never reuses an old picture, and the next request about 100 ms after the previous one started (up to about 10 a second if the server and the network keep up). The canvas **keeps the last picture** until 1 s has passed without a new one; only then is it cleared and the label changed to `no camera picture now (none for this moment, or not reachable) (B: hide)`. A request that fails, answers 204 or 404, or takes longer than 3 s counts as a miss; after a miss the next try comes after 0.3 s, then 0.6 s, 0.9 s and so on up to 2 s, and the first picture that arrives brings the 100 ms rhythm back. The 3D view is not affected. `window.__viz.video()` returns `{url, shown, fetched, lag}`. Because the picture comes from another address, the canvas is "tainted" in the browser's sense: the page cannot read its pixels back. That is by design; the page never needs to.
- **How steady it is** (one 20 s run on the author's PC, the replay tool with a recording, page in a browser; not repeated): about 8 to 9 pictures a second, the longest gap between two pictures 0.17 s, no blank frame. An earlier version showed 3 blank frames and one gap of 3.3 s in a run of that kind. The two causes found were the picture server stalling while the replay computed (it ran in a thread of the busy replay process; it now runs in its own process) and the `<img>` refetching the no-store address.
- **What it does not do.** It does not line the picture up with the drawing in time: it shows whatever the address returns when asked. Only the replay tool does this (below). It does not draw anything on the picture. The browser requests the address you give it, whatever it is (http or https), so only use addresses you trust. A page served over `https://` asking for an `http://` picture is probably blocked by the browser as mixed content (general browser rule, not tried here).
- **With the replay tool.** `python3 bridge/tests/replay_recording.py <export folder> --video` (or `--video right`; `--video-port`, default 28001; `--video-lag`, default -0.04; `--video-offset`, default 0.0) serves the recording's own `zed_left/` (or `zed_right/`) pictures at `http://127.0.0.1:28001/current.jpg` and prints the full UI address with `&video=` added. The picture server runs in **its own process** (`bridge/tests/replay_video.py --serve ...`, started by the replay tool; it ends when the replay ends), so that it still answers while the replay is busy with a scan; the replayed time is shared with it in a few bytes of shared memory, and the clock **runs on continuously** between the 10 Hz scans (it used to step at every scan, which put the picture about 67 ms behind on average). When a replay that does not loop reaches its end, the clock is frozen at the last scan played, so the picture stays with the last 3D view instead of running on. The picture server no longer sets `SO_REUSEADDR` on Windows (it let a second server bind a port that was already taken, without an error), so a busy `--video-port` now makes `--video` fail with a message, and a failed `--video` start releases the shared-memory clock (read in `replay_recording.py` and `replay_video.py`, not run). The server always gives the picture **nearest in time** while the camera was running, however far away: the recordings hold only about 3 to 6 pictures a second, with gaps, and answering 204 inside a gap used to hide the panel (the panel was black for about 30% of one measured window). It answers 204 only when the wanted moment is more than 0.5 s before the first picture or after the last. It listens on 127.0.0.1 only (the pictures may show people), serves only `/current.jpg`, and the recording is only read. The example recording has pictures only from 4.0 s to 536.8 s of its 840 s; use `--start` and `--seconds` to stay inside, or the panel shows the "no camera picture" label. See [Testing](07-testing.md#replaying-a-recording).
- **How well the picture and the drawing line up** (replay tool; measured on the two private recordings, outside the project, with numbers only kept here). The camera's clock is about 9 ms from the IMU's (+8.2 ms for `zed_left`, 95% interval 5.1 to 10.9; +9.2 ms for `zed_right`, 6.4 to 11.3; 1161 and 1167 picture pairs; method: the image shift between pictures from phase correlation, regressed on the integrated gyro, scanning the time shift; the fitted gain of 170 to 176 px/rad against 169.7 expected is the physical check). The second recording is too short to measure it (interval about +-300 ms). The LiDAR stamps are the start of a scan (the points are spread over 0 to 49 ms, mean +24.5 ms), the odometry stamps equal the scan stamps and lag the gyro by 35 ms, and a merged pair of scans (`--merge 2`, stamped with the first scan) has its points a mean 49 ms after its stamp. So the default is `--video-offset 0.0` (within +-0.02 s) and `--video-lag -0.04` at `--speed 1`: the picture is taken from 40 ms after the replayed moment, which is fine for a recording. Tune the lag between about -0.20 and +0.10 s in steps of 0.02 s with the `,` and `.` keys; the delays are wall-clock seconds, so multiply the lag by `--speed` for another speed. In this viewer, moving boxes are drawn about 36 ms late and the point cloud about 95 ms (harness figures). **What is left over** is mostly that the recordings hold few pictures: the nearest one is often 0.15 to 0.6 s from the wanted moment, so the picture and the drawing cannot agree better than that however the lag is set. Not done: `--video both` (it would merge the left and right streams and halve that distance, but the point of view would switch between the two cameras). The replay's own bridge clock is Python's `time.monotonic`, which has a resolution of 15.6 ms on Windows with Python 3.12; in one simulation that gave about 3.7 cm of position noise at 8 m/s, and it was not changed.
- **A real, live camera** (not a replay) has delays of its own (exposure, transfer, decoding, the network) that were **not measured**; the `,` and `.` keys exist so that the lag can be set by eye for it. The numbers above are for the recordings only.

## What is drawn

Coordinates: the scene is drawn in the ego frame. x is forward, y is left, z is up, in metres. The car is always at the origin, and the ground is the plane z = 0.

| Element | How it is drawn | Status |
|---|---|---|
| Ego vehicle | The project owner's go-kart, `models/gokart.glb` (see "The ego vehicle" below), drawn at its TRUE size 1.653 x 1.295 x 0.337 m (measured from the loaded model, not hard-coded): never stretched to `ego.length` / `ego.width`. Centred on the origin, nose toward +x, lowest tyre point on the ground. A faint plate and outline 6% larger than the drawn kart sit under it. If the model cannot be loaded (or with `?ego=sedan`) the ego is the `sedan.glb` model, 4.7 x 1.95 x 1.45 m, stretched only to a car-sized `ego.length` / `ego.width` from the message (a length under 2.5 m or a width under 1.2 m, like the simulator's 1.65 x 1.3, is ignored), as before. | [DONE-TESTED] (seen in screenshots, headless Edge) |
| Cars, SUVs, vans, trucks, cones | Kenney GLB models, recoloured to grey at load time (table below). | [DONE-TESTED] (loaded and drawn in headless Edge; car, SUV, van and truck seen in a screenshot; the cone was not looked at closely) |
| Pedestrians | Quaternius `pedestrian.glb`, flat-colour materials mapped to greys by material name. | [DONE-TESTED] (loaded without a warning; too small in the screenshot to judge the look) |
| Bicycles | Quaternius `bicycle.glb` plus `rider.glb` placed on the saddle (scale 1.285, offsets fitted by eye according to the code comment). | [DONE-TESTED] (loaded without a warning; the fit of the rider was not judged) |
| Bus, motorcycle, unknown | Procedural shapes (below). | [DONE-TESTED] (the bus box was seen; motorcycle and unknown were created without errors but not looked at closely) |
| Static things: tree, bush, pole, bench, wall, building, fence, barrier, bin, planter, sign, bollard | Eight of them use Kenney CC0 models from `models/street/`; pole, bollard, wall and building are procedural. All are recoloured to grey and stretched to the box like the vehicles (table below). | [DONE-TESTED] only in the sense that the e2e test (S17) creates one of each, finds no fallback warning and measures that the drawn box equals `l` x `w` x `h` on z = 0. Two look odd (see the note under the model table); none was seen on a real display or fed by real LiDAR data. |
| Structures (buildings and walls) | One dark-grey, slightly translucent prism per structure, from the ground to its height `h`: a closed footprint with a flat roof, or a wall line drawn as a strip 0.4 m thick (or the `t` sent). A lighter line runs along the top edge. Section "Structures (buildings and walls as one shape)" below. | [DONE-TESTED] (Node tests of the arithmetic, e2e S19 in headless Chrome with software WebGL; the look was not judged by a person on a real display, and nothing real was ever sent) |
| Ground layer | An optional faint paved/grass tint on the ground (below). | [DONE-TESTED] (e2e S16, headless Chrome, synthetic grids) |
| Trees and bushes | Not drawn as the box they come in. A box is the extent of a foliage cluster (7 m or more for a row of trees or a hedge) and says nothing of the shape inside it, so the viewer draws what the box MAY hold: crowns of the Kenney tree / bush model in the model's own proportions, of a size taken from the box but clamped (a tree is 2.5 to 10 m tall, a bush 0.5 to 2.2 m), one crown for a box of one crown and a row (or up to five staggered rows) of at most 55 crowns for a longer box. A crown fades in and out when the box grows or shrinks; the same box always gives the same picture. No footprint plate is drawn under a tree, a bush or a pole. The arithmetic is the block of `app.js` between `// <viewer-trees>` and `// </viewer-trees>` (`tests/trees.test.mjs`); the drawing (instanced meshes, no plate, disposal) is looked at in the browser (`viewer_e2e.mjs` S20). | [DONE-TESTED] on the PC, simulator only; never fed by a real bridge |
| Footprint under each object | A faint white rectangle (opacity 0.05) with a grey outline (opacity 0.45), 6% larger than the object. | [DONE-TESTED] (visible in screenshots) |
| Lane lines | Flat ribbons 0.13 m wide at z = 0.02. Solid lines, or dashed (dash pattern below). Colour near-white, alpha 0.55 with distance fade. | [DONE-TESTED] (seen in simulator screenshot) |
| Planned path | A blue additive-blended ribbon as wide as the drawn vehicle (the kart's own width, 1.3 m; 1.7 m with the sedan fallback) at z = 0.03, alpha 0.5 with distance fade. | [DONE-TESTED] (seen in simulator screenshot) |
| Traffic lights | A grey pole 4.5 m tall with a dark housing at z = 5.0 and three bulbs. Only the bulb matching `state` is lit (red, yellow or green). Any other state leaves all three dark. | [DONE-TESTED] (red and yellow lights seen in a screenshot; the simulator sends only green) |
| Point cloud | Points 2.2 px, constant size, opacity 0.55, coloured by height (below). | [DONE-TESTED] (rings and object points seen in simulator screenshot) |
| Lead-vehicle gap label | A pill in screen space above the lead object, text like `31 m`. Rules below. | [DONE-TESTED] (appeared in headless runs, with all three colour states) |
| HUD speed | Large number at the top centre, with the unit under it. Shows `--` while the sender's `ego.speed` is unusable (see `ego`). | [DONE-TESTED] |
| HUD gear letters `P R N D` | Static text. `D` is always highlighted. Nothing in `app.js` changes it. | [DONE-TESTED] as a static label. A working gear display is [NOT-DONE]. |
| HUD status pill | Top right; states below. | [DONE-TESTED] (every text state observed except `ERROR:`; `VIEWER ERROR` and the `DATA ERRORS · ` prefix are covered by the e2e test) |
| Background | Dark ground plane 800 x 800 m, fog from 45 m to 150 m, a soft radial glow ahead of the car. No shadows. | [DONE-TESTED] |

Models per class, from `app.js` (`GLB` map, `buildProcedural` and `loadTemplates`). The viewer knows 22 classes; every class gets a model, either a `.glb` or a procedural shape, and a `.glb` that fails to load is replaced by the procedural one:

| Class | Model | Fallback if the file fails to load |
|---|---|---|
| `car` | `models/sedan.glb` | Grey box |
| `suv` | `models/suv.glb` | Grey box |
| `van` | `models/van.glb` | Grey box |
| `truck` | `models/delivery.glb` (Kenney delivery truck) | Grey box |
| `cone` | `models/cone.glb` | Orange cone shape |
| `pedestrian` | `models/pedestrian.glb` | Grey capsule with a sphere head |
| `bicycle` | `models/bicycle.glb` + `models/rider.glb` | Two wheels, frame, rider capsule and head |
| `bus` | none: procedural grey box with a dark window band | (same) |
| `motorcycle` | none: same procedural two-wheel shape as the bicycle fallback | (same) |
| `unknown` | none: translucent grey box (opacity 0.55) | (same) |
| `tree` | `models/street/nature/tree_oak.glb` (Kenney Nature Kit) | Thin trunk and a flattened sphere |
| `bush` | `models/street/nature/plant_bushLarge.glb` (Kenney Nature Kit) | Flattened sphere |
| `bench` | `models/street/retro/detail-bench.glb` (Kenney Retro Urban Kit) | Seat, back and two side boards made of boxes |
| `fence` | `models/street/retro/wall-fence.glb` (Kenney Retro Urban Kit) | Translucent box (opacity 0.6) |
| `bin` | `models/street/retro/detail-dumpster-closed.glb` (Kenney Retro Urban Kit) | Grey box |
| `barrier` | `models/street/roads/construction-barrier.glb` (Kenney City Kit Roads) | Grey box |
| `sign` | `models/street/roads/road-sign-street.glb` (Kenney City Kit Roads) | Grey box |
| `planter` | `models/street/suburban/planter.glb` (Kenney City Kit Suburban) | Grey box |
| `pole` | none: procedural thin shaft with a flat lamp head | (same) |
| `bollard` | none: procedural cylinder | (same) |
| `wall` | none: procedural grey box | (same) |
| `building` | none: procedural grey box | (same) |

The shipped cone GLB is greyed like all the others (only the fallback cone is orange). `models/` contains no file used for `bus`, `motorcycle`, `pole`, `bollard`, `wall` or `building`. A failure to load any `.glb` is caught, logged with `console.warn`, and the fallback is used; it does not stop the app. In the headless runs over HTTP no model failed to load. Every procedural shape is squeezed into the unit box (`fitUnitBox`), so it fills the detection box exactly like a `.glb` does.

Notes on the street models: the Kenney models are small (a bench is 0.6 m long in its file), so they are stretched to the class size, and a few are stretched a lot. The sign file is 0.20 x 0.48 x 0.20 m and is drawn at 0.5 x 0.2 x 2.2 m at its nominal size (height 4.6 times, length 2.6 times, width unchanged; sizes measured from the file's vertex bounds), so it is a strongly stretched board; the bush looks spiky; both are cosmetic and left as they are. The bench, bin, planter and fence files are long along their raw X axis and are turned (`turn: true`) so that the long side lies along the box length; the tree, bush, barrier and sign are not. The tests check that the box is right, not that the picture is pretty. Textured models (everything from the roads, retro and suburban kits) are turned to grey like the cars; the tree and bush have flat colours and get a grey of similar brightness.

How models are fitted to a detection box: every `.glb` model except the pedestrian and the bicycle (cars, truck, cone, and the eight street models) is normalised to a unit box (nose toward +x) and then stretched to the object's `l` x `w` x `h`. Pedestrians and bicycles instead keep their proportions: a pedestrian is scaled uniformly by `h`, a bicycle uniformly by `l`, so a loose detector box cannot squash a person. The `.glb` textures are converted to grey on a canvas at load time (dark parts stay dark, the body goes light grey).

Dashed lanes: a lane dashed in the message is cut into 3 m dashes with 6 m gaps (period 9 m), sampled every 0.5 m. The pattern is anchored to distance travelled (the viewer integrates ego speed), so dashes appear to stay fixed on the road as the car moves. It is re-anchored at each message.

Fade of lines and path with distance: full strength within 15 m of the car, falling linearly to zero at 100 m. Behind the car they stay full strength to 4 m behind and fade to zero at 14 m behind.

Point colour: height z / 2.2 m, clamped to 0..1, blends from dark blue-grey at z <= 0 to light at z >= 2.2 m. Points are drawn at their real z. The ground plane is opaque at z = -0.02 and points are depth-tested (by code reading, not tested), so points below about -2 cm will be hidden under the ground. The message must therefore give point z relative to the ground, not relative to the sensor. The bridge's parameter file says its frame has the origin on the ground, under the cameras; see [LiDAR bridge](02-bridge-lidar.md) for how it handles z.

Origin of the ego frame: the viewer draws its vehicle centred on the origin and measures the lead gap from the drawn nose (with the go-kart, 0.827 m ahead of the origin), but the bridge's default origin is the ground point below the cameras. The effect on the drawn car and the gap label, and the fix, are in [Overview: the origin/footprint trap](00-overview.md#coordinate-frames-and-units). Not checked on a real car.

### The ego vehicle

The vehicle that carries the sensors, drawn at the origin of the ego frame, is the project owner's go-kart: `models/gokart.glb`. It is loaded separately from the class models (only the ego uses it; every other `car`, `suv` and so on keeps its Kenney model, and a message cannot ask for the kart as an object class).

- **Where it comes from.** The owner's go-kart chassis CAD (an STL file of 891,854 triangles, millimetres; private, not in the project) converted by [`tools/stl_to_glb.py`](../tools/stl_to_glb.py): strays removed, the front turned to +x, the CAD's 5.4 degree yaw removed, the kart levelled so that all four tyres touch the ground (see below), decimated to 233,197 triangles (6.9 MB), one neutral grey material (base colour 0.62, roughness 0.75, no metal, no emissive). Credits and the figures of the conversion are in [CREDITS.md](../CREDITS.md). It is a bare chassis: four tyres, the rear axle, frame tubes, floor plate and the engine with its sprocket on the right rear; the CAD has no seat, pedals or steering wheel, and the CAD has its rear axle line 40 mm higher than the front one (the wheel centres are at z = 95.1 and 55.1 mm in the file). Levelling: the converter fits a plane through the lowest points of the four tyres and turns the whole kart as one rigid body by the minimal rotation that makes the plane horizontal: 2.13 degrees of pitch (nose up, rear down) and 0.01 degrees of roll, no yaw. Axle, bearings, frame and engine stay connected and tilt by the same angle, so the drawn pose is not the CAD pose (the frame has a 2.1 degree rake that the original does not have). In the GLB the lowest vertex of each tyre is 0.0, 0.8, 0.8 and 0.9 mm above z = 0 (the decimation leaves up to 1 mm of the tyre's lowest point), and nothing is below z = 0. `--no-level` makes the CAD pose again (rear tyres 40 mm above the ground). Conversion takes one to two minutes (66 and 93 s in two runs, about 45 s in the latest). If the kart turns out to be facing backwards (its front end was decided from the geometry, the engine and the live axle at one end, not from a label), set `FILE_FRONT_IS_MINUS_X = False` at the top of `tools/stl_to_glb.py` and convert again; that is the only change (the e2e S21 check of the engine position is then the other way round).
- **True size.** The viewer measures the loaded model (1.653 x 1.295 x 0.337 m) and draws it at exactly that size. The message's `ego.length` and `ego.width` do not stretch it. The footprint plate and outline under it are 6% larger than the DRAWN kart (1.75 x 1.37 m).
- **Measuring.** With the kart drawn, the lead gap (and the lead structure gap) is measured from the DRAWN kart's nose: `x - hx - length / 2` with length the kart's own 1.653 m (0.827 m), whatever `ego.length` the feed sends. The feed's `ego.length` / `ego.width` are read and checked as before, but they do not move the measuring point with the kart, so the bridge's 4.7 default no longer misplaces the label. Only the sedan fallback measures from the feed's numbers (a length of 2.5 m or more, a width of 1.2 m or more; smaller ones are ignored and the sedan keeps its natural 4.7 x 1.95). The path ribbon is as wide as the kart (1.3 m).
- **Bridge.** With the ROS bridge the same two numbers size the box in which the bridge deletes its own LiDAR returns (the self-return filter: `ego.length` x `ego.width` plus 0.15 m all round, below 2 m). The bridge defaults are still 4.7 x 1.95. For the kart's real footprint set `ego.length: 1.65` and `ego.width: 1.3` in `bridge_params.yaml` (see [Configuration](04-configuration.md)) so the filter matches the vehicle; that is not done in the project, and changing it alters which returns the detector sees. With the defaults the label is still right (it is measured from the drawn nose), but the bridge drops returns up to 2.5 m ahead and behind the origin.
- **Fallback.** If `models/gokart.glb` cannot be loaded (missing, damaged, a size that is not sensible) the viewer logs one console warning, `model gokart.glb failed, the ego car is drawn as the sedan` (the text is the code's; it says "car" because the fallback is the sedan), and the ego is the `sedan.glb` model as before: 4.7 x 1.95 x 1.45 m, stretched to the message's `ego.length` / `ego.width` only when they are car-sized. A feed `ego.length` under 2.5 m or `ego.width` under 1.2 m is ignored in this fallback, so the simulator's 1.65 x 1.3 does not squash the sedan; the simulator sends those numbers, the bridge sends 4.7 x 1.95 by default. `?ego=sedan` asks for the same thing on purpose (no request for the file, no warning).
- **Another vehicle.** Replace `models/gokart.glb` (or make a new file the same way) with a glTF 2.0 GLB that is in metres, glTF Y up, with the vehicle's nose toward +X (its long axis along raw X; the viewer turns it by a quarter turn so that its left is +y), one material with a neutral grey base colour and no emissive. The viewer centres it on its bounding box in x and y and puts its lowest point on the ground, so the file's own origin does not matter. A model whose nose points to -X or whose long axis is Z (like the Kenney cars) would be drawn sideways or backwards: `normalise(model, { turn: true })` in `loadEgoKart` is the line to change. The size drawn is the model's own, so the footprint plate and the measuring length follow it. Update the numbers in e2e S21 (the sizes there are loose ranges for a go-kart) and the "engine behind the centre and on the right" check, which is about this file.
- **Cost.** 233k triangles in one mesh, against about 2k for the sedan. A software renderer (the headless Chrome of the tests) draws the scene at about 6 frames per second with it and about 11 without; a real GPU was not measured. If that is too heavy for the display, `?ego=sedan`, or a lighter GLB made with `--budget` (the converter's tyres stop at about 25k triangles each, so the budget cannot go much below 180k). The page downloads the 6.9 MB file again on every load when it is served by the bridge (the bridge sends a no-store header).
- **Cameras.** The four presets were moved closer for a 1.65 m vehicle (see "Controls").

### Lead-vehicle gap label

The logic is in `updateObjects` in `app.js`.

- **Trees and bushes are drawn as crowns, not as the box they come in.** A foliage box says how far a cluster of leaves reaches, not what shape is inside it, so the viewer draws what the box MAY hold: ONE crown of the Kenney tree or bush model in the model's own proportions (one uniform scale, never a stretched oval, size clamped: a tree 2.5 to 10 m tall, a bush 0.5 to 2.2 m) for a box of about one crown; for a wide box (a hedge, a stand) a ROW of crowns along its long side, or staggered rows when it is also wide, on a lattice fixed to the centre of the box (a longer box adds crowns at its ends and moves none), at most 11 crowns in a row and 55 in all (a bigger box gets a wider pitch). There is no footprint plate under a tree, a bush or a pole. The bridge's crown map (`crowns.*`, [LiDAR bridge](02-bridge-lidar.md#tree-crowns-and-the-foliage-tidy)) sends one box per crown, so most boxes are one crown. `?foliage=clean|messy|off` changes what the simulator sends. See the table row "Trees and bushes", "URL parameters" and `tests/trees.test.mjs`.
- A tree or a bush is judged by the crowns that are DRAWN, not by the box it came in (`crownReach` in `app.js`): a crown counts when its centre is ahead and the circle of its width (the crown's diameter times its fade) reaches into the corridor `1.0 m` either side of the path, the gap is to its nearest edge, and the label sits above the crown's height. A wide cluster box next to the lane with its crowns clear of the lane therefore gives no warning. Every other class: the next rule.
- Which object is the lead: the nearest object (smallest gap) that is currently present, has `x > 0`, and lies within `1.0 m + hy` of the planned path's lateral position at its `x`. The gap is `x - hx - egoLength/2` (bumper to bumper; with the go-kart drawn `egoLength` is the kart's own length, 1.653 m, whatever the message's `ego.length` says; with the sedan fallback it is the message's `ego.length` when that is 2.5 m or more, else 4.7 m). `hx` and `hy` are the half extents of the object's box along x and y **after turning it by its yaw**: `hx = (|cos yaw| x l + |sin yaw| x w) / 2` and `hy = (|sin yaw| x l + |cos yaw| x w) / 2`. At yaw 0 they are `l/2` and `w/2`; a wall lying across the road (yaw 90 degrees) counts by its length on the road, not by its thin side. The e2e test (S17) checks this with a wall across the road.
- If the message has no path, the path is treated as straight ahead on `y = 0` (checked: a car at `y = 0` was picked as lead with no path; a car at `y = 4` was not).
- Any class can be the lead, including pedestrians, cones and now the static classes (a wall, a bench, a tree or a bin in the path gets the gap label and the warning colours). This is deliberate: a thing in the way matters whatever it is. The cost is that anything the detector puts in the corridor, such as a roadside bush or a mis-named wall, can show a red warning. There is no class filter (checked: a pedestrian 30 m ahead in the path was picked).
- Closing speed = `ego.speed - lead.vx`. Time to collision (TTC) = gap / closing speed, only when closing speed is above 0.5 m/s; otherwise infinite.
- Level: red if TTC < 1.8 s or gap < 3 m; amber if TTC < 3.5 s; otherwise no colour. The gap rule means that a lead that is very close but not closing (same speed) is also red.
- The lead object is tinted: the amber level turns the model orange-ish and its outline `#ffb020`; the red level turns it reddish and the outline `#ff3b30`. Tint eases at rate 8 per second.
- The pill shows the gap rounded to whole metres, never below 0. It is hidden when there is no lead, when the lead has not yet reached 50% fade-in, or when it is behind the camera.
- Headless checks with a path straight ahead, ego 10 m/s, a 4.6 m long lead moving at 5 m/s: lead at x = 30 m showed `25 m` with no colour; at x = 15 m `10 m` amber; at x = 10 m `5 m` red. A lead at x = 7 m moving at 10 m/s (not closing) showed `2 m` red (the gap rule). A stationary lead at x = 25 m showed `20 m` amber.
- A structure can be the lead too (next section, "Structures ... the lead search"): the nearest of the object lead and the structure lead is the one that gets the label and the colours.
- Only this one thing gets a warning. There is no sound, and no warning for objects beside or behind.
- If `vx` is missing from a message it counts as 0 (a stationary object), which makes the TTC look worse than it is. A `vx` that is not a number, or whose size is above 200 m/s, is also replaced by 0 (and counted).
- Cosmetic: with a lead far ahead (checked at 70 m in a 1280 x 720 window, chase view) the pill is drawn on top of the speed number.

### Structures (buildings and walls as one shape)

[DONE-TESTED] on the PC with synthetic messages (see "How this was checked", items 7 and 11). Nothing was seen from a real car, and the structures the bridge sends were never drawn by this viewer on a real display.

The optional `structures` field of the message (schema under "`structures`") carries each building or facade as **one** polygon in the ego frame: a closed ring for a footprint, or an open polyline for a wall that was seen from one side only, with a height `h`. The viewer draws one shape per structure instead of a pile of boxes. Where the shapes come from is in [LiDAR bridge: the structures layer](02-bridge-lidar.md#8b-the-structures-layer-building-and-facade-outlines); the viewer only draws what it is sent. There is no key for it (`V`, `P`, `G`, `B`, `,`, `.` and `U` are unchanged), no URL parameter, and no switch in the page; to turn the layer off, turn it off in the bridge (`structures.enabled: false`).

- **Look.** A calm, slightly translucent dark-grey prism: side faces opacity 0.82, top 0.9, a lighter line along the top edge opacity 0.7. The foot is darker than the top (the colour at the foot is 0.6 of the colour at the top edge) so a long wall does not look like a flat sheet. A closed ring is its own footprint, and its roof is triangulated by ear clipping (so an L-shaped or notched footprint is filled right, not as a fan). An open polyline becomes a mitred strip of thickness `t` (default 0.4 m): the two offset lines of neighbouring segments meet at the corner, and a very sharp corner is cut off at 3 half-thicknesses, so there is no spike. The shape is a prism, so a wall that the LiDAR saw only from one side is drawn as a thin slab, not as a building with a back. Not drawn: a structure whose nearest point is farther than 160 m.
- **One shape per `id`.** The viewer keeps one drawn structure per `id`. Every message carries the **full** list: a structure that is not in a message is "not seen" (it is not touched) and fades out. This differs from `ground`, where a missing field means "no change". The bridge omits the field when it has nothing to say, which also fades everything out.
- **Between messages it does not move relative to the ground.** The shape is moved with the ego motion for the time since its message, capped at 0.3 s, along the exact circle arc of `ego.speed` and `ego.yaw_rate` (the sender's `ego` of that message). Test: a fixed ring seen from a turning car stays within 1.5 cm of the ground between messages with `yaw_rate`, and by far more without it (see the test for the number). A building is never given a velocity.
- **Calm follow.** Each vertex keeps an offset from the message, as objects do (see "How a drawn object follows the feed"): a new message does not make the shape jump, and an offset under 4 cm (`dbFix`) is not followed at all, so the few centimetres by which a fixed wall's corners wander from message to message are not drawn. A real change is followed more slowly than an object's: in the tests a 3 m change of a building's width is half done in about 0.15 s and within 6 cm after 1 s, and a wall that the feed extends by several metres is complete (within half a metre) in 0.5 s. A vertex that is new, removed or re-ordered starts on the nearest point of the old outline, so a wall grows from its old end and a polyline sent in the other direction does not make the shape jump. Height and thickness follow slowly and ignore changes under 6%. The mesh is rebuilt only when the shape changes (the vertex count, or a ring's vertex moving more than 0.5 m); otherwise only the vertex positions are refilled, and only when something moved.
- **Fade.** In over 0.35 s; it stays fully drawn while messages keep coming and for 0.35 s after the last one (two lost messages at 10 Hz do not dim it at all; three do); then out over 0.5 s. A structure that returns while fading continues from where it was.
- **Limits.** The feed carries at most 64 structures per message with at most 64 vertices each (the sanitizer, see the schema). The viewer keeps at most 128 alive at once (those fading out count): a new `id` beyond that is refused and counted (`structure_too_many`). A structure that has fewer than 2 distinct vertices (after merging vertices closer than 5 mm), or a ring with fewer than 3 or an area under 0.05 m2, is refused and counted (`structure_degenerate`); the others in the message are drawn. A clockwise ring is turned round, so it is never drawn inside out.
- **Lead search and warning.** A structure in the planned path is the lead like any object. The corridor is the same as the objects': the planned path plus or minus 1.0 m (`LEAD_HALF_WIDTH`, now a named constant shared with the objects). The viewer finds the nearest x at or ahead of the car where the drawn outline (the damped vertices, the strip's thickness for a wall, the ring itself for a footprint) meets the corridor. Only the boundary is tested, which is enough because the car is not inside a building. The gap is that x minus half the ego length, the structure counts as fixed (`vx` = 0), and the time-to-collision rule, the red/amber levels and the closing speed (the ego speed) are exactly those of the lead object above. Differences from an object: the structure is **not** padded by half its own width (an object's box adds `hy`; a structure's outline is already its own shape), and the label sits where the corridor meets the structure, not above its centre. It shows only when the structure has faded in past 50%. The nearer of the object lead and the structure lead wins; only one thing is the lead. The warning colours are smoothed (rate 8 per second, as for objects): the body, the glow and the top line turn amber or red. In the tests the structure lead agrees with a brute-force sampling of the outline on 600 random walls, rings and bending paths, and a wall across the path gives the same gap as the same wall sent as a box (also e2e S19, with a label and a tint). Like the objects, this fires for anything whose outline comes within 1 m of the planned path, whatever it is; the path is the bridge's constant-curvature arc, not a plan.
- **A structure that throws** is a bug, not input (the sanitizer has already checked the field). All structures are then dropped (so it cannot throw every frame), the objects, lanes and points carry on, and it is counted as `structure_ingest`, `structure_lead` or `structure_frame` (the part of the code that threw); the first three are logged with `console.warn` ("structures: ... failed, structures dropped"). The next message draws them again.
- **Debugging.** `window.__viz.structures` has `count`, `ids`, `get(id)` (the drawn, damped vertices of one structure, its fade `a`, its warning level and tint, and the state of its scene node) and `group` (the three.js group).
- **Cost.** Arithmetic only, no allocation per frame (the scratch arrays are made once, at their caps, by design; there is no test that proves it). In Node, one message plus six frames and the lead search for 64 structures of 64 vertices took 5.16 ms (the timing test, bound 25 ms). Not measured in a browser, on a Jetson, or with the GPU work (meshes, draw calls: one mesh per structure with a line, so up to 128 more draw calls).
- **The simulator** sends a long building, a small building and a dog-leg wall about every 420 m of road ("Built-in simulator" below), so the layer is visible without a bridge. They are rigid and fixed to the ground, with 2 cm of noise per vertex when `noise` is on.

### Ground layer (experimental)

**Experimental.** The bridge computes it only when `ground.enabled` is `true` (default `false`; see [LiDAR bridge](02-bridge-lidar.md) and [Configuration](04-configuration.md)). Without a `ground` field in the messages the viewer draws nothing: the simulator and `feed_example.py` never send one, and a feed that does not send one is not affected. Nothing here has run on a real LiDAR or a Jetson; the viewer side was tested with synthetic grids (scenario S16 of the e2e test), and the bridge side with a recorded LiDAR session on the PC (see "Replaying a recording" below).

What it shows: a faint tint on the ground around the car, one square per grid cell (default 0.5 m, 80 x 48 cells, covering x from -20 to 20 m and y from -12 to 12 m around the vehicle origin), which says "this part of the ground looks paved" or "looks like grass or soil". The bridge decides this from the LiDAR's reflectivity (the point cloud's `intensity`): paved surfaces return less than vegetation floor. It is a hint for the eye, not a map and not a safety signal.

- **Colours.** Paved is a light blue-grey (RGB 165, 172, 186) at alpha 0.13; grass or soil is a dull green (80, 114, 78) at alpha 0.26. The numbers are small on purpose. Cells the bridge could not classify are not painted. Cells where the bridge saw something standing 0.3 to 1.5 m above the ground (the `obstacle` bit: a wall, a hedge, a person) are not painted either. A cell the bridge marks as uncertain (the `lowscore` bit) is drawn at 40% of its normal alpha. A grass cell with fewer than 3 grass cells among its 8 neighbours (cells off the grid count as not grass) is drawn at one third of its alpha, so lone cells do not look like patches. Code 3 in the two low bits is not defined and is drawn as unknown.
- **Where.** One flat plane at z = 0.01, under the lanes (0.02) and the path (0.03), one texel per cell with no smoothing, drawn before the other transparent things. It is a child of the same group as the lanes, so it also slides back with the car between messages. It is placed in the ego frame of the message that carried it (the bridge builds it from the cloud, up to 0.5 s before the message is sent) and then moved straight back along x by the distance the viewer has integrated since that message. Ego yaw is ignored (the feed has no yaw rate), so in a turn it drifts from the real ground until the next grid.
- **Update and expiry.** The bridge sends a grid about every 0.5 s (`ground.rate_hz` 2.0, range 0.5 to 10, rounded to the 10 Hz tick). A message without `ground` means "no change". The viewer hides the layer 3 s after the last grid it took in (`GROUND_TTL`), whatever else the feed sends; a later grid brings it back. A grid with the same size as the last one reuses its texture; a different size makes a new one.
- **`G` key.** Hides or shows the layer (see "Controls"). It does not stop grids from being taken in.
- **A bad grid** is dropped whole (a half-valid grid would paint the wrong place), counted (`ground` or `ground_rows`, see the bad-data table), and the previous grid stays until its 3 s run out. If applying a grid throws (not expected after cleaning), the layer is hidden and `ground_apply` is counted; the rest of the message is still drawn.
- **Message size.** One grid is `nx` x `ny` characters: 3840 for the default grid, so about 4 KB every 0.5 s. The viewer accepts up to 40 000 cells (a 200 x 200 grid was applied in the e2e test in under 250 ms in headless Chrome with software WebGL).

How good is it? Limits stated plainly:

- On the author's own two recordings (not shipped; they overlap in place, so how it carries over to other places is not known) the paved-versus-grass call reached a balanced accuracy of about 0.8. The precision for "grass" was low (about 0.1 to 0.4: most cells painted green are not grass), and beyond about 16 m the accuracy was near a coin flip. That is why far cells are drawn weaker. Whether the picture that builds up while driving is better than a single frame was not measured on real data.
- A **footpath cannot be told from a road** by LiDAR reflectivity: both are "paved". The viewer makes no claim about pavements, curbs or lanes. A camera segmentation model with a permissive licence would be the route to that; it has not been built.
- It needs the cloud's `intensity` field. If the field is missing or all zero, the bridge logs a warning and sends no grid.
- Not measured: its cost on the Jetson (on the PC the bridge's classifier took a few milliseconds per cloud frame; see [LiDAR bridge](02-bridge-lidar.md)).

Wire format of the field (also under "World-state message schema"): `ground`: `{"seq", "x0", "y0", "cell", "nx", "ny", "rows"}`. The bridge sends `x0` -20, `y0` -12, `cell` 0.5, `nx` 80, `ny` 48. `rows` is a string of exactly `nx * ny` characters; cell `(ix, iy)` is character number `ix * ny + iy` (`iy` changes fastest), covering x from `x0 + ix * cell` and y from `y0 + iy * cell`, and the character is `chr(48 + b)` with `b = code + 4 * obstacle + 8 * lowscore`, code 0 unknown, 1 paved, 2 grass or soil.

#### Replaying a recording

`bridge/tests/replay_recording.py` plays a recorded LiDAR session (an export folder with `lidar/chunk_*.npz`, optionally `odom.npz` and `tf_static.json`) through the real bridge code with no ROS and serves the viewer, so you can see the detector, the tracker, the static kinds and the ground layer on real scans on a PC. Add `--ground` to also send the ground layer (shorthand for `--set ground.enabled=true`; `--set ground.rate_hz=N` changes its rate). It uses ports 28000 (viewer) and 28765 (WebSocket) by default, and it only reads the recording. Its options are in the script's `--help`. It was run on the PC, not on a Jetson.

### Status pill

The status pill (`updateStatus`) is recalculated every frame:

| Text (class) | When |
|---|---|
| `STARTING` (red) | No `ws` parameter and no message yet. |
| `WAITING ws://...` (red) | A `ws` URL is set and no message has arrived yet. Checked: `WAITING ws://x`, also after the stub socket reported "open". Text that was dropped as a whole (not JSON, not text, not an object) does not count as a message, so the pill stays here. |
| `LIVE · N Hz` (green) | A `ws` URL is set, the socket is open, and the last message is under 1 s old. `N` is the number of messages in the last second. |
| `SIM · N Hz` (neutral) | Simulator mode and data is fresh. |
| `NO DATA` (red) | At least one message has arrived and the last one is more than 1 s old. |
| `RECONNECTING` (red) | A `ws` URL is set, the socket is not open, but the last message is under 1 s old. After 1 s it changes to `NO DATA`. |
| `ERROR: <message>` (red) | `main()` threw during start-up. A failure creating the WebGL renderer is not caught here (see "Browser requirements"). Not triggered in any test. |
| `DATA ERRORS · ` + one of the texts above (same colour as that text) | Added in front of the text, in every state, for 1 s after a message in which something was dropped or repaired (see "What the viewer does with bad data"). For example `DATA ERRORS · LIVE · 10 Hz`. It is the first thing in the text so that a narrow pill, which is cut off at its right end, still shows it. A feed that is legitimately over a cap (for example more than 200 objects per message) therefore shows the prefix all the time, which is accurate. |
| `VIEWER ERROR · see console` (red) | A frame threw an exception (it means a bug in the viewer, or something the cleaning did not foresee; it is not the "data dropped" case). Set from the render-loop `catch`; it stays until a frame completes, because each completed frame rewrites the pill. The next frame still runs. The first 3 such errors are logged with `console.error`; all are counted in `__viz.world.frameErrors`. A frame that throws every time keeps this text on screen. |

Speed readout: `ego.speed` (m/s) is eased with rate 8 per second and shown as `round(speed x 3.6)` in KM/H or `round(speed x 2.23694)` in MPH. A negative speed (down to -150 m/s) would show as a negative number. While the sender's `ego.speed` is unusable (text, `NaN`, `Infinity`, or beyond 150 m/s in size) the readout shows `--`; the scene keeps using the last good speed for 1 s and then 0 (see `ego`). A good speed brings the number back.

## Smoothing, extrapolation and timeouts

All numbers below are constants in `app.js`. "Headless run" means the Edge runs described above; there the page was drawn by software rendering at about 14 frames per second (about 70 ms per frame), so timings from it are coarse.

| Behaviour | Value |
|---|---|
| Object position | Each frame (`dt` limited to 1-100 ms), the drawn centre is the extrapolated message target plus an offset that decays at 8 per second (3 per second for an object judged fixed, with a 4 cm dead band); it was a first-order chase at 12 per second, and 22 per second before the steadier-objects change. See "How a drawn object follows the feed" below. The step response of the earlier rates was not measured again.
| Extrapolation | The target is the last message position moved on by the object's smoothed over-ground velocity minus the ego motion, for the time `t` since that message, capped at 0.3 s: `(vx - ego.speed + w y) * t` along x and `(vy - w x) * t` along y, where `w` is `ego.yaw_rate` of that message (0 when the field is missing). A fixed object uses velocity 0 (see below). The ego speed and yaw rate used are the ones from that message.
| Lanes, path, lights | Moved backward by `ego.speed * t` (the same 0.3 s cap) between messages, so they slide past the car (the yaw rate is not used for them). The geometry is rebuilt at every message. |
| Point cloud | Not moved between messages (it is added to the scene, not to the group that is shifted). It steps at the message rate. This is by code reading; it was not looked for on screen. |
| Yaw | Eases toward the target with rate 7 per second (was 12), taking the short way round; a fixed object of a static class turns at 2 per second with a 0.08 rad dead band. |
| Size (l, w, h) | Eases with rate 3.5 per second (was 5); a fixed object of a static class at 1.5 per second with a dead band of 6% of the size. |
| Class change (hysteresis) | The shown class changes only after 5 messages in a row carry the same new class (`CLASS_SWITCH_FRAMES = 5`). Checked: with a car turning "suv", the model stayed `car` for four messages and became `suv` on the fifth. A message with the old class (or a different new class) resets the count (code reading). The count is per message, not per drawn frame. At 10 Hz that is about 0.5 s. |
| Fade-in | A new object grows from zero size to full size over about 0.2 s (rate 5 per second, smoothstep). It is a scale-in, not transparency. Headless run: full size after 160 ms. |
| "Present" window | An object counts as present for 0.35 s after the last message that contained its id (an id with a live neighbour next to it that appeared as it vanished counts as gone after 0.15 s, see "How a drawn object follows the feed"). |
| Fade-out | When not present, it shrinks to zero over about 0.25 s (rate 4 per second; 14 per second for the hand-off case) and is then deleted. Headless run after a single message (earlier filter; not repeated): scale 1.00 at 305 ms, 0.78 at 381 ms, 0.02 at 532 ms, object deleted by 609 ms. |
| Minimum useful message rate | Because of the 0.35 s window, a feed slower than about 3 messages per second makes objects shrink and regrow between messages (derived from the numbers above; not run). The README says 10-20 Hz; nothing enforces it. |
| No-data timeout | More than 1 s since the last message shows `NO DATA`. At that moment the speed number is not reset (headless run: it kept showing 47 for an ego speed of 13 m/s). Lanes, path, lights and points are not cleared and stay on screen. Objects disappear after about 0.6 s. While data is fresh, lanes, path and lights are shifted back by up to `0.3 s x speed`. When `NO DATA` appears this shift is dropped, so the lanes, path and lights jump forward once by that amount (headless run: from -3.90 m to 0 at 13 m/s). |
| Warning tint | Rate 8 per second. |
| Reconnect | After the socket closes, it tries again after a fixed 1 s, forever, with no back-off. Checked with a stub socket: 1008 ms between close and the next attempt. A socket error calls `close()`, which leads to the same retry (checked: one retry). Bad messages never close the socket. A message that is not valid JSON (and not only wrong because of bare `NaN` / `Infinity`) is dropped, counted as `message_not_json`, and warned about once per kind in the console; a frame that is not text is counted as `message_not_text`. The next valid message is processed as usual (e2e test). An exception while a message is applied (not expected after cleaning) is caught per message, counted as `ingest_exception`, and the first 3 are logged. |
| Bad numbers in the smoothed state | `damp` and `dampAng` (the smoothing functions) snap to the target when the current value is not finite, and ignore a target that is not finite. `clamp(NaN)` returns the lower bound. The odometer values (`odom`, `odomAtMsg`) are reset to 0 if they are not finite. This is a second line of defence behind the cleaning; the e2e test plants `NaN` into the state and checks that the viewer recovers. |
| Unusable `ego.speed` | The HUD shows `--` at once. The scene keeps the last good speed for 1 s after the first unusable message, then uses 0. The first good speed afterwards restores the readout. |
| Camera | Each frame, if the camera position, the look-at point or the sideways follow value is not finite, the view is reset to the current preset (`setView`) and `world.frameErrors` goes up (no console message, no pill text). If the camera position is still not finite, the OrbitControls instance is disposed and a new one is made (OrbitControls keeps a private accumulator that can hold `NaN`, for example after a drag while the canvas height is 0). Covered by the e2e test (scenarios S6 and S12). |
| Render loop | Each frame is wrapped in `try/catch`. A frame that throws is counted (`world.frameErrors`, `world.lastFrameError`), the first 3 are logged with `console.error`, the pill shows `VIEWER ERROR · see console`, and the next frame still runs. Without this, three.js stops asking for frames after an exception and the picture freezes for good. |
| Replay on connect | The viewer does not ask for history. The bridge's `FeedServer` sends the latest frame to a new client only if it is under 1 s old (`feed_server.py`, read, not run). It also allows at most 8 viewers at a time (`max_clients`) and closes further connections with code 1013 (read; the viewer cap has a test in `bridge/tests/test_server.py`, see [Testing](07-testing.md)). |

A stalled feed therefore shows frozen objects for 0.3 s (the extrapolation cap), then objects shrinking away from 0.35 s on.

### How a drawn object follows the feed

All numbers are in the `FOLLOW` table of `app.js`, in the block between the markers `// <viewer-filter>` and `// </viewer-filter>`. The block is plain functions with no three.js in them, so a Node test can cut it out of the file (see below).

**What it replaced.** Each frame, the drawn centre chased the message position with a first-order lag of 12 per second. That passed most of the step of every 10 Hz message on to the screen, and it trailed every object by `speed / 12` metres: a tree seen from a car at 3 m/s was drawn 0.25 m ahead of where its message put it, at 20 m/s 1.7 m (ahead in the ego frame: a fixed tree approaches at -x, and the lagging filter sat at a larger x). In the harness (below), drawn parked cars were 0.21 to 0.25 m off the position the bridge published, and moving objects had an effective delay of 75 to 80 ms (the comment in `app.js` gives 0 to 5 ms for the new filter against 75 to 80 ms for the old one).

**What it does now.** The drawn box is the **extrapolated message target plus an offset** (feed-forward). The target is the last message position moved on by the object's velocity and the ego motion. When a new message arrives, the offset takes up the difference between where the old message had put the object at that instant and where the new one puts it, so nothing pops; the offset then decays. Because the target already moves with the object, nothing trails.

- **Position.** The offset decays at 8 per second for a moving object (`kMove`), and at 3 per second for an object judged fixed to the ground (`kFix`), and a fixed object ignores an offset under 4 cm (`dbFix`). The decay rate grows with the size of the offset, by the factor `1 + (offset / 1 m)^2`, so a real move of a metre or more is not trailed for long.
- **Fixed or moving, from the message alone.** The speed over the ground of the message is smoothed (0.5 per message). An object counts as fixed when that is below 0.3 m/s, and as moving again above 0.6 m/s. For the classes that cannot move (tree, bush, pole, wall, building, fence, barrier, bin, bench, planter, sign, bollard, cone) the limits are 1.5 and 2.5 m/s, because a "tree" with a noisy velocity is still a tree. A fixed object is extrapolated as fixed to the ground whatever velocity its message carries (that velocity is treated as noise); a moving one uses its smoothed velocity.
- **Heading and size.** For a fixed object of a static class, the heading follows at 2 per second and ignores a difference under 0.08 rad, and the size follows at 1.5 per second and ignores a difference under 6% of the size (taken as at least 0.2 m). Every other object follows heading at 7 per second and size at 3.5 per second (unchanged by this work).
- **Hand-off of ids.** The tracker sometimes gives the same thing a new id, so the old id's box would stand beside its successor until the 0.35 s hold ends. Now an id that has been missing from the feed for more than 0.15 s, with a live object (one seen within the last 0.15 s) within `0.3 x (L1 + L2) + 0.3` m of it (`L1`, `L2` the longer sides of the two boxes) **that appeared when it vanished**, fades out at 14 per second instead of 4. "Appeared when it vanished" means the neighbour's `born` time (when the viewer first saw its id) is not earlier than the missing object's last sighting minus 0.05 s. A neighbour that was already there does not count: an object that misses one or two messages next to an old neighbour keeps the normal 0.35 s hold and fade (a review showed that the first, broader rule could delete such an object after a 2-message dropout; the rule was narrowed, and a Node test covers the dropout). A box with no such neighbour keeps the old hold and fade.
- **Ego turn.** The extrapolation uses the optional `ego.yaw_rate` (rad/s, left turn positive): a point fixed to the ground moves by `(-v + w y, -w x)` per second in the ego frame. The structures use it too (they are moved along the exact circle arc, see "Structures"); lanes, path, lights and the point cloud do not. Without the field the behaviour is as if the yaw rate were 0. The field only helps as much as it is right: the bridge's yaw rate (an average over odometry that arrives irregularly at about 5 Hz) matches the odometry's own smoothed rate best when it is shifted by 0.4 s or more (correlation 0.90, 0.56 and 0.95 on the three windows below), so it follows a turn late. With the exact rate, the harness's "floor" figure for the turning recording (window C) fell from 1.09 to 0.18 m/s (a figure for the drawn ground speed of fixed boxes; its exact definition was not kept here); with the bridge's own rate the gain is smaller (not quoted).

**Measured** in an offline harness that replays windows of two private recordings through the real bridge and emulates the page at 60 fps (a Python port of this filter, whose output agreed with the real JavaScript to 7e-15 in a parity check). The harness is **not in the project**; the numbers cannot be reproduced from the project alone. Windows: A = `sept2` 200 to 260 s, B = `sept2` 386 to 446 s, C = `sept3` 0 to 48 s. These are drawn boxes of things that are fixed to the ground, on top of the tracker's own changes of [LiDAR bridge: steadiness](02-bridge-lidar.md#steadiness-of-lidar-tracks) (old filter on the new tracker output, then the new filter):

| Quantity (windows A / B / C) | Old filter | New filter |
|---|---|---|
| Acceleration of fixed boxes, 90th percentile (m/s2) | 18.6 / 18.1 / 38.2 | 6.5 / 5.8 / 16.2 |
| Jerk of fixed boxes, 90th percentile | | 69% / 70% / 40% lower |
| Second difference of position, 90th percentile | | 65% / 68% / 58% lower |
| Mean drawn ground speed of fixed boxes (should be 0), m/s | 0.36 / 0.40 / 0.81 | 0.34 / 0.39 / 1.02 |
| Objects drawn per frame (the hand-off, measured with the previous, broader rule; see below) | 28.0 | 27.1 |

The hand-off row was measured with the **previous** rule, which handed off to any live neighbour, old or new. The rule now in the code (only a neighbour that appeared when the object vanished) was **not re-measured** in the offline harness, so the 28.0 to 27.1 figure may be smaller now. The mean ground speed of window C, a recording with turns, got slightly **worse** without the yaw term; the `ego.yaw_rate` field is what brings it down (see above). **Cost:** the drawn box now follows the message with a wander (90th percentile 28 cm, against 19 cm for the old filter in the same emulation), because it no longer trails; the old filter's lag was a steady bias (the 0.21 to 0.25 m above), which the table does not count. **Not touched** by any viewer filter: class swaps (still after 5 consistent messages), heading flips of unknown and pedestrian boxes, and the tracker's own jumps. Nothing here was looked at on a real screen by a person, and the recordings contain no road vehicles.

**Tests.** [`tests/viewer_filter.test.mjs`](../tests/viewer_filter.test.mjs): 10 `node:test` tests of the filter block cut out of `app.js` (no browser, no ports, under 1 s). Run from the project root: `node --disable-warning=MODULE_TYPELESS_PACKAGE_JSON --test tests/viewer_filter.test.mjs`. They check: a fixed tree seen at 20 m/s is drawn where its message says (not 1.7 m ahead); no steady lag for an object at 1.3 m/s or at 8 m/s; a fixed tree whose message wobbles by 6 cm is drawn with less than half the path of the old filter, and a 2 cm step is not drawn; the velocity in a message for a fixed object is ignored, a moving one's is used; a fixed object that starts to move is followed within 0.3 m in 0.5 s; with a turning ego a fixed object stays on the ground with `ego.yaw_rate` and slides without it; a missing object next to a live one that appeared as it vanished fades out fast, a lone one keeps the old hold; an object that misses a message or two next to an old neighbour keeps the 0.35 s hold (full strength through a 0.2 s dropout); a non-finite offset heals; the class thresholds (a "tree" under 1.5 m/s counts as fixed, a pedestrian only under 0.3 m/s). The e2e test (S0 to S18) still passes with the filter in place.

## Limits

| Limit | Value | Where |
|---|---|---|
| Points drawn | 30 000 (`MAX_PTS`). Valid points beyond the first 30 000 are cut **silently** (this cap is old and documented; it is not counted as bad data). Checked: a message with 108 000 numbers (36 000 points) drew 30 000. A `points` array whose length is not a multiple of 3 is rounded down and counted (`points_length`). Invalid triples are dropped and counted (`points_point`). At most 4 x 30 000 triples are read, so junk after that is never looked at. | `sanitize.js` `cleanPoints`, `app.js` `setPoints` |
| Coordinates | Every x, y (and z of a point) must be a finite number with an absolute value of at most 1000 m. | `sanitize.js` `LIMITS.pos` |
| Objects per message | 200 (`LIMITS.objects`); more are dropped and counted (`object_too_many`). At most 800 entries (4 x 200) are read. | `sanitize.js` `cleanObjects` |
| Live objects in the viewer | 400 (`MAX_OBJECTS`), counting objects that are fading out. A new id beyond that is refused and counted as `object_too_many`, so a feed that invents new ids every message cannot grow the scene without end. Each object has its own cloned materials and its own meshes, so cost grows with object count. The simulator sent up to 15 in one message in ten 3000-step runs (usually 10 to 12). | `app.js` `MAX_OBJECTS`, `makeInstance` |
| Lanes | 64 lanes read per message; 2000 points per lane; 20 000 points in total; at most 16 strips per lane and 256 strips in all (a lane with bad points splits into strips). Over a cap: counted as `lane_too_many`, `lane_too_long` or `lane_fragmented`. | `sanitize.js` `cleanLanes` |
| Path | 2000 points; the path stops at the first bad point. | `sanitize.js` `cleanPath` |
| Traffic lights | 64 per message (at most 256 entries read). | `sanitize.js` `cleanLights` |
| Resampled lines | Each lane or path is resampled every 1 m (every 0.5 m for dashed). The output is capped at 4000 points per line and 60 000 points per message, so far-apart points cannot make the loop run for ever. | `app.js` `resample`, `ingest` |
| Camera distance | 3 to 90 m | `app.js` `controls.minDistance`, `maxDistance` |
| Simulator range | Objects farther than 110 m from the car are not sent. | `sim.js` `buildMessage` |
| Message size | No limit in the viewer. The cleaning bounds the work done after parsing; `JSON.parse` itself reads the whole text, so a huge message still costs time and memory there. | |
| Pixel ratio | `min(devicePixelRatio, 2)` | `app.js` |

The per-field limits (speeds, dimensions, yaw, id length and so on) are in the schema tables below.

## Built-in simulator (`sim.js`)

It makes the same JSON a tracker would, at 10 Hz (`setInterval` every 100 ms), with no network. It is used when there is no `ws` parameter. Numbers below marked "measured" come from ten Node runs of 3000 steps; they vary from run to run because the simulator is random.

- **Road.** A curved road (curvature is a sum of two sines), three lanes each 3.6 m wide with centres at y = -3.6, 0 and +3.6 (relative to the road centre), so four lane lines at y = -5.4, -1.8, +1.8 and +5.4: the two outer ones solid and the two inner ones dashed. Lane lines are sent from 15 m behind to 110 m ahead, one point every 3 m. The planned path follows the ego lane for `35 + 3.5 x speed` metres (about 80 m at 13 m/s), one point every 3 m.
- **Ego.** Starts at 13 m/s with a desired speed of 14 m/s, and follows the traffic with the Intelligent Driver Model (a = 1.6, b = 2.2, s0 = 3 m, T = 1.4 s). Ego length 1.65 m, width 1.3 m (the go-kart's footprint, rounded to 0.05 m; sent as `ego.length`, `ego.width`; the IDM gaps use them). The ego treats a pedestrian crossing in its lane as a leader and brakes for it, so the speed readout drops, sometimes to 0 (measured: minimum 0 in nine of ten runs, 1.7 m/s in the other; maximum about 13.4 m/s).
- **Traffic.** Vehicles drawn at random as 60% car, 20% SUV, 12% truck, 8% bus. Trucks and buses drive at 8-11 m/s, other traffic ahead at 10-16 m/s and traffic behind at 15-19 m/s. All follow the same IDM. The simulator keeps at least seven vehicles ahead (spawned 110-140 m ahead) and about two behind.
- **Cut-ins and lane changes.** Every 9-18 s a car or SUV in a side lane 10-42 m ahead moves into the ego lane at 1.2 m/s. In addition, on average once every 5 s a random vehicle changes lane if the target lane is clear.
- **Buildings and walls.** Every 420 m of road the same three structures repeat, fixed to the ground: a 42 m building on the left with a 10 m bay set back 5 m (closed, 14 m high, front 14 m from the road centre), a small separate building on the right (closed, 7.5 m high, 14 x 13 m) and a free-standing dog-leg wall further on (open, 3.2 m high, 0.5 m thick). They are sent as `structures` when one of their vertices is within 110 m of the car and not more than 50 m behind (the same cut-off style as for objects), with 2 cm of Gaussian noise per vertex when noise is on. The sides that face the sensor also get about 1.2 points per metre in the fake LiDAR, up to 70 m. A real sensor would see only the facade that faces it, and the bridge sends a ring only when every wall was seen from outside; the simulator knows the whole shape, so its buildings are closed on purpose. The ids are `period * 10 + 1..3`.
- **Trees and hedges (`?foliage=`).** Every 420 m of road (the same period as the buildings) four things repeat, fixed to the ground: a 14 m hedge of ten bushes on the right, a lone tree on the right, a lone tree on the left and a dense stand of six trees on the right (about 15 x 11 m). The fake LiDAR draws points on the crowns (about one per 0.1 m2 of the side that faces the sensor, at most 90 a crown). What the boxes are depends on `foliage`: `clean` (the default) sends one `tree` / `bush` box per crown, as the bridge's crown map does; `messy` sends ONE box for a whole cluster (the hedge or the stand becomes one 14 m or 15 m box) with a new id every 8 s, which is what the bridge sent before the crown map; `off` sends no foliage. The points are the same in all three. `?foliage=` is not case sensitive; anything else logs `foliage=... is not clean, messy or off: using clean` in the browser console and uses `clean`. It is ignored when `ws` is set. Tested in `tests/trees.test.mjs` (all three modes pass the sanitizer untouched).
- **Pedestrian.** Every 28-45 s one starts 8 m to a side of the road, 55 m ahead, and crosses at 1.4 m/s.
- **Cyclist.** Every 35-60 s one starts 80 m ahead at y = -6.8 m (outside the right lane) at 5 m/s.
- **Fake LiDAR.** Eight rings of ground points (elevation angles -2, -3, -4.5, -6, -8, -10.5, -13 and -16 degrees, assuming a sensor 1.9 m high, one point per 2 degrees of azimuth, all at z = 0) plus up to 260 surface points on each object, `min(260, 3200 / (|x| + 8))`, at heights between 0.2 m and the object's height. Measured: 1635 to 2879 points per message (before the buildings were added; the structure sides add a few hundred points, not measured again).
- **Traffic light.** A green light 4.5 m to the left of the road centre appears when the next 500 m mark of the road is between 30 m and 100 m ahead. Measured: present in 369 to 504 of 3000 messages.
- **Noise (default on).** Position jitter with standard deviation 0.05 m, yaw jitter 0.02 rad, and a 1% chance per message that a car is reported as an SUV or the reverse (to show the class hysteresis).
- **Message size.** Average 33 to 36 KB, maximum 39 to 47 KB (measured with `JSON.stringify`, before the buildings and the `structures` list were added; not measured again).
- **Yaw rate.** It sends `ego.yaw_rate` (road curvature times speed), so the structures and the extrapolation follow the bends.
- **Fields it sends beyond the viewer's needs.** `t`, `ego.steer` (computed with a fixed 2.9 m wheelbase), and `objects[].speed`. The viewer ignores `t` and `objects[].speed`; `ego.steer` is cleaned and stored but never used.
- **Not simulated:** vans, cones, motorcycles, unknown objects, the static classes other than tree and bush (pole, bench and the rest; the buildings and walls above are `structures`, not objects), the `ground` layer (the simulator never sends a grid; a sanitizer test checks this), red or yellow lights, objects other than at ground level, real LiDAR geometry (it is a decoration, not a sensor model).

Classes the simulator emits (measured, before the trees were added): `car`, `suv`, `truck`, `bus`, `pedestrian`, `bicycle`; with `foliage` not `off` it also sends `tree` and `bush`.

The simulator hands its messages to the same `ingest` (and so to `cleanMessage`) as the WebSocket path, but without the text parsing step. In `tests/sanitize.test.mjs`, 3000 simulated steps with noise and 3000 without produce zero bad values.

Status: [DONE-TESTED] (Node runs of 3000 steps, plus the UI in `SIM` mode in headless Edge with a screenshot).

## `feed_example.py`: a template feed

Status: [DONE-TESTED] on the PC for the server and the messages it sends (a copy with the port changed was run for 3 s and a Python client received 29 text messages, about 2 KB each, with the expected fields). [DONE-UNTESTED-ON-HARDWARE] for the browser connecting to it, and for any use on a Jetson.

What it does:

- Starts a WebSocket server on `127.0.0.1:8765` using the `websockets` package.
- Every 0.1 s (`HZ = 10`) it builds one message with `build_world_state(t)` and broadcasts it to all connected clients as JSON text. It never sends a client anything else, and ignores what clients send.
- The fake scene: ego speed fixed at 13 m/s, steer 0; four cars with fixed dimensions (a car 28 m ahead in the ego lane going 10 m/s, an SUV and a truck in side lanes, and a car overtaking from behind). Their x position moves with the speed difference. When x leaves -40..120 m it wraps by teleporting, so an object will suddenly fly across the screen at the wrap (cosmetic, demo only). Four lane lines at y = -5.4, -1.8, +1.8, +5.4 (outer two solid, inner two dashed, points every 5 m from -15 to 110 m), and a straight path from 0 to 75 m. No `points`, no `lights`, no `ego.length`/`ego.width` (the viewer uses the go-kart's own size, 1.65 x 1.295 m).
- Its `vx` is the object's own over-ground speed (10 m/s for the lead), matching the protocol: the viewer subtracts the ego speed.

Requirements: the `websockets` package, new enough to have `websockets.broadcast` and a one-argument connection handler (`handler(ws)`). `bridge/feed_server.py` says Ubuntu 22.04's apt `python3-websockets` is version 9. From memory of the upstream release notes (not checked here, no network), `websockets.broadcast` and the optional `path` argument of the handler arrived after version 9, so the template would probably not run with that apt package. The run above used websockets 15.0.1 on the PC. Use `pip install websockets`, or use `bridge/feed_server.py`, which is written for versions 9 to 15 (per its docstring; versions 9 to 14 were not tried here).

How to adapt it to your own tracker:

1. Keep the server part (`handler`, `main`). Change the listen address from `127.0.0.1` to `0.0.0.0` (or the interface you want) if the browser is on another machine.
2. Replace `build_world_state(t)` with a function that reads your tracker's latest output and returns a dict with the fields in the schema below. Do not block in it; it is called 10 times a second from the same loop that sends.
3. Give each tracked object a stable `id` that survives frames. The viewer keys everything on `id`.
4. Convert to the ego frame: x forward, y left, z up, metres, radians. Convert velocities to over-ground velocity in ego axes (a parked car has `vx = 0`).
5. Send plain numbers (no `NaN` or `Infinity`: they are not valid JSON, and Python's `json.dumps` writes them by default). The viewer repairs such text (the value is dropped like any bad value, the rest of the message is used, and the message is counted as `nonfinite_literal`, so the pill shows `DATA ERRORS · `), but other JSON parsers would reject it. Use `json.dumps(msg, allow_nan=False)` as the bridge does (the `broadcast` call in `bridge/ros2_bridge.py`). Also send real numbers, not numeric strings: `"12"` is not converted.
6. Send tracker output, not raw detections. The viewer smooths and extrapolates, but it cannot repair unstable ids or jumping boxes.

## World-state message schema

One JSON object per WebSocket text message. Binary frames are not supported: a frame that is not text is dropped and counted as `message_not_text`. Send at 10-20 Hz; the viewer works from about 3 Hz upward (see the timing table). All fields are optional as far as the viewer's code is concerned: an empty object `{}` is accepted.

Every message goes through `parseFeed` and `cleanMessage` in `sanitize.js` before it is drawn. The rules in all the tables below are the ones in that file:

- A message that is valid JSON is used as it is. If `JSON.parse` fails only because of bare `NaN`, `Infinity` or `-Infinity` tokens (outside strings), they are replaced by a marker string and the rest of the message is used. A field that held a marker is dropped like any other bad value. The message is counted as `nonfinite_literal` and there is a console warning (once per kind). Any other bad text is dropped (`message_not_json`).
- A message that is not a JSON object (`null`, a number, a string, an array) is dropped (`message`). A dropped message does not count as data: the pill does not turn `LIVE` for it.
- The smallest wrong thing is dropped, never the frame: one object, one lane point, one field. The result of cleaning is always a new object; nothing is shared with the input, and each field is read once.
- Numbers must be real JSON numbers. Numeric strings such as `"12"` are **not** converted (before the cleaning was added they usually worked by accident).
- Every dropped item is counted by kind (the third column of the table in "What the viewer does with bad data" and the "Notes" columns below name the kinds).

Conventions: ego frame, right-handed. Origin = the centre of the drawn ego vehicle (the go-kart is drawn centred on (0, 0), and the lead gap subtracts half the drawn ego's own length: 0.827 m for the go-kart). x forward, y left, z up. Metres, radians, seconds, m/s. Yaw is rotation about z, counter-clockwise seen from above, 0 = pointing along +x. Objects sit on the ground plane z = 0 and have no z coordinate of their own.

### Top level

| Field | Type | Unit | Used by the viewer? | If missing or wrong |
|---|---|---|---|---|
| `t` | number | s | No (not even read) | Nothing happens, whatever it holds. |
| `ego` | object | | Yes | Missing or `null`: speed is treated as 0, nothing counted. Present but not an object (a number, a string, a list): treated like missing and counted (`ego`). |
| `objects` | array of object | | Yes | Missing, `null` or `[]`: no objects (existing ones fade out after 0.35 s). Present but not a list: no objects, counted (`objects`). |
| `lanes` | array | | Yes | Missing or `[]`: no lane lines. Present but not a list: no lane lines, counted (`lanes`). |
| `path` | array of `[x, y]` | m | Yes | Missing or `[]`: no path ribbon, lead corridor is straight on `y = 0`, camera does not slide sideways. Present but not a list: same, counted (`path`). |
| `lights` | array of object | | Yes | Missing: no lights. Present but not a list: no lights, counted (`lights`). |
| `points` | flat array of numbers | m | Yes | Missing or `null`: the cloud is cleared (draw count set to 0). `[]` also clears it. Present but not a list: cleared, counted (`points`). |
| `structures` | array of object | | Yes (optional) | Missing, `null` or `[]`: no structures (the ones on screen hold for 0.35 s and fade out in 0.5 s). Present but not a list: none, counted (`structures`). Unlike `ground`, a missing field is **not** "no change": every message carries the full list. See "Structures (buildings and walls as one shape)" and "`structures`" below. |
| `ground` | object | | Yes (optional, experimental) | Missing or `null`: no change (the last grid stays for up to 3 s, then the layer is hidden). A bad grid is dropped whole and counted (`ground`, `ground_rows`). See "Ground layer (experimental)" and "`ground`" below. |

Any other field is ignored. The viewer keeps no state about fields between messages except as described below (`objects` are tracked by id; lanes, path, lights and points are replaced entirely by each message; a message without `lanes` clears the lane lines, and so on). One bad field never stops the other fields of the same message from being applied.

### `ego`

| Field | Type | Unit | Meaning | If missing or wrong |
|---|---|---|---|---|
| `speed` | number | m/s | Over-ground speed of your car. Drives the speed readout, lane/path sliding, extrapolation, dash pattern and the gap warning. | Missing or `null`: 0, not an error (so `null` means "missing", not "unknown"). A number with `abs(v) <= 150` is used (negative values too). Anything else is **unusable**: text (including `"12"`), `NaN`, `Infinity`, a list, or beyond 150 m/s. It is counted (`ego_speed`); the HUD shows `--`; the scene keeps the last good speed for 1 s after the first unusable message and then uses 0. The next good speed restores the readout (the old viewer kept `NaN` until a reload). |
| `steer` | number | rad | Cleaned and stored (`world.steer`), but never used. | Missing or `null`: 0. A number with `abs(v) <= 1000` is kept; anything else becomes 0 and is counted (`ego_field`). |
| `length` | number | m | The ego's length. With the go-kart drawn it is IGNORED by the viewer: the lead gap is measured from the drawn kart's nose (`x - hx - 0.827`) and the kart is always drawn at its true size. Only the sedan fallback uses it, stretched to it, and only when it is 2.5 m or more (a smaller number is ignored; the sedan keeps 4.7 m). With the bridge it also sizes the self-return filter. | Missing or `null` keeps the previous value. A number from 0.5 to 30 is used. Anything else is ignored (previous value kept) and counted (`ego_field`). |
| `width` | number | m | The ego's width. Same use as `length` (the sedan fallback ignores a width under 1.2 m; the kart's own width, 1.295 m, is what is drawn). | Same, with the range 0.3 to 10. |
| `yaw_rate` | number | rad/s | Optional. The ego car's turn rate, left turn positive. Used to extrapolate objects and to carry the structures between messages (a point fixed to the ground moves by `(-v + w y, -w x)` per second in the ego frame; the structures use the exact circle arc, capped at 0.3 s); lanes, path, lights and the point cloud ignore it. The bridge sends it (rounded to 4 decimals). | Missing or `null`: left out, and the viewer uses 0 for that message (not an error). A finite number with `abs(v) <= 10` is kept; anything else (text, `NaN`, `Infinity`, beyond 10 rad/s) is dropped and counted (`ego_field`). |

The ego height is fixed at 1.45 m; it cannot be set. `length` and `width` take effect only when the `ego` object is present in the message.

### `objects[]`

| Field | Type | Unit | Meaning | If missing or wrong |
|---|---|---|---|---|
| `id` | number or string | | **Stable** track id. The viewer creates one drawn object per id, and deletes it 0.35 s (plus fade) after the id last appears. Numbers and strings are different keys (`7` and `"7"` give two objects; seen with the old viewer, not re-run). | Must be a non-empty string of at most 128 characters, or a finite number. Missing, `null`, empty, longer than 128, a boolean, a list or `NaN` / `Infinity` text: the **object is dropped** (`object_id`). Duplicate ids in one message: the **first one with a valid position wins**, later ones are dropped (`object_duplicate`). (Before: objects without an id shared one slot and the last duplicate won.) |
| `cls` | string | | Class name (case-insensitive). See the class table. | Missing, `null`, empty or unknown name: drawn as `unknown`, nothing counted. Not a string, or longer than 128 characters: `unknown` and counted (`object_field`). Spaces are not trimmed (checked with the old viewer: `"  car"` is `unknown`). |
| `x`, `y` | number | m | Centre of the box in the ego frame. | **Required.** Each must be a finite number with `abs(v) <= 1000`. Otherwise the **object is dropped** from that message (`object_pose`). An object already on screen is then not updated by that message; if its id stays bad, it counts as absent and fades out after 0.35 s plus the fade, and it comes back (as a new object) when good data returns. |
| `yaw` | number | rad | Heading of the box. | Missing: 0 for a new object, previous heading for an existing one. A finite number with `abs(v) <= 1000` is used. Anything else is ignored like a missing value and counted (`object_field`). The viewer does not wrap large angles into 0..2 pi; it refuses them. |
| `l`, `w`, `h` | number | m | Box length (along heading), width, height. | Missing, `null` or exactly `0`: the nominal size for the class (table below), nothing counted (the bridge sends 0 for unknown). Otherwise a finite number from 0.01 up to 60 (`l`), 30 (`w`) or 15 (`h`) is used. Anything else (negative, below 0.01, above the maximum, text, `NaN`) gives the class default and is counted (`object_field`). (Before: a negative value mirrored the model and a huge value was drawn as given.) |
| `vx`, `vy` | number | m/s | **Over-ground** velocity expressed in ego axes. A parked car has `vx = 0`; a car driving the same speed as you in your lane has `vx` equal to your speed. Used for extrapolation, and `vx` for the gap warning. | Missing or `null`: 0 (the object is treated as stationary), nothing counted. A finite number with `abs(v) <= 200` is used. Anything else becomes 0 and is counted (`object_field`). |
| `speed` | number | m/s | Not used. | Ignored (not read). |

Any other key on an object is ignored. An entry in `objects` that is not an object (`null`, a number, a list) is dropped and counted (`object`). At most 200 objects are taken from one message; the rest are dropped and counted once (`object_too_many`). The viewer also keeps at most 400 live objects (see "Limits").

### Class names and aliases

The viewer lower-cases `cls`, maps aliases, and treats anything not in the nominal-size table as `unknown`. The viewer knows 22 classes. Aliases (exactly the map in `app.js`; the checked results agree). The last column says where the shape comes from (the file names are in "Models per class"):

| You send | Shown as | Shape |
|---|---|---|
| `car`, `sedan`, `vehicle`, `hatchback`, `taxi` | `car` | `.glb` |
| `suv`, `pickup` | `suv` | `.glb` |
| `van`, `minivan` | `van` | `.glb` |
| `truck`, `lorry`, `trailer` | `truck` | `.glb` |
| `bus` | `bus` | procedural |
| `motorcycle`, `motorbike` | `motorcycle` | procedural |
| `bicycle`, `cyclist`, `bike` | `bicycle` | `.glb` (bike and rider) |
| `pedestrian`, `person`, `ped` | `pedestrian` | `.glb` |
| `cone`, `traffic_cone` | `cone` | `.glb` |
| `tree` | `tree` | `.glb` (Kenney Nature Kit) |
| `bush`, `hedge`, `shrub`, `vegetation` | `bush` | `.glb` (Kenney Nature Kit) |
| `pole`, `lamp`, `lamp_post`, `lamppost`, `streetlight`, `street_light`, `column`, `post` | `pole` | procedural |
| `bench` | `bench` | `.glb` (Kenney Retro Urban Kit) |
| `wall`, `structure` | `wall` | procedural |
| `building` | `building` | procedural |
| `fence` | `fence` | `.glb` (Kenney Retro Urban Kit) |
| `barrier` | `barrier` | `.glb` (Kenney City Kit Roads) |
| `bin`, `trash_can`, `dumpster` | `bin` | `.glb` (Kenney Retro Urban Kit) |
| `planter` | `planter` | `.glb` (Kenney City Kit Suburban) |
| `sign`, `traffic_sign` | `sign` | `.glb` (Kenney City Kit Roads) |
| `bollard` | `bollard` | procedural |
| `unknown`, or anything else (`tram`, `stop_sign`, `""`, `null`, a number) | `unknown` | translucent box |

The bridge's LiDAR detector sends `structure` for a solid thing it cannot name (drawn as a wall) and, when it can tell, `tree`, `bush`, `pole`; camera labels can add `bench`, `planter` and `sign` (see [LiDAR bridge](02-bridge-lidar.md) and [Camera labels](03-camera-labels.md)). `wall`, `building`, `fence`, `barrier`, `bin` and `bollard` are accepted by the viewer, but the bridge does not send them as far as the code shows (checked for `structure`, `tree`, `bush`, `pole`, `bench`, `planter`, `sign` in `bridge_core.py`). For `tree`, `bush` and `pole` the bridge does not take a heading from the box (its yaw is not meaningful), which does not matter for the round shapes. Any class, including these, can become the lead object in the gap warning (see "Lead-vehicle gap label").

Nominal sizes (l x w x h, metres) used when the message omits `l`, `w` or `h`, sends exactly 0, or sends a value the cleaning refused:

| Class | Length | Width | Height |
|---|---|---|---|
| car | 4.6 | 1.9 | 1.5 |
| suv | 4.9 | 2.0 | 1.8 |
| van | 5.2 | 2.0 | 2.0 |
| truck | 8.5 | 2.5 | 3.3 |
| bus | 11.5 | 2.55 | 3.3 |
| motorcycle | 2.1 | 0.8 | 1.5 |
| bicycle | 1.8 | 0.6 | 1.7 |
| pedestrian | 0.6 | 0.6 | 1.75 |
| cone | 0.4 | 0.4 | 0.7 |
| unknown | 1.5 | 1.5 | 1.5 |
| tree | 3.0 | 3.0 | 5.0 |
| bush | 1.6 | 1.6 | 1.0 |
| pole | 0.3 | 0.3 | 4.0 |
| bench | 1.6 | 0.6 | 0.9 |
| wall | 4.0 | 0.5 | 2.5 |
| building | 8.0 | 6.0 | 8.0 |
| fence | 3.0 | 0.2 | 1.2 |
| barrier | 1.8 | 0.5 | 0.9 |
| bin | 0.6 | 0.6 | 1.0 |
| planter | 1.0 | 1.0 | 0.7 |
| sign | 0.5 | 0.2 | 2.2 |
| bollard | 0.25 | 0.25 | 0.9 |

When a message omits the sizes (or they are replaced as above), the nominal size is taken from the class named in that same message (read from the code: it follows the class in the message, even before the 5-message class change takes effect). The size then eases toward it at rate 3.5 per second.

### `lanes[]`

Each entry is either a plain polyline, `[[x, y], [x, y], ...]` (drawn solid), or an object `{"type": "solid" | "dashed", "pts": [[x, y], ...]}`. The key `points` is accepted instead of `pts` (`pts` is used when it is a list). Any `type` other than `"dashed"` is drawn solid. Points are in metres in the ego frame; only x and y are kept, a third value is ignored. A lane needs at least 2 points. Lane lines are resampled to 1 m (0.5 m when dashed) and drawn as ribbons 0.13 m wide.

Bad data in a lane:

- A point that is not a list, or whose x or y is not finite or has `abs(v) > 1000`, is dropped and counted (`lane_point`). It **splits the lane**: the points before and after it become separate strips, so no line is drawn across the gap. A strip with fewer than 2 points is dropped without being counted.
- An entry that is not a list and not an object with a list in `pts` or `points` is dropped (`lane`).
- At most 64 lanes are read per message (`lane_too_many`), 2000 points per lane and 20 000 in total (`lane_too_long`), 16 strips per lane and 256 strips in all (`lane_fragmented`).

### `path[]`

A list of `[x, y]` points in metres, the planned path of your car, in order of increasing x (the lead-vehicle lookup assumes this). The viewer prepends a point 8 m behind the first point (same y) so the ribbon starts under the car. The path's lateral position is also used to pick the lead vehicle and to steer the camera.

Bad data in the path: the path **stops at the first bad point** (not a list, or x or y not finite, or `abs(v) > 1000`), which is counted (`path_point`); the good points before it are kept and the rest are ignored, because joining the two sides would draw a line the sender never sent. At most 2000 points are read (`path_too_long`). Only x and y are kept. The order is not checked.

### `lights[]`

`{"x": m, "y": m, "state": "red" | "yellow" | "green"}`. The word is `yellow`, not `amber`. Any other `state` (or none) shows an unlit light, nothing counted (checked with `"blue"` in the old viewer). `x` and `y` must be finite with `abs(v) <= 1000`; otherwise the light is dropped and counted (`light`), as is an entry that is not an object. At most 64 lights are taken per message (`light_too_many`).

### `points`

A flat array `[x0, y0, z0, x1, y1, z1, ...]` in metres in the ego frame, with z measured from the ground. Not a list of triples. At most 30 000 points are drawn; valid points beyond that are cut silently (a documented cap, not counted). Keep it decimated. A triple with a value that is not finite or has `abs(v) > 1000` is dropped and counted (`points_point`); a length that is not a multiple of 3 is counted once (`points_length`) and the extra values are ignored; a `points` value that is not a list clears the cloud and is counted (`points`). The cleaned points are copied into a new `Float32Array`. Size of one message (measured with random numbers rounded to 2 decimals in a 100 m box; real data with shorter numbers is smaller): 30 000 points are about 520 KB with compact separators, and about 610 KB with Python's default separators. At the bridge's default of 8000 points (`lidar.max_points` in `bridge/bridge_params.yaml`) the same estimate gives about 140 KB per message. The real bridge class in the fake-sensor demo produced 112 to 126 KB per message (about 1.2 MB/s per viewer at 10 Hz); see [Overview](00-overview.md#main-path-lidar-to-browser). That was on a PC with simulated data, not on a Jetson.

### `ground`

Optional and experimental (see "Ground layer (experimental)" above for what it draws and how far to trust it). An object `{"seq": int, "x0": m, "y0": m, "cell": m, "nx": int, "ny": int, "rows": "<nx*ny characters>"}`:

| Field | Rule |
|---|---|
| `seq` | An integer, or missing (kept as `null`). Used only by the tests and for debugging (`__viz.ground.seq`). |
| `x0`, `y0` | Finite numbers with an absolute value of at most 200 m: the ego-frame position of the grid's corner (lowest x, lowest y). |
| `cell` | Cell edge in metres, from 0.1 to 5. |
| `nx`, `ny` | Integers from 1 to 400, with `nx * ny` at most 40 000. |
| `rows` | A string of exactly `nx * ny` characters, each with a character code from 48 to 63 (`'0'` to `'?'`). Cell `(ix, iy)` is character `ix * ny + iy`. Character code minus 48 is `b`: its low two bits are the surface (0 unknown, 1 paved, 2 grass or soil, 3 treated as unknown), bit 2 (value 4) means an obstacle stands there (not painted), bit 3 (value 8) means the call is uncertain (drawn fainter). |

The grid is in the ego frame at the time of the message (the bridge: of the cloud it was built from). Any field that fails its rule drops the whole grid: a wrong `x0`, `y0`, `cell`, `nx`, `ny`, `seq` or a `ground` that is not an object counts as `ground`; a `rows` that is not a string of the right length with allowed characters counts as `ground_rows`. The length of `rows` is compared before any character is looked at, so a huge string costs nothing. The rest of the message is applied as usual. A feed that wants the layer to stay must send a grid at least every 3 s.

### `structures`

Optional. A list of at most 64 objects, one per building, facade or wall: `{"id": int, "h": m, "pts": [[x, y], ...], "closed": bool, "t": m}`. How it is drawn is under "Structures (buildings and walls as one shape)". The bridge fills it from the LiDAR (section 8b of the [LiDAR bridge](02-bridge-lidar.md#8b-the-structures-layer-building-and-facade-outlines)); any other sender can use it too (the simulator does).

| Field | Rule |
|---|---|
| `id` | Required. A non-negative integer (a safe integer; a string or a float is refused). One shape per id; the bridge never reuses an id. A bad id, or an item that is not an object, drops the item (`structure_item`). A second item with an id already seen in the message is dropped, the first stays (`structure_duplicate`). |
| `h` | Required. Height in metres, a finite number from 0.5 to 60 (edges included). Anything else drops the item (`structure_item`). The bridge sends at most 6.5 and says it is a lower bound for tall buildings. |
| `pts` | Required. A list of `[x, y]` in the ego frame of the message, metres, each a finite pair with an absolute value of at most 1000. 2 to 64 vertices for an open polyline, 3 to 64 for a ring. A list that is missing, not a list, too short or too long (checked by length, before any vertex is read) drops the item; so does **one bad vertex** (`structure_pts` for all of these). The whole structure goes and not just the vertex, on purpose: skipping a vertex would join its neighbours with a wall that was never sent, and clamping would move a corner. The cost is one structure for one message, and the viewer keeps drawing it for 0.35 s from the last good message. |
| `closed` | Optional boolean. `true`: a ring (the last vertex is **not** repeated: the viewer closes it, and drops a repeated closing vertex if it finds one). `false`, missing or `null`: an open polyline, which is what a wall seen from one side is. Any other type drops the item (`structure_item`). |
| `t` | Optional wall thickness in metres, for an open polyline (a ring is drawn as its footprint and ignores it). A finite number from 0.05 to 5; default 0.4. A bad value uses the default and is counted (`structure_field`); the structure stays. |

Any other key is ignored. More than 64 valid structures: the first 64 are kept and the overflow is counted once (`structure_too_many`); a list is read at most 4 times its cap (256 items), so junk cannot keep the tab busy. The viewer then refuses a new id when 128 are alive (the same kind, counted per refused structure) and refuses a degenerate shape (`structure_degenerate`); see "What the viewer does with bad data". The bridge's own rules for what it sends (nearest first, within a 60 m window of the car, at most 64 vertices, a ring only when every wall was seen from outside) are in the LiDAR page and are not required by the viewer: a sender may send any simple polygon, and a ring that crosses itself still draws (the triangulation does not hang) but may look wrong.

### What the viewer does with bad data

Before the input cleaning was added, one bad number could stay in the viewer's state until the page was reloaded, an infinite coordinate could hang the tab, and a `NaN` in the text made the browser reject the whole message. Now `sanitize.js` cleans every message first (see the rules at the top of this section and the "Notes" columns above). This table lists the causes, what the viewer does, and the counter kind that goes up. The kinds are the keys of `window.__viz.world.badKinds`.

| Cause | What the viewer does | Counter kind |
|---|---|---|
| Text that is not JSON (and not only wrong because of `NaN` / `Infinity`) | Whole message dropped. Not counted as data (the pill does not turn `LIVE` for it). | `message_not_json` |
| A WebSocket frame that is not text (binary) | Dropped, same as above. | `message_not_text` |
| Bare `NaN`, `Infinity` or `-Infinity` in the text (outside strings) | Text repaired: each token becomes a marker, the rest of the message is used. Each field that held a marker is dropped like any other bad value and counted under that field's kind. | `nonfinite_literal` (once per message), plus the field's kind |
| JSON that is not an object (`null`, a number, a string, a list) | Whole message dropped. Not counted as data. | `message` |
| A message that cannot be read at all (only possible for input that did not come from JSON, such as a getter that throws) | Dropped. Not counted as data. | `message_unreadable` |
| `ego` present but not an object | Treated as missing. | `ego` |
| `ego.speed` text, `NaN`, `Infinity` or above 150 m/s in size | HUD shows `--`; the scene keeps the last good speed for 1 s, then uses 0. A good speed restores everything. | `ego_speed` |
| `ego.steer` bad; `ego.length` or `ego.width` outside the range; `ego.yaw_rate` not finite or beyond 10 rad/s | `steer` becomes 0; length and width keep their previous value; the yaw rate is left out (the viewer uses 0). | `ego_field` |
| `objects`, `lanes`, `path`, `lights` or `points` present but not a list | That part is empty (the cloud is cleared). | `objects`, `lanes`, `path`, `lights`, `points` |
| An `objects` entry that is not an object | Entry dropped. | `object` |
| Object with a missing or bad `id` | Object dropped. | `object_id` |
| Object with an `id` already seen in the same message | The first one is kept, this one is dropped. | `object_duplicate` |
| Object with `x` or `y` missing, not finite, or beyond 1000 m | Object dropped from this message. | `object_pose` |
| Bad `yaw`, bad `l` / `w` / `h`, bad `vx` / `vy`, bad `cls` | Smallest fix: `yaw` ignored, size becomes the class default, velocity 0, class `unknown`. The object is still drawn. A size of exactly 0 or a missing size is not an error. | `object_field` |
| More than 200 objects in a message | Extra entries dropped. | `object_too_many` |
| A new id when 400 objects are already alive in the viewer | The new object is refused. | `object_too_many` |
| A lane point that is not a pair of finite numbers within 1000 m | Point dropped, the lane is split there (no line across the gap). | `lane_point` |
| A lane entry with no list of points | Entry dropped. | `lane` |
| More than 64 lanes; more than 2000 points in a lane or 20 000 in all; more than 16 strips in a lane or 256 in all | Extra lanes, points or strips dropped. | `lane_too_many`, `lane_too_long`, `lane_fragmented` |
| A path point that is bad | The path is cut at that point. | `path_point` |
| More than 2000 path points | Extra points dropped. | `path_too_long` |
| A traffic light with a bad `x` / `y`, or an entry that is not an object | Light dropped. (An unknown `state` is not an error: the light is drawn dark.) | `light` |
| More than 64 lights | Extra lights dropped. | `light_too_many` |
| A point-cloud triple with a bad value | Triple dropped. | `points_point` |
| A `points` length that is not a multiple of 3 | The extra values are ignored. | `points_length` |
| `structures` present but not a list | No structures from this message. | `structures` |
| A `structures` entry that is not an object, or has a bad `id`, an `h` outside 0.5 to 60, or a `closed` that is not a boolean | Entry dropped, the others stay. | `structure_item` |
| A `structures` entry whose `id` was already seen in the message | The first is kept, this one dropped. | `structure_duplicate` |
| A `structures` entry whose `pts` is not a list, has too few (under 2, or under 3 for a ring) or too many (over 64) vertices, or has one bad vertex | The whole entry is dropped (never a shortcut across a bad vertex), the others stay. | `structure_pts` |
| A `structures` entry with a bad `t` | The entry is kept with the default thickness 0.4 m. | `structure_field` |
| More than 64 valid structures in a message | The first 64 are kept; counted once per message. | `structure_too_many` |
| A new structure `id` when 128 structures are already alive in the viewer | The new one is refused (counted for each one refused). | `structure_too_many` |
| A structure that has fewer than 2 distinct vertices, or a ring with fewer than 3 or an area under 0.05 m2 | That structure is refused. A new id is not created; an existing one with the same id is not updated (it holds its last shape for 0.35 s and fades out if the feed keeps sending it degenerate). | `structure_degenerate` |
| An exception while the structures of a message were applied, while the lead search ran, or while a frame updated them (not expected after cleaning) | All structures are dropped, everything else carries on; the first 3 are logged with `console.warn`. | `structure_ingest`, `structure_lead`, `structure_frame` |
| A `ground` grid with a bad field, a bad size or a `ground` that is not an object | The whole grid is dropped; the previous grid stays until its 3 s run out. | `ground` |
| A `ground` grid whose `rows` is not a string of exactly `nx * ny` characters in the range 48 to 63 | The whole grid is dropped, same as above. | `ground_rows` |
| An exception while a grid was applied (not expected after cleaning) | The layer is hidden; the rest of the message is drawn; the first 3 are logged with `console.warn`. | `ground_apply` |
| An exception while the WebSocket handler applied a message (not expected after cleaning) | Caught; the socket stays open; the first 3 are logged with `console.warn`. | `ingest_exception` |
| A frame that throws | Caught; the next frame still runs; the first 3 are logged with `console.error`; the pill shows `VIEWER ERROR · see console` until a frame succeeds. | Not a kind: `world.frameErrors`, `world.lastFrameError` |
| Camera position or look-at point not finite | View reset (and OrbitControls recreated if needed). | Not a kind: `world.frameErrors` goes up |

What is dropped without being counted, on purpose: valid points beyond the 30 000 cap (and any points past the read limit of 4 x 30 000 triples), a lane strip with fewer than 2 points, a missing field, an object size of exactly 0, an unknown class name and an unknown light state. Entries past the read limit of the objects list (800), the lights list (256) or the structures list (256) are not read, but the overflow is counted once (`object_too_many`, `light_too_many`, `structure_too_many`). A list is read at most 4 times its cap, so junk cannot keep the tab busy.

How the numbers get to the pill: a message in which anything was dropped or repaired makes the pill start with `DATA ERRORS · ` for the next 1 s, in every state (see the status table). The prefix only says that something was dropped; the counters say what.

#### Reading the counters and the console warnings

All counters are in `window.__viz.world` (open the browser's developer console and type `__viz.world`):

| Field | Meaning |
|---|---|
| `badTotal` | Number of dropped or repaired items since the page loaded (one per bad value, point or object, not per message). |
| `badKinds` | An object with one number per kind (the last column above), for example `{ object_pose: 14, lane_point: 3 }`. Only kinds that happened appear. Never reset; reload the page to start again. |
| `badTimes` | Times (seconds) of the messages with drops in the last second. This drives the `DATA ERRORS · ` prefix. Not a total. |
| `frameErrors` | Frames that threw, plus the times the camera had to be reset. `lastFrameError` has the text of the latest. |
| `ingestErrors` | Messages for which applying them threw (WebSocket path). `badKinds.ingest_exception` counts the same events. |
| `badKinds.structure_*` | The structures kinds (the table above). `structure_ingest`, `structure_lead` and `structure_frame` are not bad data but a failure inside the viewer; they should stay at 0. The other `structure_` kinds are the sender's, except the viewer-side `structure_degenerate` and the second meaning of `structure_too_many` (128 alive), which come from the shapes that passed the cleaning. |
| `speedOk` | `false` while the sender's `ego.speed` is unusable (the HUD shows `--`). |

Console messages:

- `feed: dropped bad data (<kind>); further drops of this kind are only counted in __viz.world.badKinds`: a `console.warn`, once per kind per page load. Later drops of that kind add to the counters but print nothing, so a feed with one bad field in every message does not flood the console. To see which kinds happened, read `__viz.world.badKinds`, not the console.
- `feed message could not be applied`: a `console.warn` with the exception, for the first 3 exceptions only.
- `frame error (the viewer keeps running)`: a `console.error` with the exception, for the first 3 frame errors only. The camera reset does not print anything; it only adds to `frameErrors`.

A typical reading: the pill says `DATA ERRORS · LIVE · 10 Hz` and `__viz.world.badKinds` is `{ object_pose: 120 }`. Then the feed is live, and since the page loaded 120 objects were dropped because their `x` or `y` was missing, `NaN` or beyond 1000 m (the counter does not say in how many messages). Find those objects in the sender. A clean feed shows `badTotal` as 0. The bridge demo showed 0 in the one run described under "How this was checked".

What this does not do: it does not make the numbers true. A wrong but finite and in-range position is drawn as sent. A sender that sends only unusable messages shows `WAITING ...` (or `NO DATA`, if good messages came before) with the `DATA ERRORS · ` prefix, because a dropped message is not data. A drop in the lanes, path or points is visible only through the prefix and the counters, not in the picture.

### A complete valid message

This is one message, shown on several lines. On the wire send it on one line. It was fed to the viewer through the stub socket: it was accepted without warnings and drew two objects and three points (this was the viewer before the cleaning was added; every value in it is inside the limits above, by reading).

```json
{
  "t": 1734350000.2,
  "ego": { "speed": 12.4, "steer": 0.02, "length": 4.7, "width": 1.95 },
  "objects": [
    { "id": 17, "cls": "car", "x": 14.2, "y": -3.5, "yaw": 0.01,
      "l": 4.6, "w": 1.9, "h": 1.5, "vx": 11.0, "vy": 0.0 },
    { "id": 18, "cls": "pedestrian", "x": 22.0, "y": 6.5, "yaw": -1.57,
      "l": 0.6, "w": 0.6, "h": 1.7, "vx": 0.0, "vy": -1.3 }
  ],
  "lanes": [
    { "type": "solid",  "pts": [[-10, 5.4], [0, 5.4], [30, 5.5], [60, 5.8]] },
    { "type": "dashed", "pts": [[-10, 1.8], [0, 1.8], [30, 1.9], [60, 2.2]] },
    [[-10, -1.8], [0, -1.8], [30, -1.7], [60, -1.4]]
  ],
  "path": [[0, 0], [10, 0.05], [20, 0.2], [40, 0.8]],
  "lights": [ { "x": 45, "y": 4.5, "state": "red" } ],
  "points": [12.1, -3.4, 0.0, 12.3, -3.5, 0.9, 14.0, -1.8, 1.2]
}
```

The same example in the README (`README.md`, "World-state message") uses the same field names as the code; each field was compared with `app.js` and no mismatch was found. The README says `cls` accepts the 22 class names (the vehicle and people classes plus the static ones) with a few aliases, and that anything else draws as a translucent box. Both statements match `app.js`.

### What the ROS 2 bridge sends

Read from `build_world_state` in [bridge/bridge_core.py](../bridge/bridge_core.py) and its caller in [bridge/ros2_bridge.py](../bridge/ros2_bridge.py) (read, not run with real ROS): `t`; `ego` with `speed`, `steer` (always 0.0), `yaw_rate` (the estimator's yaw rate; section 7 of the LiDAR page) and `length` and `width` (from the `ego.length` and `ego.width` parameters, defaults 4.7 and 1.95; the bridge refuses values outside 0.5 to 30 m and 0.3 to 10 m at start-up); `objects`; `lanes` (**always an empty list**); `path`; `points` when available; `structures` when the layer is on (the default, `structures.enabled`), has at least one outline, and the last cloud is not older than 0.5 s (otherwise the key is left out, which means "none", not "no change"); and `ground` only when `ground.enabled` is true (default false), about every 0.5 s (`ground.rate_hz` 2.0), on the ticks where a fresh grid exists. `path` is a constant-curvature arc, 60 m long with a point every 3 m, computed from the measured speed and yaw rate. It is sent when the parameter `ego.predict_path` is true (the default); otherwise it is empty. So with the bridge the viewer shows no lane lines, and the planned-path ribbon is a prediction from the current yaw rate, not a planner output. See [LiDAR bridge](02-bridge-lidar.md) for the rest. The bridge sends 0 for an object size it does not know; the viewer reads exactly 0 as "use the class default" and does not count it. A message shaped like the bridge's produced zero bad values in `tests/sanitize.test.mjs`, and the fake-sensor demo showed 0 bad values in the one browser run (see "How this was checked"). Neither is a run with real ROS.

## Browser requirements

From the code and the vendored three.js (not tested across browsers; only one Chromium-based Edge was run):

- **ES modules and import maps.** `index.html` uses `<script type="importmap">` and `<script type="module">`. The browser must support both. The code also uses `?.`, `??`, `async`/`await`, `URLSearchParams`, `WebSocket`, `requestAnimationFrame` (through `renderer.setAnimationLoop`) and Canvas 2D (for the texture greying and the glow). Current Chrome, Edge, Firefox and Safari are expected to have all of these; the minimum versions were not looked up.
- **WebGL.** three.js r160 asks for a WebGL 2 context first and falls back to WebGL 1 (`["webgl2","webgl","experimental-webgl"]` in the vendored file). It is created at the top of `app.js`, outside the `main()` error handler. Without any WebGL the module throws, the page stays blank, and the status pill keeps the HTML default `SIM` (by code reading; a browser without WebGL was not tested).
- **HTTP origin.** Serve over `http://` (see "Why not `file://`").
- **On the Jetson.** There is nothing to install on the Jetson for the viewer; the browser can run on another machine and point to the Jetson. Whether the Jetson's own Chromium renders this smoothly was not tested (see "Performance notes").
- No cookies, no storage, and no external network requests: every script and model is local (`vendor/`, `models/`). There are no CDN URLs in `index.html` or `app.js`, and the page's request list in the headless run contained only same-server files.

## Performance notes

From the code:

- Pixel ratio is capped at 2. `antialias: true`, `powerPreference: 'high-performance'`. The renderer is sized to the window and re-sized on the `resize` event only; a change of display scaling without a resize is not handled.
- No shadows, no post-processing, and a fog that hides everything beyond 150 m.
- The frame loop uses `renderer.setAnimationLoop`, so it runs at the display refresh rate while the tab is visible (the README's "60 fps interpolation" is this, on a 60 Hz display). Frame time `dt` is clamped to 1-100 ms for the smoothing maths.
- Per message, the point cloud writes two `Float32Array` buffers (position and colour, at most 30 000 x 3 floats each, about 360 KB each and 720 KB together) and uploads them; the lane and path geometry is rebuilt and the old one disposed. Traffic-light meshes are recreated each message (the geometry and materials are shared).
- Each object has its own cloned materials and meshes; there is no instancing. Draw calls grow with the number of objects. The per-frame loop also allocates two `THREE.Color` objects per object (garbage-collector churn; not measured).
- Cleaning cost: `cleanMessage` on a worst-realistic message (30 000 points, 200 objects, 4 lanes) took about 0.8 ms median in Node on the PC; `JSON.parse` of the same text took about 8.8 ms. It builds new objects and a new `Float32Array` for the points on every message (so a little more garbage per message; not measured). Not measured in a browser or on a Jetson.
- Structures: one mesh and one line per structure (up to 128 alive), with geometry rebuilt only when a shape changes and the vertex buffer refilled only when something moved; the per-frame arithmetic uses preallocated arrays (Node timing: 5.16 ms for one message plus six frames for 64 structures of 64 vertices). The GPU side was not measured (software rendering only, and the e2e test checks that the number of GPU geometries goes back to its baseline after 300 messages with changing ids).
- The point cloud is the largest message-size item. A 30 000-point message is about 0.5 MB; at 10 Hz that is about 5 MB/s per connected browser (derived from the measurement above). Lower the bridge's `lidar.max_points` on a slow link.

Not measured: frames per second on any real GPU, on the Jetson, or on a phone. The headless runs used software rendering (about 14 frames per second at 1280 x 720), so their speed says nothing about real hardware.

## Known problems in the viewer

These are bugs, inconsistencies and limits found in the code. Items 1, 3, 4 and 5 were fixed by the input cleaning; they stay in the list, with their new state, so the numbering does not change. Function names are given instead of line numbers because line numbers drift.

1. **Fixed: one bad number could permanently break the readout.** A non-numeric `ego.speed` or object `x`/`y` made the speed readout, the dash pattern or the object `NaN` until a reload. Now bad values are dropped before they reach the state, the smoothing functions are `NaN`-safe, and a bad speed shows `--` and recovers. What remains: the cleaning checks only that numbers are finite and in range, so a wrong but plausible value is drawn as sent; `ego.speed: null` is read as "missing" (0), not as "unknown"; `yaw` and `steer` beyond 1000 are refused, not wrapped; a sender that sends only unusable messages shows `WAITING` or `NO DATA` with the `DATA ERRORS · ` prefix; a drop in the lanes, path or points is visible only through the prefix and the counters.
2. **Stale display on loss of data.** After `NO DATA` the speed number keeps its last value (checked), and lanes, path, lights and points stay on screen. On top of that, the lanes, path and lights jump forward by up to `0.3 s x speed` at the moment `NO DATA` appears (checked: 3.9 m at 13 m/s).
3. **Fixed: objects without `id` collapsed into one.** An object without a usable `id` is now dropped and counted (`object_id`); duplicate ids in one message keep the first.
4. **Fixed: unbounded resample loop.** An `Infinity` or huge coordinate hung the tab. Now coordinates beyond 1000 m are dropped before drawing, and `resample` has an output cap (4000 points per line, 60 000 per message). The tests include infinite and huge values; a very large message can still make `JSON.parse` itself slow.
5. **Fixed: a `null` message set `hasData` before it threw.** A message that is not a JSON object is now dropped before any state is touched and does not count as data.
6. **Point cloud not motion-compensated between messages** (`pointCloud` is added to `scene`, not `worldGroup`): the cloud steps at the message rate while lanes slide smoothly. Code only.
7. **`feed_example.py` uses `websockets.broadcast`** and a one-argument handler. If the Jetson's apt `python3-websockets` is version 9, as `bridge/feed_server.py` says, this script probably will not run there (see the requirements above; not checked). It also listens on 127.0.0.1 only.
8. **Dead or static code:** `world.steer` is stored and never read; `leadId` is declared and never used; the `P R N D` gear letters are fixed text.
9. **Cosmetic:** in the chase view a lead far ahead puts its gap pill on top of the speed number (checked at 70 m).
10. **README and CREDITS:** the README and [CREDITS.md](../CREDITS.md) both list `OrbitControls`, `GLTFLoader` and `BufferGeometryUtils` in `vendor/` (`GLTFLoader` imports the last one, `vendor/utils/`). No difference left.
11. **Origin mismatch with the bridge** (see "What is drawn"): the viewer centres the car on the origin, the bridge defaults to an origin under the cameras. This is a mounting-setup issue, described in [Overview](00-overview.md#coordinate-frames-and-units).
12. **Hidden-cloud state:** pressing `P` to hide the cloud and `P` again shows the old cloud until the next message (harmless, 0.1 s at 10 Hz).
13. **The feed is trusted.** There is no authentication on the WebSocket (the bridge refuses other web pages with its Origin check, but a script is not stopped), and a `ws=` URL is not validated. The cleaning protects the viewer from bad data; it is not a security measure.
14. **The `DATA ERRORS · ` prefix cannot tell a mistake from a legitimate overflow.** A feed that is correctly above a cap (more than 200 objects per message, for example) shows the prefix all the time. It is accurate, but it is not a sign of a broken sender.
15. **Only the first drop of each kind is logged.** Later drops are only in the counters (`__viz.world.badKinds`), by design, so the console does not flood.
16. **Any class can be the lead vehicle.** The gap label and the red/amber warning also fire for a wall, a bench, a tree or a bush in the path corridor. This is kept on purpose, but a roadside bush that the detector puts inside the corridor, or a mis-named wall, can show a warning. The corridor is the planned path (the bridge's constant-curvature arc) plus 1 m on each side of the object's turned box (and, for a structure, 1 m on each side of the outline itself; see item 20).
17. **The ground layer is a hint, not a map.** It is experimental, off by default in the bridge, weak far from the car (beyond about 16 m the paved/grass call was near a coin flip on the author's recordings), and cannot tell a footpath from a road. It ignores ego yaw between grids. See "Ground layer (experimental)".
18. **Two street models look odd.** The sign is stretched strongly to its 0.5 x 0.2 x 2.2 m box and the bush looks spiky. Cosmetic only.
19. **Static things can still get a speed from the bridge.** A tree, wall or any other still object can reach the viewer with a non-zero `vx` or `vy` (an apparent velocity from the bridge's tracker, older than the static classes; the tracker now publishes 0 for the LiDAR boxes it judges fixed, but a moving class or a track not yet judged fixed can still carry one). The viewer now treats an object whose smoothed speed is under 0.3 m/s (1.5 m/s for a static class) as fixed to the ground and extrapolates it with velocity 0, and otherwise extrapolates with the velocity it is given (at most 0.3 s ahead).
20. **Structures: the lead warning covers any outline near the path.** A structure whose outline comes within 1 m of the planned path is the lead when it is nearer than the object lead, and gets the label and the colours. A long wall that the path runs along within 1 m, or a corner on a bend where the bridge's constant-curvature arc cuts it, can therefore turn amber or red. This is the same rule as for objects (item 16), and it was tested on synthetic shapes only.
21. **Structures are prisms.** A wall seen from one side is a slab with a given thickness; a building's roof is flat at `h`; a tall building is drawn at the bridge's `h`, which is a lower bound (at most 6.5 m from the bridge). No windows, roofs or textures, by design. A ring that crosses itself (the viewer does not check this) may be triangulated wrongly. Nothing was drawn from a real building feed on a real display.

## Status of each viewer feature

| Feature | Status |
|---|---|
| Open in a browser from a static HTTP server | [DONE-TESTED] |
| URL parameters `ws`, `wsport`, `noise` | [DONE-TESTED] (`ws` and `wsport` URL building, and `ws=` empty; `noise` read from code only) |
| Keys `V`, `P`, `U` | [DONE-TESTED] |
| Side-by-side camera video (`?video=`, `video_on=0`, `lag=`, keys `B`, `,` and `.`) | [DONE-TESTED] on the PC (e2e S18, headless Chrome, with a picture served by the test's own static server). The replay tool's picture server has its own unit tests (12 in `test_replay_video.py`); the whole chain with a real recording and a browser has no automated test (the 20 s steadiness figures and the synchronisation measurement were made by hand). Not run on a Jetson, in another browser, over `https://` or with a real live camera. |
| Key `G` and the ground layer (experimental; the grid is drawn from synthetic grids only) | [DONE-TESTED] on the PC (e2e S16, headless Chrome, software WebGL, including real pixels). The bridge side was run only on a PC, with a replayed recording. Not on hardware. How well the paved/grass call matches reality is a bridge question and is weak (see "Ground layer (experimental)"). |
| Structures (the optional `structures` field: one prism per building or wall, calm follow with the exact ego arc, fade, lead warning; no key) | [DONE-TESTED] on the PC: 43 Node tests of the arithmetic (`tests/structures.test.mjs`), 45 assertions in e2e S19 (headless Chrome, software WebGL), and the cleaning in `sanitize.test.mjs`. The shapes that the bridge sends for them were checked only on stub ROS and on replays of two recordings (see [LiDAR bridge](02-bridge-lidar.md#8b-the-structures-layer-building-and-facade-outlines)); the viewer with those replays was not looked at by a person on a real display for this update. Not run on a Jetson, in another browser, or with a real car. |
| Trees and bushes drawn as bounded crowns (one crown, or a row of crowns on a fixed lattice for a wide box, at most 11 per row and 55 in all, no footprint plate under tree, bush or pole), the lead search by the drawn crowns, `?foliage=clean\|messy\|off` | [DONE-TESTED] on the PC: 20 Node tests (`tests/trees.test.mjs`, passed for this update) and e2e S20 (headless Chrome, software WebGL; passed in the last run). The look of the crowns on a real display was not judged by a person; never fed by a real bridge. |
| Static classes (tree, bush, pole, bench, wall, building, fence, barrier, bin, planter, sign, bollard): models and fitting | [DONE-TESTED] for creation and box fit (e2e S17). The look of the models on a display was judged only by eye on a PC; the sign and the bush look odd. Never drawn from real detections on a vehicle. |
| Mouse orbit/zoom, double-click reset, touch | [DONE-UNTESTED-ON-HARDWARE] |
| Ego car, objects and models (GLB path) | [DONE-TESTED] (headless Edge, software rendering; not on a Jetson). The eight street models were loaded by the e2e test in headless Chrome. |
| The ego go-kart (`models/gokart.glb`, true-size drawing, plate, fallback, camera presets) | [DONE-TESTED] in headless Chrome with software rendering (e2e S21 and S22, and screenshots of the sim scene in the chase, wide, top and close presets looked at). Not run on a Jetson, a GPU or in another browser. That the nose is toward +x was decided from the CAD's geometry (rear engine and live axle, tapered nose), not seen on the real kart. The kart has 233k triangles (the sedan 2k): software rendering draws it at about 6 frames/s against about 11; a real GPU was not measured. |
| Procedural shapes (bus, motorcycle, unknown, fallbacks) | [DONE-TESTED] (bus seen; the fallback path for failed `.glb` loads was not forced) |
| Lane lines, planned path, ground and fog | [DONE-TESTED] |
| Point cloud (up to 30 000 points) | [DONE-TESTED] |
| Traffic lights | [DONE-TESTED] (red and yellow seen; green not looked at in a screenshot) |
| Lead-vehicle gap label and warning colours (any class; yaw-aware gap and corridor; structures too) | [DONE-TESTED] (the yaw-aware gap with a wall across the road by the e2e test, S17; a wall sent as a structure gives the label and tint of the same wall as a box, S19, and the structure lead matches a brute-force sampling in `structures.test.mjs`) |
| Smoothing, extrapolation, class hysteresis, fade in and out | [DONE-TESTED] |
| Object filter (extrapolated target plus decaying offset, fixed objects with dead bands, id hand-off) | [DONE-TESTED] by 10 Node tests of the block cut out of `app.js` (`tests/viewer_filter.test.mjs`) and by the e2e test running with it; its effect on real recordings was measured in an offline harness that is not in the project (windows of two recordings without vehicles, an emulation of the page, nothing seen on a screen by a person). Not on hardware. |
| Status pill (`STARTING`, `WAITING`, `LIVE`, `SIM`, `NO DATA`, `RECONNECTING`) | [DONE-TESTED] (`ERROR:` not triggered) |
| Status pill `DATA ERRORS · ` prefix and `VIEWER ERROR · see console` | [DONE-TESTED] on the PC (e2e test, headless Chrome 159, software WebGL). Not on hardware, not in other browsers. |
| WebSocket client with 1 s reconnect (with a stub socket) | [DONE-TESTED] |
| WebSocket client against a real server and a real bridge | [DONE-UNTESTED-ON-HARDWARE] |
| Built-in simulator | [DONE-TESTED] |
| `feed_example.py` | [DONE-TESTED] on the PC (server side); [DONE-UNTESTED-ON-HARDWARE] with a browser and on a Jetson |
| Input validation / recovery from bad messages (`sanitize.js`: repair of `NaN` / `Infinity` text, per-field dropping, caps, counters, `DATA ERRORS` flag, the `ground` grid, the `structures` list) | [DONE-TESTED] on the PC (150 Node tests and the headless-Chrome scenarios, 391 assertions in the last run; the bridge demo seen once with 0 bad values). Not run on a Jetson, with real ROS, or in a browser other than Chrome 159 headless with software WebGL. |
| Render loop that survives an exception, camera self-heal, `NaN`-safe smoothing | [DONE-TESTED] on the PC (same e2e test). Same limits as the row above. |
| Real gear display, steering display | [NOT-DONE] (`ego.steer` is read and unused; gear is a static label) |
| Point cloud motion compensation between messages | [NOT-DONE] |
| Ego yaw-rate compensation between messages, for objects and structures (optional `ego.yaw_rate`) | [DONE-TESTED] in `tests/viewer_filter.test.mjs` (a fixed object stays on the ground with the field and slides without it), `tests/structures.test.mjs` (a fixed ring seen from a turning car stays within 1.5 cm of the ground with the field, and not without it) and `sanitize.test.mjs` (the field is cleaned); the bridge's own yaw rate follows a turn late (see "How a drawn object follows the feed"), so the benefit is partial. Lanes, path, lights and the point cloud do not use it ([NOT-DONE]). |
| Dedicated models for bus and motorcycle | [NOT-DONE] |
| `wss://` / TLS and authentication for the feed | [NOT-DONE] |
| Origin check on the feed (bridge side, `ws_check_origin`) | [DONE-TESTED] (stub tests; one by-hand check in headless Chrome that is not an automated test; see [Deployment](05-deployment.md#10-security-and-exposure)) |
| Automated tests for the viewer | [DONE-TESTED] for the input handling, the object filter and the structures (`tests/sanitize.test.mjs`, `tests/structures.test.mjs`, `tests/viewer_filter.test.mjs`, `tests/viewer_e2e.mjs`; run by hand on the PC). [NOT-DONE] for drawing quality (the models, lines and lead gap are checked by eye, not by a test), other browsers and hardware. |
| Lane lines from the ROS 2 bridge | [NOT-DONE] (the bridge always sends `lanes: []`) |

How much is left on the viewer: the viewer itself is complete for what it was designed to do. What remains is verification on real hardware (a real WebSocket from the bridge, frame rate on the Jetson or the display you will use, look of the models on that display), re-checking the input handling on that hardware and in other browsers (items 1, 3, 4 and 5 under "Known problems" are fixed on the PC; the remaining limits are listed in items 1, 13 and 14), and any features marked [NOT-DONE].

## Not verified

- Anything on a Jetson: the viewer served by the bridge, a Chromium on the Jetson, frame rate, memory.
- The viewer connected to the real bridge with real ROS 2, a real LiDAR or camera. The bridge's fake-sensor demo (no ROS) fed the page once; otherwise only the bridge code was read, and a stub socket, the e2e test's listener and the template feed stood in.
- Any browser other than headless Microsoft Edge 159 (earlier checks) and headless Chrome 159 (the new tests and the bridge-demo run), both on Windows, and any real GPU (software rendering, SwiftShader, only). Firefox, Safari, phones and tablets were not tried.
- Mouse and touch input as a user would use it (orbit, wheel, middle-button zoom, pinch, double-click). Only synthetic `V`, `P`, `G`, `B`, `U`, `,` and `.` key events were sent, plus the e2e test's mouse drag used to put `NaN` into OrbitControls.
- The look of the pedestrian, bicycle with rider and cone models (they loaded without errors; their appearance was not judged), and the fallback shapes used when a `.glb` fails.
- The `noise=0` URL parameter in a browser (only the Node run with `noise: false`).
- The ground layer and the static classes on a real vehicle: they were tested with synthetic messages in the e2e test, and the bridge side with a replayed recording on the PC. How the layer, the eight street models and the procedural shapes look at speed on a real display was not judged. The layer's cost in a browser on a Jetson is not measured (only the e2e test's 200 x 200 grid, under 250 ms, on the PC with software rendering).
- That the bridge's tree, bush, pole, bench, planter and sign names are right. The viewer draws what it is told; the evidence for the names is in [LiDAR bridge](02-bridge-lidar.md) and [Camera labels](03-camera-labels.md).
- The input handling on real data: the bridge demo was seen once (fake sensors, no ROS), and nothing was run with real ROS, a real ZED camera or a real Livox LiDAR. Whether the real bridge ever sends something the cleaning drops was not checked.
- Cleaning cost in a browser or on a Jetson (0.8 ms was measured in Node on the PC only).
- That every mutation check was re-run after the last small edits to `sanitize.js` and `app.js` (about 46 and 12 breakages were checked by hand earlier; the final code was checked by the tests that exist).
- The `ws=` URL handling for strings the browser refuses (the `ERROR:` pill is from code reading).
- Behaviour on `https://` pages and with `wss://` (general browser rule only), including an `http://` video address on an `https://` page.
- The video panel on a real live camera source, in another browser, or at the polling rate on a slow network: S18 used a static picture on the same machine; the replay tool's server has unit tests, but the replay tool, a real recording and a browser were not driven by any automated test.
- The object filter ("How a drawn object follows the feed") on a real feed from a real car: its effect was measured only in an offline harness on two recordings with no road vehicles, as an emulation of the page, not on a screen with a person looking; its constants (`FOLLOW`) were set on those windows; how it looks with real vehicles, in a real turn, or at a different message rate is unknown. The yaw-rate benefit depends on the bridge's yaw rate, which was measured to follow a turn late.
- The side-by-side video against a live camera, and its synchronisation measurement on anything but the two private recordings (the second one is too short to measure the camera clock at all). The replay's bridge clock has a 15.6 ms resolution on Windows with Python 3.12 (about 3.7 cm of position noise at 8 m/s in one simulation), not changed.
- Third-party facts: the `websockets` version history (`broadcast` and handler signature in version 9), that the vendored three.js add-ons are from r160 `examples/jsm`, and the Quaternius and Kenney licence statements. These rest on the project's own notes, not on upstream checks.
- The structures on a real display, from a real car, and with the bridge's real output: the drawing was tested with synthetic messages (the simulator, test lists), the look of the prisms (the grey, the foot shade, the strip of a wall, the label where the corridor meets a wall) was not judged by a person on a real display, and the timing (5.16 ms in Node) is the arithmetic only: the mesh work and the draw calls in a browser were not measured, on a PC or on a Jetson. Whether the structure lead warning is too eager next to a real road (a wall within 1 m of the path) is unknown.
- `tests/viewer_e2e.mjs` (391 assertions, scenarios S0 to S22) and the four port-free Node suites (150, 43, 20, 10) were run on the final code. The go-kart's look was judged from screenshots of the simulator scene in headless Chrome (software rendering), by the person who made the change, not by the kart's owner; the nose-to-+x decision rests on the CAD geometry.
- The accuracy of the owner's sensor heights and the distance between camera and car centre (rough guesses from memory); they only matter to the viewer through the origin offset described above.
