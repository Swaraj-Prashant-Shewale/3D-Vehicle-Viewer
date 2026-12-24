# Documentation index

This folder describes the surround-view visualiser: a browser 3D viewer and a ROS 2 bridge that feeds it from a Livox MID-360 LiDAR, with an optional ZED X One GS camera that only names LiDAR boxes.

**What to know before you read anything.** All the software is written. It has been run only on a Windows PC: unit tests, stand-in ROS modules, a fake-sensor demo, five test suites for the viewer (four in Node and one in headless Chrome), two real LiDAR recordings with no road vehicles replayed through the bridge by hand (the evidence for the newer detector rules, the experimental ground layer, the structures layer: building and wall outlines, the vehicle label that is earned over time and the tree crowns), and one photo through the real YOLOX models (a claim in `bridge/README.md`). Real vehicles were never used to check the detector; a real parked car can be shown as a tree-like or grey piece for up to about 1 s before it earns its label (see the honest limits in [02-bridge-lidar.md](02-bridge-lidar.md#honest-limits-of-the-vehicle-label-and-the-tree-crowns)). Small `unknown` and `structure` boxes are drawn only after they have earned it (the grey gate, [02-bridge-lidar.md](02-bridge-lidar.md#the-grey-gate)), so a real small object can appear late; no real obstacle was ever seen. Nothing has run on a Jetson, with real ROS 2, a real LiDAR, a real camera or a real vehicle. The sensor heights (about 60 cm) and the LiDAR offset (about 20 cm behind the cameras) are the owner's rough guesses from memory. This is a development display, not a safety system. Every document says where a statement depends on hardware.

## The documents

| File | What it is | Who needs it |
|---|---|---|
| [00-overview.md](00-overview.md) | What the project is and is not, the status of every component, the architecture, coordinate frames (including the origin/footprint trap), the file map, licences, glossary. | Everyone, first. |
| [01-viewer.md](01-viewer.md) | The browser viewer: how to open it, URL parameters, controls, the optional side-by-side camera video, what is drawn (including the structures prisms and their lead warning), the built-in simulator, the JSON message format, known problems. | Anyone writing their own data source or changing the viewer. |
| [02-bridge-lidar.md](02-bridge-lidar.md) | The ROS 2 bridge from point cloud to JSON: decoding, mount, ground check, ego speed, object detector, the structures layer (one outline per building or wall, section 8b), the vehicle label that is earned (the signs of one frame and the evidence over time), the tree crowns and the tracker's foliage tidy (section 9), tracker (including how LiDAR tracks are held steady), feed server (and which viewer files it serves), log lines. | Anyone running the bridge or changing its LiDAR code. |
| [03-camera-labels.md](03-camera-labels.md) | The optional camera step: YOLOX model, matching to LiDAR boxes, class vote, camera mount check, timestamps, the step-by-step to switch it on. | Anyone turning `labels.enabled` on. |
| [04-configuration.md](04-configuration.md) | Every ROS parameter with its default, every script option and URL parameter, the viewer's status text, what a bad value does, which settings to change first. | Anyone editing `bridge_params.yaml`. |
| [05-deployment.md](05-deployment.md) | A runbook from a bare Jetson to a running display: network, Livox driver, Python packages, copying the project (the UI needs `sanitize.js` too), first run, calibration, systemd and kiosk templates, security and exposure (including the Origin check and the settings `ws_check_origin`, `ws_origins`, `ws_hosts`), acceptance checklist. | Whoever deploys it. |
| [06-status-and-roadmap.md](06-status-and-roadmap.md) | Status of each component (including the vehicle gate, the object kinds and the experimental ground layer, with what was and was not validated), behaviour when a sensor stops, known limits and risks, what is left, in priority order, with effort estimates. | The project owner, and anyone planning work. |
| [07-testing.md](07-testing.md) | How to run the 569 Python test runs, the viewer's five suites (150 + 43 + 20 + 10 Node tests and 391 browser assertions in scenarios S0 to S22), the three demos and the replay tool, what each test file covers, the ports used, what testing does not cover. | Anyone changing code or wanting to see it work before the Jetson. |
| [08-troubleshooting.md](08-troubleshooting.md) | Every log line, start-up failure, downloader message and viewer status text (including `DATA ERRORS` and `VIEWER ERROR`), the page that stays on `WAITING` because the Origin check refused it, symptoms such as a real truck drawn as `unknown` or `structure`, a vehicle drawn as a tree-like piece for its first second, missing tree crowns, buildings that show as boxes or as ghost walls, and a ground layer that does not show, and the list of viewer counter kinds, with what it means and what to do. | Anyone looking at a symptom. |

## Reading orders

**I want to deploy it**

1. [Overview](00-overview.md): the "In brief", the status table and "The origin/footprint trap". Ten minutes. It tells you what has not been proven.
2. [Deployment](05-deployment.md): steps 0 to 6, in order. Step 3 ends with a smoke test that needs no hardware.
3. [Configuration](04-configuration.md): "Which settings to change first" and the table for any setting you touch.
4. [LiDAR bridge](02-bridge-lidar.md): section 3 (the mount), section 6 (the ground check) and section 18 (first run).
5. [Deployment](05-deployment.md): the acceptance checklist (step 13), then steps 8 to 10 (boot service, display, security).
6. [Camera labels](03-camera-labels.md): only after the LiDAR-only set-up works.
7. Keep [Troubleshooting](08-troubleshooting.md) open while you do it.

**I want to understand the code**

1. [Overview](00-overview.md): architecture and the file map.
2. [LiDAR bridge](02-bridge-lidar.md), then [Camera labels](03-camera-labels.md). The main files are [ros2_bridge.py](../bridge/ros2_bridge.py), [bridge_core.py](../bridge/bridge_core.py), [lidar_objects.py](../bridge/lidar_objects.py), [camera_fusion.py](../bridge/camera_fusion.py) and [feed_server.py](../bridge/feed_server.py).
3. [Viewer](01-viewer.md) for [app.js](../app.js), [sanitize.js](../sanitize.js) and the message format.
4. [Testing](07-testing.md) for how the code is exercised, and [Status and roadmap](06-status-and-roadmap.md) for what is missing.

**Something is broken**

1. [Troubleshooting](08-troubleshooting.md): start with the viewer status text, then the bridge terminal (the first two lines, then the "in the last 5 s" line).
2. [Deployment](05-deployment.md): the "Quick fault table".
3. [LiDAR bridge](02-bridge-lidar.md) section 14 and [Camera labels](03-camera-labels.md) for the log lines in context; [Configuration](04-configuration.md) for what a bad value does.
4. If you suspect the code, run the tests and the demo ([Testing](07-testing.md)) to see whether the fault is in the code or in the set-up.

## Conventions used in these documents

- The status labels [DONE-TESTED], [DONE-UNTESTED-ON-HARDWARE] and [NOT-DONE] are defined once, in [Overview: status at a glance](00-overview.md#status-at-a-glance).
- "Not verified" sections list what could not be checked. Read them before you rely on a number.
- Where two documents describe the same thing, one holds the full description and the other points to it. If you find a difference between documents, the code is the truth, and a report would be welcome.

## Files outside this folder

- [../DOCUMENTATION.md](../DOCUMENTATION.md): the entry page for the whole documentation (what exists, how much is proven, what is left), with links into this folder.
- [../README.md](../README.md): the project README (written for the viewer first, with a short section on the bridge and a list of the bridge files).
- [../bridge/README.md](../bridge/README.md): the bridge README. It holds the author's own test figures, which this documentation did not repeat unless it says so.
- [../CREDITS.md](../CREDITS.md): third-party code, assets and references, and the disclaimer that the project is not affiliated with any automaker.
