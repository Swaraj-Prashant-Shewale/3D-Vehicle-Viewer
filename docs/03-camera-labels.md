# Camera labelling of LiDAR boxes

## In brief

- The camera step is optional and off by default (`labels.enabled: false`). With it off, every class comes from the LiDAR box shape alone.
- The camera does not find objects and does not measure anything. A 2D detector (YOLOX through onnxruntime) reads one camera image. The bridge matches its rectangles to the LiDAR boxes and uses only the detector's class (car, person, bicycle and so on). Boxes, positions, sizes and speeds always stay the LiDAR's.
- Only nine COCO classes are named: person (shown as pedestrian), bicycle, motorcycle, car, bus, truck, and three pieces of street furniture: bench (shown as bench), potted plant (shown as planter) and stop sign (shown as sign). The furniture labels are weak: they only name a LiDAR box that has no kind of its own. One camera looking one way: objects behind or beside the car keep their LiDAR class.
- Nothing in the camera path has ever run on a Jetson, with real ROS 2, with a real ZED X One, or with a GPU build of onnxruntime. What was run: unit tests, a simulated drive with a stand-in detector, the fake-sensor demo, and (per the README) the real YOLOX weights on one photo on a PC.
- The camera mount (`labels.mount`) is a guess until measured. The 60 cm height and the 20 cm LiDAR offset are rough numbers from the owner's memory. The bridge prints a mount-check suggestion for yaw and pitch, but it is a hint, not a calibration, and it was only seen in simulation.
- The default `labels.unconfirmed: keep` never hides or greys a LiDAR box. The `unknown` and `drop` policies change what is shown and have never been tried on real traffic. They skip LiDAR boxes that already carry a static kind (`tree`, `bush`, `pole`, `structure`, `bench`, `planter`, `sign`), because a COCO detector cannot name those and not seeing them proves nothing.
- A bad value in a `labels.*` setting other than `labels.enabled` turns the labels off instead of stopping the bridge, with one error line that names the setting (`camera labels are off: labels.max_fps: 'fast' is not valid; use a number from 0.1 to 1000`). `labels.enabled` itself must be `true` or `false`; anything else stops the bridge at start like any other setting (exit code 2). Stub-tested only.
- Related: [Configuration](04-configuration.md) for every parameter, [Deployment](05-deployment.md) for the install steps, [Testing](07-testing.md), [Troubleshooting](08-troubleshooting.md) for log lines and `fetch_detector.py` messages, [LiDAR bridge](02-bridge-lidar.md) for the tracker and the ground check.

## Contents

- [Status labels and summary](#status-labels-and-summary)
- [Why the camera is only used for labels](#why-the-camera-is-only-used-for-labels)
- [The pipeline](#the-pipeline)
- [Models](#models)
- [onnxruntime on the Jetson](#onnxruntime-on-the-jetson)
- [The ZED camera side](#the-zed-camera-side)
- [The camera mount](#the-camera-mount)
- [Intrinsics](#intrinsics)
- [Timestamps and latency](#timestamps-and-latency)
- [What happens when something is missing or wrong](#what-happens-when-something-is-missing-or-wrong)
- [Settings](#settings)
- [The unconfirmed policy and miss_limit](#the-unconfirmed-policy-and-miss_limit)
- [Depth and size limits (summary)](#depth-and-size-limits-summary)
- [Timing and performance](#timing-and-performance)
- [Log lines to expect](#log-lines-to-expect)
- [Limits](#limits)
- [Step by step: turn the camera labels on](#step-by-step-turn-the-camera-labels-on)
- [Running the tests and the demo](#running-the-tests-and-the-demo)
- [Bugs found](#bugs-found)
- [Not verified](#not-verified)

## Status labels and summary

The three labels are defined once in [Overview: status at a glance](00-overview.md#status-at-a-glance). Here, [DONE-TESTED] means pure arithmetic, parsing or thread logic that a test or the demo settles. [DONE-UNTESTED-ON-HARDWARE] means it has only run in simulation or against stub ROS modules (or depends on thresholds never tried on a real camera), so nobody has seen it work on a Jetson, with real ROS, a real ZED or a GPU build of onnxruntime. [NOT-DONE] means it does not exist.

The tests use a stand-in for ROS (`../bridge/tests/ros_stubs.py`) and, for the detector, either a fake detector or synthetic tensors.

| Feature | Evidence |
|---|---|
| Image decoding (bgr8, rgb8, bgra8, rgba8, mono8, row padding) [DONE-TESTED] | unit tests in `test_camera_detector.py` |
| YOLOX pre-processing, output decoding and NMS on synthetic tensors [DONE-TESTED] | unit tests |
| YOLOX inference with the real weights through onnxruntime [DONE-UNTESTED-ON-HARDWARE] | the README says it was checked by eye on one photo on a PC. Not repeated in this check, and no accuracy was measured |
| Model download and SHA-256 check (`fetch_detector.py`) [DONE-UNTESTED-ON-HARDWARE] | No automated test. The three models were downloaded during development and matched the pinned hashes (the pin was taken from the same GitHub release page, so it guards against corruption and later changes, not against a bad file at pin time). The download was not repeated for this documentation. The mismatch, oversize and "already here" paths were run against local files |
| Background detector thread (latest frame wins, errors do not kill it) [DONE-TESTED] | unit tests |
| Projection of the 8 box corners into the image [DONE-TESTED] | unit tests |
| IoU matching, rider merging, shared detections, "clearly visible but undetected" [DONE-UNTESTED-ON-HARDWARE] | unit tests on synthetic scenes pass; the thresholds were never tried on a real camera |
| Class vote on the track and the `keep` / `unknown` / `drop` policy [DONE-UNTESTED-ON-HARDWARE] | unit tests and a simulated drive in `test_node.py` pass; real detector scores and real traffic were never seen |
| Mount check (suggested yaw and pitch) [DONE-UNTESTED-ON-HARDWARE] | unit tests and the demo with `--yaw-error 3` (right sign, only part of the error); never run on a real camera |
| Image and camera_info subscriptions through real ROS 2 [DONE-UNTESTED-ON-HARDWARE] | only stub ROS modules were used |
| Timestamp handling against the real ROS clock and a real ZED stamp [DONE-UNTESTED-ON-HARDWARE] | |
| onnxruntime CPU provider on the Jetson [DONE-UNTESTED-ON-HARDWARE] | |
| onnxruntime CUDA provider on the Jetson [DONE-UNTESTED-ON-HARDWARE] | |
| onnxruntime TensorRT provider on the Jetson [DONE-UNTESTED-ON-HARDWARE] | |
| Safe behaviour with no camera, no model, no onnxruntime, bad settings [DONE-TESTED] | unit tests, plus the cases run by hand listed under "What happens when something is missing or wrong" |
| Labels for objects behind or beside the car (one camera, one direction) [NOT-DONE] | |
| A second camera or a stereo pair for labels [NOT-DONE] | the bridge reads one image topic |
| Camera used for box size, position, depth or speed [NOT-DONE] | |
| Camera names for bench, planter (COCO potted plant) and sign (COCO stop sign) [DONE-UNTESTED-ON-HARDWARE] | unit tests in `test_camera.py` (`MergeClass.test_rules`, `Fusion.test_bench_is_named_by_the_camera`, `TrackerWithCamera.test_a_camera_planter_does_not_rename_a_tree`); never tried with a real detector or a real bench, planter or sign |
| Unconfirmed policy skips static LiDAR kinds [DONE-UNTESTED-ON-HARDWARE] | `test_named_kinds_are_not_erased_by_the_unconfirmed_policy` (a fake tracker, no real camera) |
| Classes the detector does not have (cone, animal, trailer, pushchair, tree, pole, wall) [NOT-DONE] | COCO classes only |
| Automatic application of the mount correction [NOT-DONE] | the bridge only prints a suggestion; you edit the file and restart |
| Roll estimate for the camera mount [NOT-DONE] | only yaw and pitch are suggested |
| Parameters for most fusion thresholds [NOT-DONE] | only `labels.min_score`, `labels.iou_min` and `labels.max_depth` reach the fusion code; the rest are constants in `camera_fusion.py` and `bridge_core.py` |

## Why the camera is only used for labels

The project is written for one ZED X One GS, which is a mono camera (see `../bridge/bridge_params.yaml` and the README). The owner's statement, not visible in the code: two ZED X GS cameras exist, but only one image of the stereo pair reaches ROS, as a mono image. A single mono image has no depth. The Livox MID-360 gives positions, sizes and speeds, so the boxes come from the LiDAR. What the LiDAR cannot do is tell what a shape is: a hedge and a van can look alike, and a cyclist seen side-on can look like a car. The camera is used for that and nothing else.

Checked in the code: `camera_fusion.py` and `Tracker.apply_camera` in `../bridge/bridge_core.py` only change the class and, with the `unknown` or `drop` policy, whether a box is shown.

The ZED X One ROS wrapper does not provide depth, odometry or object detection for a mono camera. The wrapper's README is said to state that object detection and body tracking "is incompatible with the ZED X One". That is from the upstream page as read during drafting. It is not re-checked here and the wrapper was never run.

## The pipeline

```
ZED rect image  --(at most labels.max_fps)-->  worker thread: decode -> YOLOX (onnxruntime) -> 2D boxes (COCO class, score)
LiDAR tracks    --(moved back to the picture's time)-->  8 corners -> projected into the image -> one 2D rectangle each
rectangle vs detection: IoU match, one to one, best first
   --> class vote on the LiDAR track  --> class shown in the UI
```

What happens, in order, in `../bridge/ros2_bridge.py`:

1. `on_image` runs for every picture that arrives. It counts it. If less than `1 / labels.max_fps` seconds have passed since the last picture it accepted, or if the model has not finished loading (or failed to load), it ignores the picture. Otherwise it gives the picture and its estimated capture time to the worker thread. The worker keeps only the newest waiting picture. A picture still waiting when a newer one arrives is dropped and counted as "frames skipped while busy".
2. The worker thread (`camera-detector`) decodes the picture to BGR, runs the detector, and stores one result. Decoding and detection happen in that thread, never in a ROS callback.
3. A 20 Hz timer (`camera_poll`, every 0.05 s) takes the result. It needs camera intrinsics (see [Intrinsics](#intrinsics)). It asks the tracker for the LiDAR tracks as they were at the picture's time, calls the fusion, and gives the matches to the tracker.
4. The tracker keeps a vote per track. The class shown is the LiDAR class merged with the camera's winning class (rules below).
5. Every 5 s the status line prints the camera statistics (see [Log lines to expect](#log-lines-to-expect)).

Which tracks are judged: only LiDAR-sourced tracks (`noisy` tracks) that have been seen at least twice (`min_hits=2`). Tracks from the optional stereo-ZED object path (`zed.objects_enabled`) are never camera-labelled (test `test_zed_tracks_are_not_camera_labelled`).

### How a detection and a LiDAR box are matched

From `camera_fusion.py`. All numbers are the defaults in `FusionCfg` unless noted.

- Detections with a score below `labels.min_score` (0.30) are ignored. The same value is also used inside the detector as its score cut-off.
- A rider on a bicycle or motorcycle gives the detector two rectangles but the LiDAR one object. A person rectangle is merged into a bike rectangle when the bike scores at least 0.5, at least 40% of the person's rectangle lies inside the bike's, the person's centre is within the bike's width, the person's head is above the bike's middle, and the feet are not more than a quarter of the bike's height below the bike. The merged rectangle is the union, keeps the bike's class and takes the lower of the two scores.
- Each LiDAR box is projected: the 8 corners go through the camera model and the rectangle around them is the box's image. A box is only used if its centre depth (metres along the optical axis) is at most `labels.max_depth` (60 m), it is in front of the camera, and at least part of it is in the image. Only boxes with at least 60% of their rectangle inside the picture are matched.
- A pair is a candidate when IoU is at least `labels.iou_min` (0.25) if the LiDAR class and the camera class are the same kind of thing, or at least 0.40 (fixed) if they are not. Kinds are: vehicle (car, suv, van, truck, bus), two-wheeler (motorcycle, bicycle), pedestrian, cone, nature (tree, bush, pole), structure, furniture (bench, planter, sign), unknown (`_FAMILY` in `bridge_core.py`). "Unknown" is compatible with everything, and structure and furniture are compatible with each other. Nature is compatible only with itself and unknown, so a camera bench or planter on a LiDAR tree needs the stricter 0.40. A detector class the bridge cannot name (see below) is also treated as compatible, so it uses `labels.iou_min`.
- A person detection is never matched to a LiDAR box longer or wider than 2.0 m.
- Candidates are taken best IoU first, one box to one detection.
- A second LiDAR piece of the same car (a box split in two) may share a detection if: it is at least 1.3 m long or wide, its height is 0.5 to 1.3 times the first piece's, at least 80% of it lies inside the detection, its depth is within max(3 m, 25%) of the first piece's, and the kinds are compatible. A shared match counts 0.7 of the weight.
- A detector class that the bridge cannot name (for example "dog" or "chair") still counts as a match: it proves something is there and stops the box being demoted, but it gives no class. Nine COCO classes are named (`COCO_TO_UI` in `camera_fusion.py`): person becomes pedestrian; bicycle, motorcycle, car, bus and truck keep their names; bench becomes bench, potted plant becomes planter and stop sign becomes sign.
- The weight of a match is the detector score times a range factor: 1.0 up to 30 m depth, falling linearly to 0.5 at `labels.max_depth`.

### How the class is decided

The class merge is `merge_class` in `../bridge/bridge_core.py`. The vote is in `Tracker.apply_camera`.

- The camera decides the kind of thing (vehicle, person, two-wheeler). When it names a different kind from the LiDAR, the camera wins. Within a kind the LiDAR's size-based subtype stays (a LiDAR `suv` or `truck` is not changed to `car`), because a COCO detector often confuses car, truck and bus. Exception: bicycle versus motorcycle is the camera's call. A LiDAR `unknown` box takes the camera class as it is. (Unit test `MergeClass.test_rules`.)
- The three furniture labels (bench, planter, sign) are weak evidence: a COCO detector's "potted plant" is also what foliage can look like. They name a LiDAR box only when its LiDAR class is `unknown` or `structure` (or already has that name). They never overrule a vehicle, a person, a two-wheeler, a cone, or a LiDAR `tree`, `bush` or `pole`: the LiDAR class stays, whatever the votes say. The reverse is the normal rule: a camera vehicle or person verdict still wins over a LiDAR `structure`, `tree`, `bush` or `pole`. (`MergeClass.test_rules`; `test_a_camera_planter_does_not_rename_a_tree`.)
- Each track keeps votes per camera class. At every picture where the track has a match with a named class, the old votes are multiplied by 0.85 and the match weight is added to its class. A label is shown when the winning class has at least 0.9 summed weight (`cam_min_mass`, constant). So one detection with a weight of 0.9 or more is enough, otherwise two or three matches are needed. A single detection at the minimum score 0.30 is never enough. Detector scores on real footage are not known, so how many pictures a real label needs is not measured.
- A match to a class the bridge cannot name changes no votes. It only resets the "missed" count (see [the unconfirmed policy](#the-unconfirmed-policy-and-miss_limit)).
- When a LiDAR box is in clear view and gets no detection, its votes are multiplied by 0.93 per picture. Votes under 0.02 are removed. So a label fades after a few missed pictures if it was only just reached, and after more if it was strong.
- A label that has had no named match for 120 s (`cam_ttl`, constant) is dropped.
- A new LiDAR track starts with no votes. If the LiDAR loses an object for more than 0.64 s (0.8 times the tracker timeout of 0.8 s, for LiDAR tracks; 1.2 s for a box judged fixed to the ground), the track is deleted, and a new track starts without a label.

## Models

| Model | `fetch_detector.py --model` | File | Size (bytes, from the script) | Input | Output | COCO val mAP (YOLOX README, not checked here) |
|---|---|---|---|---|---|---|
| YOLOX-Nano | `nano` | `yolox_nano.onnx` | 3,659,407 | 416 x 416 | [1, 3549, 85] | 25.8 |
| YOLOX-Tiny (default) | `tiny` | `yolox_tiny.onnx` | 20,219,662 | 416 x 416 | [1, 3549, 85] | 32.8 |
| YOLOX-S | `s` | `yolox_s.onnx` | 35,858,002 | 640 x 640 | [1, 8400, 85] | 40.5 |

The input and output shapes, opset 11, input name `images` and output name `output` were recorded during drafting by reading the ONNX graph with the `onnx` Python package (no model was run). That was not repeated in this check, because the project holds no model files. The anchor counts follow from the strides: 52x52 + 26x26 + 13x13 = 3549 for 416, and 80x80 + 40x40 + 20x20 = 8400 for 640 (computed here).

What the code requires (`YoloxOnnx` in `../bridge/camera_detector.py`): input `[1, 3, S, S]` with S a fixed integer, output `[1, N, 85]`. Anything else is refused at load with "not a YOLOX raw-output model". S is read from the file, so any file of this layout can be used. `N` must equal the number of anchors for strides 8, 16, 32 at that size. That second check is made on the first real picture, not at load: a model with a wrong `N` passes the load and the warm-up, and then every picture fails with `camera detector: ValueError: model output has N anchors, expected M ...` (logged at most every 5 s).

Licence. The YOLOX code is Apache-2.0 (from its GitHub page, not re-checked here). `../CREDITS.md` says the weights carry no separate licence in the project and were trained on COCO (annotations CC BY 4.0). No licence for the weights themselves was read. Check this yourself if you will distribute the weights.

The model contract the code assumes, from `camera_detector.py`: BGR, 0 to 255, no normalisation, image letterboxed to a square with grey padding 114 at the top-left; raw head output that the code decodes itself (grid and stride, `exp` for width and height, score = objectness times class probability). The detector's score cut-off is `labels.min_score`. NMS (threshold 0.45) is done per object group: car, bus and truck are one group, bicycle and motorcycle are one group, person is separate (so a rider and the bike both survive). At most 100 detections per picture. Boxes are clipped to the picture and boxes under 2 px wide or high are dropped.

### Getting a model: fetch_detector.py

```
python3 bridge/fetch_detector.py                 # yolox_tiny
python3 bridge/fetch_detector.py --model s       # yolox_s
python3 bridge/fetch_detector.py --model nano    # yolox_nano
python3 bridge/fetch_detector.py --dest /some/folder
```

The options are exactly `--model {nano,s,tiny}` (default `tiny`) and `--dest` (checked with `--help`). What it does (read from the code; the paths below were run against local files):

- The files come from the YOLOX GitHub release `0.1.1rc0`: `https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_<name>.onnx`. The URL is fixed in the script (`BASE`).
- It needs internet access on the machine that runs it. It uses only the Python standard library. Each network read times out after 60 s.
- It writes to `bridge/detector_models/` (created if missing) unless you pass `--dest`.
- If the target file is already there and its SHA-256 matches the pinned value, it prints `<path> is already here and matches the pinned hash` and downloads nothing.
- Otherwise it prints `downloading <url> (<size> MB) ...`, downloads to a temporary `.part` file in the same folder, aborts if the file grows beyond the pinned size by 1%, checks the SHA-256, and only then renames it into place and prints `saved <path> (SHA-256 verified)`.
- Any failure (hash mismatch, too large, network error) deletes the temporary file, prints `failed: ...` to stderr and exits with code 1. No bad model is left behind. Checked by running `fetch()` against local `file://` URLs: a wrong hash and an oversize file both left the target folder empty, and a correct file was saved and then reported as already here.
- The pinned hashes, sizes and URL are in the script (`MODELS`). A drafting pass ran the script for all three models on 2026-12-16 and all three downloads matched. That shows the files at that URL had not changed since the hashes were recorded. It does not show that the hashes were taken from a trustworthy file in the first place (the pin was taken from the same release page).
- The finished file gets mode 0644 so that another user (the bridge may run as someone else) can read it. On Windows this has no effect.

Where the bridge looks: `labels.model`. If you do not set it, the bridge uses `bridge/detector_models/yolox_tiny.onnx` (path built from the location of `ros2_bridge.py`). To use another model, set `labels.model` to the full path of the file, for example `labels.model: /home/<user>/av/bridge/detector_models/yolox_s.onnx`. Fetching `s` or `nano` does not change the default; you must set `labels.model`.

Which model to pick. Nano is the lightest and least accurate, Tiny is the default, S sees farther. The script's help text and the README say S "needs the GPU on a Jetson". That is a claim in the project and has no Jetson measurement behind it. The README's own crude one-photo test: Tiny found a car at 15 m (score about 0.6), barely at 22 m, not at 31 m; S found it at 31 m. Treat that as one data point, good to about 30%, and not as a spec.

## onnxruntime on the Jetson

The bridge imports `onnxruntime` inside the detector thread. If the package is not installed, the labels switch off with a clear log line and the rest of the bridge runs (checked, see [What happens when something is missing or wrong](#what-happens-when-something-is-missing-or-wrong)). Nobody has installed or run any of these options on a Jetson. The commands below come from `../bridge/README.md`. The package-index statements in the table come from a web lookup during drafting (2026-12-16). They were not repeated in this check, which had no network access, and an index can change.

| Option | Command (from the README) | Status | Notes |
|---|---|---|---|
| CPU wheel | `pip install "numpy<2" onnxruntime` | [DONE-UNTESTED-ON-HARDWARE] | Drafting lookup: on PyPI, `onnxruntime` 1.23.2 had a `cp310 ... manylinux_2_27_aarch64` wheel, and newer versions had none for Python 3.10 (cp311 and newer only). So with Python 3.10 pip should pick 1.23.2 or older. This agrees with the README. pip was not run on an aarch64 machine. |
| GPU wheel (CUDA) | `pip install "numpy<2" onnxruntime-gpu==1.24.0 --extra-index-url https://pypi.jetson-ai-lab.io/jp6/cu126/+simple` | [DONE-UNTESTED-ON-HARDWARE] | Drafting lookup: that third-party index listed `onnxruntime_gpu-1.24.0-cp310-cp310-linux_aarch64.whl` and a 1.23.0 one. Whether the wheel finds the GPU on your JetPack is not verified by anyone (the README mentions reports of it finding none on some JetPack versions). `cu126` in the path means it was built for CUDA 12.6; whether that fits your JetPack 6 release is not verified, check yours. |
| TensorRT | `labels.provider: tensorrt` (needs an onnxruntime build that has the TensorRT provider) | [DONE-UNTESTED-ON-HARDWARE] | The code asks for the TensorRT provider with FP16 on (`trt_fp16_enable`) and an engine cache. Whether the Jetson wheel contains the TensorRT provider is not verified. If onnxruntime does not list it, the code falls back without an error to CUDA, then CPU. The effect of FP16 on this model's accuracy has not been checked. |

After installing, check what onnxruntime offers:

```
python3 -c "import onnxruntime as o; print(o.__version__, o.get_available_providers())"
```

On the Windows dev PC this printed `1.23.2 ['AzureExecutionProvider', 'CPUExecutionProvider']`, so only CPU there. There is no CUDA machine, so the CUDA and TensorRT code paths were exercised only with provider lists given to `pick_providers` (unit test `test_providers` and a manual check), never with a real session.

Other advice from the README, not tested here:

- Use a venv that can see the system packages, because `rclpy` comes from the ROS install. The README's example is `python3 -m venv --system-site-packages ~/ortenv`; [Deployment step 3](05-deployment.md#3-python-dependencies-on-the-jetson) creates the same kind of venv at `/opt/av_viz/venv`, which is the one to use. Run the bridge with that venv's `python3`.
- Do not `pip install opencv-python`. The bridge uses OpenCV (`cv2`) if it can import it, only for resizing. Without it a numpy resize is used (slower). A unit test on a random 96 x 60 picture shows the two differ by less than 2 grey levels on average.
- Install only one of `onnxruntime` and `onnxruntime-gpu` in an environment (general pip behaviour, not checked here).

How `labels.provider` is applied (`pick_providers`, checked with fake provider lists; the value is lower-cased first):

| `labels.provider` | Providers asked for, in order |
|---|---|
| `auto` (default) | CUDA if onnxruntime lists it, then CPU |
| `cpu` | CPU |
| `cuda` | CUDA if listed, then CPU |
| `tensorrt` | TensorRT if listed (FP16, engine cache), then CUDA if listed, then CPU |

Any other value is a configuration error, but one that only turns the labels off (the rest of the bridge runs): the log line is `camera labels are off: labels.provider must be one of ('auto', 'cpu', 'cuda', 'tensorrt'), got '<value>'`. `auto` never picks TensorRT, because building the engine takes minutes. With `tensorrt` the cache folder is `labels.trt_cache`, or `trt_cache` next to the model file. The bridge creates that folder (checked: with `labels.provider: TensorRT` and a model in a temporary folder, `trt_cache` appeared next to it). The log line `camera detector ready: onnxruntime providers [...]` tells you what is really in use. If it shows only `CPUExecutionProvider`, the GPU is not used.

The model is loaded in the worker thread, so the bridge starts at once. Until it is ready, pictures are ignored and the 5-second status line says `camera detector: still loading the model (...)`. One warm-up run on a blank picture happens before the first real picture, so a TensorRT engine is built there and not on the first frame.

## The ZED camera side

Everything in this section is from the upstream wrapper's documentation and source as read on GitHub during drafting. It is not re-checked in this pass and the wrapper was never run. Versions differ, so check each item on your install.

Launch (from the wrapper's README and launch file):

```
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zedxonegs
```

`zedxonegs` is one of the valid `camera_model` values. For this model the launch file loads a separate component, `stereolabs::ZedCameraOne`, with the node name `zed_node` and camera name `zed`, so the node's topic root is `/zed/zed_node/` by default. The camera config files are `zed_wrapper/config/common_mono.yaml` and `zedxonegs.yaml`. The README says this launch line is for v5.x of the wrapper.

Topic names the bridge reads (defaults of `labels.image_topic` and `labels.info_topic`):

| Topic | Source of the claim |
|---|---|
| `/zed/zed_node/rgb/color/rect/image` | The wrapper's source for the mono node builds `rgb/` + `color/` + `rect/` + `image` (`zed_camera_one_component_video.cpp`). The stereo documentation page uses the same pattern. From upstream, not run. |
| `/zed/zed_node/rgb/color/rect/camera_info` | The camera_info is published next to the image (`image_transport::getCameraInfoTopic`), per the same source. From upstream, not run. |

Check on the Jetson with `ros2 topic list | grep rect` once the ZED node runs. A ZED topic is said to carry data only while something subscribes to it (the wrapper's config comments, not observed), so list the topics while the bridge is running with labels on.

Other facts from the upstream files:

- The default grab resolution for the GS is `HD1200` (1920 x 1200) at 30 fps, and `pub_resolution: CUSTOM` with `pub_downscale_factor: 2.0`, so the published picture is 960 x 600 by default. The bridge does not need a particular size; it uses the size in `camera_info` and the size of the picture (see [Intrinsics](#intrinsics)).
- The default output is BGRA 32-bit (`video.enable_24bit_output: false`). The bridge accepts `bgr8`, `rgb8`, `bgra8`, `rgba8`, `mono8`. Anything else (for example `16UC1`) is rejected: the picture counts as a detector error and the log shows `camera detector: ValueError: unsupported image encoding ...` at most once every 5 s.
- The wrapper's documentation says all topics use by default QoS reliable, keep-last 10, volatile. The bridge subscribes with best effort, keep-last 3, volatile (`ros2_bridge.py`), which is compatible with that. It is also fine if the wrapper is changed to best effort.
- The documentation says the image and its camera_info carry the same `header.stamp`, and that the stamp is the capture time unless `debug.use_pub_timestamps` is true (then it is the publish time). Do not set that option if you want labels to follow moving objects well.
- For rectified images the documentation says the parameters are reported as `plumb_bob` with zero coefficients. That page is about the stereo node. The same statement was not found for the mono node. The bridge assumes a pinhole camera with no distortion and warns if `camera_info.d` has a non-zero value (see [Intrinsics](#intrinsics)). A fisheye lens variant of the ZED X One reports `equidistant` according to the documentation. Which lens the owner's GS cameras have is not known.
- The field of view depends on the lens. Stereolabs web pages list about 110 degrees horizontal for the 2.2 mm wide lens of the GS model (about 105 degrees for rectified output at 1920 x 1200). That came from a web search, not from the camera. The bridge logs the real value from `camera_info`.

## The camera mount

`labels.mount` is the pose of the camera in the ego frame:

```
labels.mount: [x, y, z, roll, pitch, yaw]     # metres, then DEGREES; write every number as a decimal
```

Frame and sign conventions (from `bridge_core.py` and `camera_geometry.py`; the signs were checked here by rotating unit vectors with `rot_rpy`, and by the unit tests named below):

- The ego frame: x forward, y left, z up, in metres, with the origin on the ground. The default origin is the point on the ground directly below the cameras, so the LiDAR is at x = -0.20 in `lidar.mount`.
- `labels.mount` is the pose of the camera's body frame in the ego frame. The body frame is the ROS one: x forward out of the lens, y left, z up. It is not the optical frame. The code converts internally to the optical frame (z forward, x right, y down).
- `x`: how far ahead of the ego origin the camera is (positive forward). `y`: positive to the left. `z`: height of the camera above the ground.
- `roll`: rotation about x. Positive roll lifts the camera's left side (checked with `rot_rpy`; not covered by a camera test).
- `pitch`: rotation about y. Positive pitch tilts the camera nose down (test `test_pitch_down_moves_horizon_up`).
- `yaw`: rotation about z. Positive yaw turns the camera to the left; objects then appear further right in the image (test `test_yaw_left_moves_things_right`).
- The default is `[0.0, 0.0, 0.60, 0.0, 0.0, 0.0]`: at the origin, 0.60 m up, looking straight ahead. The owner said the 60 cm height and the 20 cm LiDAR offset are rough guesses from memory. Measure them. A wrong height changes the picture of every box (and, as a consequence of how the check works, also shows up as a pitch correction).
- The mount is read once at start. To change it, edit `bridge_params.yaml` and restart the bridge.
- A LiDAR mount that is wrong makes the camera mount check wrong too. Fix `lidar.mount` first with the 15-second "ground check" log line (see [LiDAR bridge](02-bridge-lidar.md) and [Deployment](05-deployment.md)).

The mount check. While labels are on, the bridge compares where each matched detection's bottom edge sits with where the projected box's bottom edge is, and turns the difference into a yaw and a pitch angle (`MountCheck` in `camera_fusion.py`):

- It uses only matches where the whole box is inside the picture (at least 95% visible), the detection does not touch the top or bottom edge, the match IoU is at least 0.3, and the box is at most 6 m long and wide.
- Boxes the matcher missed by a few degrees can still be paired by foot position, for this check only (no label is given from those). That pairing needs a detection of a nameable class with a score of at least 0.5, a box whole in the picture and no farther than 40 m, and a distance between the two foot points of at most 1.5 box heights.
- Each object counts once: the answer is the median over objects of each object's own median (up to 30 samples per object, 40 objects kept).
- It needs at least 4 different objects with at least 5 samples each. These limits are constants in the code, not parameters.
- It logs only if the yaw or pitch correction is more than 1 degree, and at most once per 60 s. The log line (a warning):

```
camera mount check: detections sit +1.9 deg (yaw) / -0.2 deg (pitch) away from where the LiDAR boxes project. If the LiDAR mount is right, try labels.mount pitch=-0.2, yaw=1.9
```

That line is from the demo run with `--yaw-error 3` made for this check. It appeared after the third 5-second status report, about 15 s after the start. The first two numbers are the corrections to add. The numbers after "try" are the new absolute values for pitch and yaw (the current value plus the correction). Put them into `labels.mount` (keep x, y, z and roll), restart, and repeat until the line stops appearing. The line stays quiet when the estimate is within 1 degree; that does not prove the mount is right, so also check by eye that labels sit on the right boxes.

Accuracy of the check. The check has the right sign but usually shows only part of the error. In the demo the camera was 3 degrees off, and the first line said 1.6 degrees of yaw in one run and 1.9 in another. The demo's own notes list other single runs (3 degrees gave 1.6 then 1.9; 5 degrees gave 1.4 then 3.2; -3 gave -2.3 then -4.1). Apply, restart and repeat. It cannot estimate roll. It needs several objects in view at once (parked cars or traffic). All of this is simulation: the fake camera is perfect except for the yaw error.

Direction of the correction, from the code: a detection to the right of the projected box means the camera is turned further left than the file says, so yaw goes up. A detection lower in the image than projected means the camera is tilted down less than the file says, so pitch goes down.

## Intrinsics

The camera's focal lengths and centre come from the `camera_info` topic. From the code (`on_camera_info`, `Intrinsics` in `camera_geometry.py`):

- The bridge reads `k` (row-major 3 x 3): fx = k[0], fy = k[4], cx = k[2], cy = k[5], plus width and height from the message. It logs `camera intrinsics: 960x600 fx=480 fy=480 cx=480 cy=300 (horizontal field of view 90 deg)` (the demo's values) when it first gets them from `camera_info`, and again when fx, cx or the width change. Intrinsics given by `labels.intrinsics` are not logged.
- It assumes the picture and `camera_info` describe the full rectified image with no region of interest or binning (stated in the docstring of `Intrinsics.from_camera_info`).
- If the picture size differs from the `camera_info` size, the intrinsics are scaled to the picture size.
- If `camera_info` has a distortion vector `d` with any value above 0.001, the bridge warns `camera_info reports lens distortion: ...` and says to use the `rect` image (`rgb/color/rect/image`, not the raw one). This is checked only when the intrinsics are set or change, and the warning is limited to once an hour.
- Fallback: `labels.intrinsics: [fx, fy, cx, cy, width, height]`, six numbers, written as decimals (for example `[480.0, 480.0, 480.0, 300.0, 960.0, 600.0]`, the values the demo uses). A list that is not six long is ignored with the error `labels.intrinsics ignored: expected 6 values [fx, fy, cx, cy, width, height]` (checked with a 5-number list). A value that is not a list at all (for example the text `"abc"` or a bare number) is logged as `labels.intrinsics: 'abc' is not valid; use a list, e.g. [fx, fy, cx, cy, width, height] (ignored)`, and the labels stay on, because the values are only a fallback for a `camera_info` that never arrives (test `test_bad_camera_label_settings_turn_labels_off_with_the_setting_named`). Only the list itself goes through the typed check; its six entries are converted with `float()` and `int()` in `ros2_bridge.py`, so a bad entry is reported as `labels.intrinsics ignored: <error>` and an entry such as the text `"480"` is probably accepted (read from the code, not run). A `camera_info` message that arrives later replaces these values whenever its fx, cx or width differ. So `labels.intrinsics` is not a permanent override. The comment in `bridge_params.yaml` says "only if camera_info never arrives", which is the case it is meant for.
- Until some intrinsics exist, results are discarded and the log says (at most every 10 s) `no camera intrinsics yet (camera_info not received and labels.intrinsics not set)`.
- Whether the ZED mono wrapper publishes `camera_info` in a way this bridge's subscription receives has not been tried. It should work QoS-wise.

## Timestamps and latency

What the code does (`_image_time` in `ros2_bridge.py`, `Tracker.states_at`), so that the LiDAR boxes are matched to where objects were when the picture was taken:

1. It reads the picture's `header.stamp` and compares it with the ROS clock now (`get_clock().now()`). That difference is the picture's age.
2. If the age is between -0.05 s and 1.5 s, it is used. If the stamp is zero or the age is outside that range, the bridge assumes an age of 0.15 s and warns (at most every 30 s): `camera timestamps are not on this computer's clock (age ...): assuming 0.15 s of latency. Check the time sync (chrony/PTP) or labels.latency`.
3. The capture time on the bridge's own clock is: arrival time minus age minus `labels.latency`. `labels.latency` (default 0.0 s) is subtracted in both the normal and the fallback case. Use it if labels lag behind moving objects. It can be changed only with a restart.
4. The tracker moves every judged track back to that time along its velocity relative to the car, limited to plus or minus 1.5 s. The camera result is applied with the picture's time, so the time the detector took does not matter.

What it does not handle: the age of the LiDAR frame itself (the track time is the arrival time of the LiDAR message), rotation of the car between the picture and now, and a camera whose clock is not the computer's clock. The README states the same requirement: the camera and the bridge must share one clock, which holds when the ZED runs on the same Jetson. That the real ZED stamp (capture time on the computer's system clock) matches this is from the wrapper's source for the mono node (live images use the SDK capture timestamp). No one has tested it with a real camera.

## What happens when something is missing or wrong

| Situation | What the bridge does | Verified |
|---|---|---|
| `labels.enabled: false` (the default) | No image subscription, no camera timer, no camera work. Only the LiDAR topic is subscribed. | test `test_missing_model_or_runtime_is_reported_not_fatal` checks the subscription list; case C below |
| onnxruntime not installed | Logs error `camera labels are off: onnxruntime is not installed (see bridge/README.md, 'Camera labels')`. LiDAR classes only. | case A below |
| Model file missing | Logs error `camera labels are off: detector model not found: <path> (run: python3 bridge/fetch_detector.py)`. | test above; case H below |
| Model file is not a model, or has the wrong shape, or onnxruntime fails to load it | The node keeps running and the image topics are subscribed, but the worker thread reports once, in the 5-second status, `camera detector could not start (<error>): LiDAR classes only. Check labels.model and the onnxruntime install`. Pictures are ignored. | case B below, and a test covers a failing factory |
| Model loads but has the wrong number of anchors | Every picture fails with `camera detector: ValueError: model output has N anchors, expected M ...`, at most every 5 s. | code reading only |
| A bad value in any `labels.*` setting except `labels.enabled`, `labels.unconfirmed`, `labels.miss_limit` and `labels.intrinsics`: `model`, `provider`, `threads`, `trt_cache` (wrong kind of value, empty text where text is needed), `image_topic`, `info_topic` (not a valid ROS topic name), `mount` (not six finite numbers between -1000 and 1000), `min_score`, `iou_min` (0 to 1), `max_depth` (1 to 1000), `max_fps` (0.1 to 1000), `latency` (-10 to 10), `threads` (whole number 1 to 64) | Logs one error, `camera labels are off: <setting>: <value> is not valid; use <what>` (for `provider`: `camera labels are off: labels.provider must be one of ('auto', 'cpu', 'cuda', 'tensorrt'), got '<value>'`). LiDAR classes only. The bridge does not stop. Only the first bad setting is named. | cases D and E below; test `test_bad_camera_label_settings_turn_labels_off_with_the_setting_named` (12 bad values, each leaving only the LiDAR subscription) |
| ROS 2 refuses `labels.image_topic` or `labels.info_topic` although the name looks valid | The subscription already made is removed again and the labels go off the same way: `camera labels are off: labels.info_topic: could not subscribe to '/x': <Type>: <message>`. The bridge runs. | test `test_ros_refusing_a_label_topic_turns_labels_off_not_the_bridge` (stub only; real ROS exception types not seen) |
| Bad `labels.enabled` (anything but `true`, `false` or the text `"true"` / `"false"` in any case, e.g. `yes` or `1`) | The bridge stops at start: `av_viz_bridge: cannot start: labels.enabled: 'yes' is not valid; use true or false`, exit code 2. | stub-tested with the other flags |
| Bad `labels.intrinsics` | Logged and ignored (a value that is not a list: `<message> (ignored)`; a list that is not six long or has a bad entry: `labels.intrinsics ignored: ...`). The labels stay on. Intrinsics then come from `camera_info`. | case G below; the not-a-list case in the test named above |
| Bad `labels.unconfirmed` with labels on | Logs an error, for example `labels.unconfirmed 'Maybe' is not one of keep, unknown, drop: using keep`, and uses `keep`. The bridge does not stop. Case and surrounding spaces are forgiven. | case F below (run before the message text changed; the new text is read from the code) |
| Bad `labels.miss_limit` with labels on (not a whole number from 1 to 1 000 000: 0, negative, 2.5, `true` / `false`, NaN, infinite, huge, or any text, even `"8"`) | Logs an error, for example `labels.miss_limit 0 must be a whole number of 1 or more: using 8`, and uses 8. The bridge does not stop. The two settings are judged independently: a valid `labels.unconfirmed` is kept when only `miss_limit` is bad, and the other way round. `8.0` is accepted. | test `test_miss_limit_zero_or_less_falls_back_to_8_and_is_reported_with_labels_on` (0, -3, 2.5, `x`); the other values in `test_core.py` |
| Bad `labels.unconfirmed` or `labels.miss_limit` with labels off | The same fallbacks (`keep`, 8) with no log line, because nothing uses them. The other `labels.*` values are not read at all with labels off, so a bad one there is not reported. | tests `test_bad_label_settings_with_labels_off_do_not_stop_the_node` and the second half of the `miss_limit` test above |
| A misspelt setting name anywhere in the params file (for example `labels.max_fsp`) | Logged at start-up as an error with a did-you-mean suggestion; the value is ignored and the default is used. The bridge carries on unless `strict_settings: true` is set, which stops it with exit code 2. `strict_settings: true` also stops the bridge when this rclpy cannot list the given settings (with it false that case is one warning and the check is skipped). `strict_settings` must be a real true or false; anything else (`'maybe'`) stops the bridge. When the node was given no settings at all (wrong node name, no `--params-file`) the bridge logs one warning, `no settings were given to this node (av_viz_bridge): running on the built-in defaults ...`; that is the only way a wrong node name is noticed. Limits: depends on rclpy's private `_parameter_overrides`; tested only against the stub ROS modules; values are checked separately (see the rows above and [LiDAR bridge](02-bridge-lidar.md#15-lidar-related-settings)). | `test_node.py` unknown-name tests (stub only); see [Troubleshooting](08-troubleshooting.md) |
| No camera pictures arrive | Warning every 30 s: `no messages from 'camera': check the ZED X One node is running and labels.image_topic (ros2 topic list \| grep rect/image)`. Classes come from the LiDAR; old labels fade after 120 s. | case K below (status only) |
| `camera_info` never arrives | Pictures are processed but results are discarded; the log says `no camera intrinsics yet ...`. Set `labels.intrinsics`. Because no result is counted, the "none has been processed yet" warning below also appears, although the detector is not the cause. | code reading |
| Detector too slow | Newest picture wins, older ones are dropped; the 5 s line shows `frames skipped while busy`. In any 5 s interval with pictures arriving but no result processed, the log warns (at most every 30 s) `camera images arrive but none has been processed yet: the detector may be too slow for labels.max_fps`. | code and unit test |
| One bad picture or a detector exception | The thread keeps running. A repeated identical error is logged at most every 5 s. | unit test |
| A picture with an unsupported encoding | Counted as a detector error, logged at most every 5 s. | unit test (decode errors) |
| Camera stamps are not on this computer's clock | Warning, assume 0.15 s. | code reading |

The cases run by hand for this check, using the project's stub ROS modules (`../bridge/tests/ros_stubs.py`) and the real onnxruntime 1.23.2 on the PC, on ports 29732 and up:

- A, onnxruntime missing (the module lookup replaced by "not found"): `labels_on False`, only `/livox/lidar` subscribed, the error line above.
- B, a junk file as the model, real onnxruntime: `labels_on True`, image and camera_info subscribed. At the first status call the log gave `camera detector could not start (InvalidProtobuf: ...)`.
- C, default settings: `labels_on False`, only `/livox/lidar` subscribed, no camera log lines.
- D, `labels.mount: [0.0, 1.0]`: when run, the log line was `camera labels are off: mount needs 6 numbers [x, y, z, roll, pitch, yaw] (deg), got [0.0, 1.0]`. The text has changed since (the typed check now makes it `camera labels are off: labels.mount: [0.0, 1.0] is not valid; use 6 numbers [x, y, z, roll, pitch, yaw] (metres and degrees)`), read from the code and covered by the test above with a one-number list; the case was not rerun by hand.
- E, `labels.provider: gpu`: `camera labels are off: labels.provider must be one of ('auto', 'cpu', 'cuda', 'tensorrt'), got 'gpu'`.
- F, `labels.unconfirmed: maybe` with labels on: an error line; the tracker used `keep` and 8. (Run when there was a single combined message `labels.unconfirmed / labels.miss_limit invalid (...)`; the code now logs one line per bad setting and the tracker's `miss_limit` stays at the valid value. The labels-on `unconfirmed` line itself has no test; the `miss_limit` one does.)
- G, `labels.intrinsics` with five numbers: `labels.intrinsics ignored: expected 6 values ...`; labels stayed on.
- H, a missing model path: the `detector model not found` error.
- K, a status call with no pictures: the `no messages from 'camera'` warning.

In every case the LiDAR part kept working. Also checked: `labels.max_fps: 0.1` is raised to 0.5 (0.1 is the lowest value the setting check allows; anything below it turns the labels off).

## Settings

All keys are under `av_viz_bridge: ros__parameters: labels:` in `../bridge/bridge_params.yaml`. All of them are read in `ros2_bridge.py` and each exists there. Every list must be written with decimals only. One test (`test_known_names_match_the_code_and_the_shipped_yaml`) reads the shipped YAML and checks that every name in it is known to the code. A misspelt name in your own copy is logged as an unknown setting with a suggestion (see the table above). The full table (`enabled`, `model`, `provider`, `threads`, `max_fps`, `image_topic`, `info_topic`, `mount`, `intrinsics`, `min_score`, `iou_min`, `max_depth`, `unconfirmed`, `miss_limit`, `latency`, `trt_cache`) with defaults, valid values and the code lines is in [Configuration](04-configuration.md#labels-camera-class-labels-for-the-lidar-boxes). That is the one authoritative table. Defaults that other parts of this document rely on: `enabled` false, `provider` auto, `threads` 2 (whole number 1 to 64), `max_fps` 5.0 (allowed 0.1 to 1000; values below 0.5 are raised to 0.5), `min_score` 0.30, `iou_min` 0.25, `max_depth` 60.0, `unconfirmed` keep, `miss_limit` 8, `latency` 0.0 (allowed -10 to 10). Allowed ranges for the rest: `min_score` and `iou_min` 0 to 1, `max_depth` 1 to 1000, the mount six numbers between -1000 and 1000, topics valid ROS topic names. A bad value (other than in `enabled`) turns the labels off with an error line instead of stopping the bridge (table above).

No `labels.*` setting was added for the new classes or for the static-kind exemption: the table in `COCO_TO_UI`, the set `FURNITURE` (bench, planter, sign) and the set `STATIC_KINDS` are constants in `camera_fusion.py` and `bridge_core.py`. Whether the LiDAR boxes carry kinds at all depends on `lidar_objects.kinds` (see [Configuration](04-configuration.md#lidar_objects-objects-found-in-the-lidar-cloud)).

Constants that are in the code and have no parameter (`FusionCfg` in `camera_fusion.py`, `Tracker` in `bridge_core.py`): `iou_min_mismatch` 0.40, `min_visible` 0.6, `occluded_by` 0.7, `mount_max_size` 6.0 m, `share_inside` 0.8, `share_depth` 3.0 m (or 25%), `rider_inside` 0.4, `rider_bike_score` 0.5, `ped_max_size` 2.0 m, `full_weight_range` 30.0 m, the shared-detection weight 0.7 (with a piece at least 1.3 m long or wide and 0.5 to 1.3 times as tall), `cam_min_mass` 0.9, `cam_ttl` 120 s, vote decay 0.85 per match and 0.93 per miss, and the mount-check limits above.

`min_px` (smallest rectangle height the detector is trusted with) has a default of 72 px in `FusionCfg`, but the bridge overwrites it at every picture from the model's input size: 24 pixels in the detector's input, which is 24 / (input size / longer picture side) pixels of the picture. For a 960 x 600 picture that is 55.4 px for Nano and Tiny (416) and 36 px for S (640) (computed with the code's formula).

## The unconfirmed policy and miss_limit

The idea: a LiDAR box that is clearly in view of the camera but is never detected is probably not a vehicle (a wall, hedge, skip). With `lidar_objects.kinds: true` (the default) the LiDAR already names many walls and hedges `structure` or `bush`, and the policy leaves those alone (see the rules below); it still acts on boxes the LiDAR calls a vehicle, pedestrian, cone or unknown. `labels.unconfirmed` decides what to do about such a box:

- `keep` (default): leave the LiDAR class alone. Safe, because detectors miss real things at night and at range.
- `unknown`: show it as a grey `unknown` box. Such a box is a grey box like any other: it goes through the bridge's grey gate (`tracker.grey_gate`, on by default; [LiDAR bridge, the grey gate](02-bridge-lidar.md#the-grey-gate)), so it can also be held back for the gate's own reasons (read from the code; no test covers this combination). A box the camera named (a person, a cone, a vehicle) is not touched by the gate.
- `drop`: do not send it to the UI at all. A real vehicle that is wrongly dropped is then invisible.

The rules in the code:

- The policy never applies to a track whose LiDAR class is a static kind: `tree`, `bush`, `pole`, `structure`, `bench`, `planter` or `sign` (`STATIC_KINDS` in `bridge_core.py`, tested by `test_named_kinds_are_not_erased_by_the_unconfirmed_policy`). A COCO detector cannot name trees, poles or walls, so not seeing them says nothing. Such a box keeps its LiDAR kind however many pictures miss it. A wall that the LiDAR still calls a truck is judged as before.
- **A camera label that names a vehicle is evidence of its own.** The LiDAR vehicle label is earned over about 0.5 to 1 s (see [LiDAR bridge, section 8](02-bridge-lidar.md#8-the-lidar-object-detector)); until a track has earned it, the LiDAR shows it as the visible part of it (`tree`, `bush`, `structure`, `pole`, `unknown`) or not at all. When the camera names the box a car, SUV, van, truck or bus (the `veh` family in `bridge_core.py`; a motorcycle or bicycle is not in it), that wait does not apply and the vehicle class is shown at once (`Tracker.shown_class`: the test is `_FAMILY.get(cam) != "veh"`). Other camera labels (person, bench and so on) do not lift it. This path was never run on a real camera or a real vehicle.
- The policy only applies to LiDAR tracks, and only while the camera has no label for the track (a label that has faded counts as none, and then the policy applies at once if the miss count is high enough).
- A box gets a "missed" count (+1 per picture) only when it is "in clear view with no detection": its image rectangle is at least 60% inside the picture, its centre is inside the picture, it is at least `min_px` tall, it was not matched, it is not hidden (70% or more of it covered by a nearer box), and it was not paired with a nearby unmatched detection for the mount check (the loose pairing described under [The camera mount](#the-camera-mount): score 0.5 or more, compatible class, box whole in the picture and up to 40 m away, foot points within 1.5 box heights).
- Any match, even to an unnamed class, resets the count to 0. Pictures in which the box has no verdict (edge of the picture, hidden, too small, farther than `max_depth`) neither add nor reset.
- When the count reaches `labels.miss_limit` and there is no label, the policy applies. Objects behind or beside the car are never in view, so they are never changed. Checked here with the fusion function: a LiDAR car 15 m ahead gives one "in view, undetected" result, while the same car 15 m behind, or 10 m to the side at the camera's x, gives no result at all.
- `miss_limit` must be a whole number of 1 or more. The rule is in `core.clean_miss_limit`: a whole number from 1 to 1 000 000. Accepted: ints, whole floats such as `8.0`, numpy ints. Refused: 0, negatives, 2.5, `True` / `False`, NaN, infinity, huge numbers, and text even when it looks numeric (`"8"`). `Tracker.__init__` raises `ValueError` for every refused value (test `test_miss_limit_must_be_a_whole_number_of_one_or_more`). The bridge does not pass such a value on: it logs `labels.miss_limit <value> must be a whole number of 1 or more: using 8` (labels on only) and uses 8. A `miss_limit` of 0 used to make `drop` remove and `unknown` grey every LiDAR box without a camera label, including ones behind the car that the camera never sees; that can no longer happen.

The README's analysis (the 55 px and 36 px figures were checked against the code; its hedge timings were not): at 5 pictures per second and the default `miss_limit: 8`, an object that is in clear view for under about 1.6 s is usually not demoted. At 10 m/s past a hedge that is a few metres to the side, the README works out only 5 to 8 pictures of verdict, so the default `miss_limit` of 8 will often not trigger while driving, and `keep` is the default anyway. The README suggests switching to `unknown` only after seeing it behave on your own camera. The fake-sensor demo uses 10 pictures a second and `miss_limit: 4`.

## Depth and size limits (summary)

| Limit | Value | Where |
|---|---|---|
| Farthest LiDAR object judged | `labels.max_depth`, 60 m along the optical axis (the LiDAR itself reaches 40 m by default: `lidar.max_range` and `lidar_objects.max_range`) | parameter |
| Detector weight with range | full to 30 m, falling to half at `max_depth` | constant |
| Smallest rectangle judged | 24 px in the detector's input (55.4 px of a 960 x 600 picture for the 416 models, 36 px for S) | computed per picture |
| Fraction of the box inside the picture to match | 60% | constant |
| Person label on a LiDAR box | not if the box is longer or wider than 2.0 m | constant |
| Boxes used for the mount check | up to 6 m long and wide, whole box in the picture | constant |
| Label lifetime without a named match | 120 s | constant |

The README's distance estimates (a 1.5 m tall car judged to about 15 m centre distance with a 90 degree lens and a 416 model) follow from fx = 480 and 55 px. Checked: 480 x object height / 55.4 px is about 8.7 m per metre of height at the nearest face, and a 4.6 x 1.9 x 1.5 m car 15 m ahead projects to about 72 x 57 px, just above the 55.4 px limit. The other README figures (hedge cases, the 110 degree numbers) were not checked.

## Timing and performance

| Figure | Value | Source and status |
|---|---|---|
| YOLOX-Tiny, CPU, 2 threads, desktop | about 60 ms per picture (105 ms with 1 thread, 30 ms with 8) | README, the author's own measurement on a desktop. Not re-run here |
| YOLOX-Nano, CPU, 2 threads, desktop | about 15 ms | same |
| YOLOX-S, CPU, 2 threads, desktop | about 235 ms | same |
| Any model on a Jetson CPU | not measured | nobody |
| Any model with the CUDA or TensorRT provider, on any machine | not measured | nobody (the dev PC has no CUDA provider) |
| Demo detector time `detector 32 ms` in the log | 30 ms is a `sleep` in the stand-in detector | not a real figure |

At `labels.max_fps: 5` a picture is taken every 200 ms. Nano and Tiny at 2 threads fit that on the desktop figures; S at 2 threads (235 ms) does not and would skip pictures on a CPU. The log reports the smoothed detector time and the number of skipped pictures every 5 s, so measure on the Jetson and set `labels.max_fps` and the model from that.

## Log lines to expect

At start (labels on): `camera labels: model=<file> provider=<p> mount=[...] unconfirmed=<policy> (the model loads in the background)`. `<p>` is the configured provider, not the one in use. When the first `camera_info` arrives: `camera intrinsics: WxH fx=.. fy=.. cx=.. cy=.. (horizontal field of view N deg)`. Once the model is ready, the next 5-second status adds `camera detector ready: onnxruntime providers [...], input N px (if this says only CPUExecutionProvider the GPU is not used)`. So that line comes up to 5 s after the model finished loading, not at that moment.

Every 5 s (from the demo run made for this check; the numbers are the stand-in's):

```
in the last 5 s: lidar=45, odom=0, camera=104 | tracks=7 speed=10.0 m/s cloud processing 22 ms/frame (budget 100) clients=0
camera labels: 37 frames, detector 32 ms, avg per frame: 3.6 detections, 3.3 LiDAR objects in view, 0.7 matched, 0.4 clearly visible but undetected (frames skipped while busy: 0)
```

The `camera=` count is every picture that arrived, not only those processed. `frames` counts pictures processed in the last 5 s. `frames skipped while busy` is the total since start, not per interval.

Warnings you may see: `camera mount check: ...`, `camera timestamps are not on this computer's clock ...`, `camera_info reports lens distortion ...`, `no camera intrinsics yet ...`, `no messages from 'camera' ...`, `camera images arrive but none has been processed yet ...`. Errors you may see: `camera labels are off: ...`, `camera detector could not start (...)`, `camera detector: <ErrorType>: ...` (a failed picture), `camera image skipped: ...`, `camera_info skipped: ...`, `camera labelling skipped a frame: ...`. For what each means and what to do, see [Troubleshooting](08-troubleshooting.md).

## Limits

- COCO classes only, and only nine are named: person (shown as pedestrian), bicycle, motorcycle, car, bus, truck, bench, potted plant (shown as planter) and stop sign (shown as sign). Cones, animals, trailers, pushchairs, trees, poles and walls get no class from the camera. Anything else the detector finds still counts as "something is there".
- The bench, planter and sign labels are weak and never tried on a real bench, planter or sign. They can only fill in a LiDAR box that is `unknown` or `structure`; a LiDAR box below 1.5 m high is usually `unknown`, so those are the likely candidates. "Potted plant" also fires on foliage.
- The stereo-ZED object path (`zed.objects_enabled`) does not use this table. It uses `map_label` in `bridge_core.py`, which is unchanged: it still drops bench, stop sign, traffic light, fire hydrant and parking meter, has no planter or sign, and turns a ZED potted plant into `unknown`. Those tracks are never camera-labelled (see [The pipeline](#the-pipeline)).
- One camera looking one way. Objects behind or beside the car keep their LiDAR class. The field of view of the real lens is not known (about 110 degrees horizontal for the wide GS lens, per web pages, not checked).
- The camera can only label what the LiDAR boxed. If the LiDAR joins two things into one box, the box gets one label. If a box is off the object, the camera rectangle does not line up and the LiDAR class stays. In the demo a cyclist is a known miss: it gets a car-sized box about 2 m to the side that the bicycle detection does not overlap (the demo's own notes and the README). Whether a real cyclist does the same is untested.
- Night, glare and rain: detectors usually miss more. Not tested by anyone.
- Detector range is shorter than the LiDAR's. One crude photo test is in the README (see [Models](#models)). It was not repeated.
- No label can appear before the model has loaded (seconds on a CPU; the first TensorRT start takes minutes, according to the README; both unmeasured on a Jetson).
- Classes can flip while the LiDAR shape changes. An earlier 52 s demo run (not repeated) showed 17 of 66 tracks with more than one class (for example suv / van / truck); the reasons were not analysed. Hedge boxes turned `unknown`, as intended with the demo's `unknown` policy.
- Real-world accuracy of the whole labelling has never been measured. Everything above was tested with a ground-truth stand-in detector on simulated scenes, plus the README's single-photo check of the real network.

## Step by step: turn the camera labels on

This is a plan. None of it has been run on a Jetson. Do the LiDAR-only bridge first (see [Deployment](05-deployment.md)) and make sure the ground check gives a sensible `lidar.mount`. Then:

1. Check your Python and ROS setup. Source ROS 2 (`source /opt/ros/humble/setup.bash`). Python 3.10 is what JetPack 6 should have (it is based on Ubuntu 22.04; from upstream docs, not checked here). The camera code was run only on Python 3.12 (Windows). Checked here: the camera source files and `bridge_core.py`, `ros2_bridge.py`, `fetch_detector.py` parse with the Python 3.10 grammar (`ast.parse(..., feature_version=(3, 10))`). That does not prove they run on 3.10.
2. Install onnxruntime in an environment that sees the system packages (see the options above). Start with the CPU wheel, inside the venv from Deployment step 3: `. /opt/av_viz/venv/bin/activate && pip install "numpy<2" onnxruntime`. Check: `python3 -c "import onnxruntime as o; print(o.get_available_providers())"`. Try the GPU wheel afterwards if you want, only after the CPU path works. Keep that environment active (or call its `python3` directly) when you start the bridge.
3. Get the model: `python3 bridge/fetch_detector.py` (needs internet; on a Jetson with no internet, run it on another machine and copy `bridge/detector_models/yolox_tiny.onnx` over; the file must match the SHA-256 in `MODELS` in the script, which you can check with `sha256sum`).
4. Start the ZED node: `ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zedxonegs`. Check the topics (they carry data only while subscribed, so this check may show the topics without messages until the bridge runs): `ros2 topic list | grep rect`. If the names differ, set `labels.image_topic` and `labels.info_topic`.
5. Measure the camera: how far ahead of the ego origin (x), how far left (y), and how high above the ground (z), and which way it points. Put them in `labels.mount`. Leave roll, pitch and yaw at 0.0 first, unless you know them.
6. In `bridge_params.yaml` set `labels.enabled: true` (and `labels.model` if you do not use the Tiny file in the default folder). Keep `unconfirmed: keep` for the first run.
7. Start the bridge as usual:

```
python3 bridge/ros2_bridge.py --ros-args --params-file bridge/bridge_params.yaml
```

8. Read the log. At once you should see `camera labels: model=...`. When the first picture's `camera_info` arrives, `camera intrinsics: ...`. At the next 5-second status after the model has loaded, `camera detector ready: onnxruntime providers [...]`. If you see `camera labels are off: ...`, the reason is in the line. If you see `camera detector could not start`, check the model file and the onnxruntime install.
9. In the 5-second status line, check that `detector NN ms` is below the `labels.max_fps` interval (200 ms at 5 fps) and `frames skipped while busy` stays small. If not, lower `labels.max_fps`, use Nano, or try the GPU wheel.
10. Drive or stand among parked cars and people. Wait for the `camera mount check: ...` warning. Copy the pitch and yaw values it gives into `labels.mount`, restart, repeat until it stops appearing. Then check by eye that labels sit on the right boxes.
11. Only when that works, and after you have watched the labels on real traffic, consider `labels.unconfirmed: unknown`. Raise `labels.max_fps` or lower `labels.miss_limit` if the policy rarely triggers (a value that is not a whole number from 1 to 1 000 000 is refused and replaced by 8 with an error line).
12. If labels lag behind moving objects, raise `labels.latency` in steps of 0.05 s or so (a suggestion; no tested value exists) and check the time sync between ZED and bridge.

Windows (the dev PC) only matters for development: the same commands work with `python` instead of `python3`, and the tests and the demo run there without ROS, a model or onnxruntime.

## Running the tests and the demo

Tests that cover this feature (run on the dev PC: Python 3.12.6, numpy 2.2.6, onnxruntime 1.23.2, OpenCV 5.0.0, no ROS):

```
python -B -m unittest discover -s bridge/tests -p "test_camera*.py"      # 57 tests, OK, about 2 s
```

`test_camera.py` (41 tests) and `test_camera_detector.py` (16) together gave 57 tests with no skip when run again for the update that added the furniture labels (the earlier run of this page gave 53). The six original `CameraLabelsTest` tests in `test_node.py` (a simulated 6 s drive with a fake detector, missing model, bad settings, provider check) also passed in that run. They bind WebSocket ports `PORT + 10` to `PORT + 18` with `PORT = 38765` in the file, so for that run the constant was changed in memory to move them to 29730 to 29738. They took about 40 to 60 s. That class has since grown to 39 tests (start-up checks of choice settings, unknown setting names, `strict_settings`, a newer rclpy with a public getter, no settings at all, duplicate camera names, impossible port numbers, `main()` printing one line and exiting 2, `miss_limit`, a busy `ui_port`, and the typed value checks: about 60 wrong-kind values, the wording of the messages, both ends of every range, the accepted forms, the topic-name rules, bad label settings turning the labels off, ROS refusing a label topic, clean-up of the label worker after a failed start, an unexpected start-up error, KISS-ICP that will not start, a `ui_dir` without `index.html`); `test_node.py` as a whole has 91 test runs (`NodeTest` 2, `LidarOnlyTest` 3, `CameraLabelsTest` 39, `GroundLayerTest` 15, `StructuresLayerTest` 16, `OriginSettingsTest` 12 and the 4 imported `CloudTests`) and binds ports 38765 plus offsets between 0 and 85 (up to 38850) and 95 to 104 (38860 to 38869, the Origin-settings tests). Mutation checks: removing the camera de-duplication makes the duplicate-camera test fail, disabling the name check makes 3 tests fail, and with the clean-up call, the label-worker stop, the label-topic handling, the topic-name pattern, the `ws_port` bound or one range limit broken on purpose the matching tests failed. The whole suite now has 569 test runs (4 tests are imported into a second file and run twice; counted with the test loader). The last full run, on the final code in the project folder with the original test ports, ended `Ran 569 tests` with `OK (skipped=1)` (the skip is the KISS-ICP test). Per file (distinct tests): `test_core.py` 73, `test_node.py` 91 (with the 4 imported `CloudTests`), `test_camera.py` 41, `test_camera_detector.py` 16, `test_lidar_objects.py` 25, `test_ground_surface.py` 29, `test_replay_video.py` 12, `test_server.py` 36. The three fake-sensor demos (plain, `--with-camera`, `--with-zed`) were run again for 4 s each on other ports after the latest changes and printed no error, warning or traceback lines. A drafting pass reported that one earlier full run stopped with one error, because a test server could not bind its fixed port: it was already in use. See [Testing](07-testing.md).

The demo, with a stand-in detector and fake pictures, no model needed:

```
python bridge/tests/demo_fake_sensors.py --with-camera --seconds 60
python bridge/tests/demo_fake_sensors.py --with-camera --yaw-error 3 --seconds 60     # camera 3 degrees off: shows the mount check line
python bridge/tests/demo_fake_sensors.py --with-camera --unconfirmed unknown --seconds 60   # or keep, or drop
```

The options are listed once, in [Configuration](04-configuration.md#bridgetestsdemo_fake_sensorspy). Note that the demo's default `unconfirmed` policy is `unknown`, not the bridge's `keep`. The demo sets `labels.max_fps` 10.0 and `labels.miss_limit` 4, and its fake pictures are 960 x 600 with fx = 480. Open `http://127.0.0.1:28000/?ws=auto&wsport=28765`.

Run for this check: `--with-camera --yaw-error 3 --seconds 45` on ports 29730 and 29731. It stopped by itself. The camera labels came up, the camera detector was reported ready in the first status report, the status lines had the shape shown under [Log lines to expect](#log-lines-to-expect), and the mount check line came once (yaw +1.9, pitch -0.2) at the third report. Detection counts, matches and "undetected" figures were in the same range as the demo's own notes. An earlier drafting run (not repeated) reported 475 world-state messages and 66 tracks over 52 s, with the classes car, suv, van, truck, bus, pedestrian and grey `unknown` (the demo's hedges).

To try the real network on a photo (README; not run here): with onnxruntime and OpenCV installed, fetch the model, put a photo in `bridge/photo.jpg`, then

```
cd bridge
python3 -c "import cv2; from camera_detector import YoloxOnnx; print(YoloxOnnx('detector_models/yolox_tiny.onnx').detect(cv2.imread('photo.jpg')))"
```

It prints a list of `Det2D(name, score, box)`. If `photo.jpg` is missing, `cv2.imread` returns `None` and the call fails.

## Bugs found

These are in the project, not in this document.

Fixed since the first check [DONE-TESTED, against the stub node only, not on real ROS]:

- `Tracker` used to accept a `miss_limit` of 0 or less, which with `unconfirmed: drop` or `unknown` dropped (or greyed) every LiDAR track without a camera label, including objects behind the car. Now `Tracker.__init__` in `../bridge/bridge_core.py` raises `ValueError` unless `miss_limit` is a whole number from 1 to 1 000 000 (`test_miss_limit_must_be_a_whole_number_of_one_or_more`), and `Bridge._setup` falls back to 8 with an error line when labels are on (`test_miss_limit_zero_or_less_falls_back_to_8_and_is_reported_with_labels_on`).

Still open:

- The README and `bridge_params.yaml` comment say `labels.intrinsics` is for when `camera_info` never arrives. In the code a later `camera_info` replaces it if fx, cx or width differ (`on_camera_info` in `ros2_bridge.py`). Only fx, cx and the width are compared, so a change of fy, cy or height alone is not noticed. Minor.
- The warning `camera images arrive but none has been processed yet: the detector may be too slow ...` is also printed when the real cause is a missing `camera_info` (no intrinsics), because frames are only counted after the intrinsics check. Misleading, not harmful.
- A model whose anchor count does not match its input size is accepted at load and warm-up and fails on every picture (see [Models](#models)). The check could be made at load.
- The test suite binds fixed ports (38765 to 38869 in `test_node.py`; 38770, 38772, 38773, 38774, 38071 and 38851 to 38855 in `test_server.py`) and fails if a port is busy (for example two test runs at once). The README says the suite "ends with OK".
- `fetch_detector.py` and the README say YOLOX-S "needs the GPU on a Jetson". No measurement supports or contradicts this.

## Not verified

- Everything on a Jetson, with real ROS 2 Humble, a real ZED X One GS, a real Livox, or onnxruntime with CUDA or TensorRT.
- The ZED topic names, the stamp behaviour, the QoS, the image size and the lens field of view for the mono node: they come from the wrapper's public source and documentation as read during drafting. The wrapper was not run and the pages were not re-read in this check.
- The PyPI and Jetson package-index wheel statements (no network access in this check).
- The README's CPU timings, the one-photo accuracy test, the hedge-pass statistics (12 of 14 and similar), and the distance estimates beyond the 55 px and 36 px arithmetic.
- The model files: sizes and hashes are the script's pins, the download in the drafting pass is not repeated here, and the ONNX shapes and opset were read during drafting only. No inference with the downloaded models was run in this check (the one-photo result is the README's claim).
- Whether the weights have a separate licence.
- Whether the ZED mono `rect` picture is distortion-free for the owner's lens.
- The owner's sensor heights (about 60 cm, LiDAR about 20 cm behind the cameras): rough guesses from memory, never measured.
- Whether the mount check suggestion converges on a real camera, and whether `unknown` or `drop` behave sensibly on real traffic.
- The full test suite: its last full run (on the final code, 569 runs, in the project folder with the original test ports) was `OK (skipped=1)`; an earlier pass in the same session had two "port in use" errors while another copy of the suite was running by mistake (see [Testing](07-testing.md#fixed-ports-and-the-intermittent-failure)). The page's own earlier runs covered the camera tests and the six original `CameraLabelsTest` tests only.
- The furniture labels (bench, planter, sign): only unit tests with a stand-in detector; no real detector score, bench, planter or stop sign was involved, and how often "potted plant" fires on foliage is not measured. How the static-kind exemption of `labels.unconfirmed` behaves on real traffic is not known either.
- The unknown-setting-name check and the `strict_settings` stop: they depend on rclpy's private `_parameter_overrides` in Humble (the public getter is believed absent there, not confirmed) and were run only against the stub ROS modules. A wrong node name is noticed only through the `no settings were given` warning (when nothing at all reached the node), and the value checks (kind and range of every number, flag, list, mount and topic name) are stub-tested only. The `main()` exit paths (one stderr line and exit code 2, exit code 1 with a traceback for an unexpected exception, exit code 130 for Ctrl-C) are tested with the stub only, and what real ROS 2 raises for a refused topic, node or argument was never seen. Known limits that stay: a numeric text or a `1`/`0` flag is refused, not converted; an empty YAML list (such as `cameras: []` or `zed.drop_classes: []`) reaches the bridge as nothing and means the default; a value inside its range can still be physically wrong (a wrong `labels.mount` height shows up in the mount check, not in the settings check).
- The wording of the labels-on `labels.unconfirmed` fallback line: read from the code, not asserted by a test.
