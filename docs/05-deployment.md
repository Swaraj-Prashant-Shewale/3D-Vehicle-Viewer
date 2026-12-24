# Deployment guide: from a bare Jetson to a running display

## In brief

- This is a runbook for putting the bridge on a Jetson (JetPack 6, ROS 2 Humble) with a Livox MID-360. Do the steps in order.
- **Nothing here has run on a real Jetson, real ROS 2, a real Livox MID-360 or a real ZED.** Only the no-hardware demo, the stub-ROS tests and one photo through the real YOLOX models have been run. Each step says where it depends on hardware or on upstream software that was not run.
- The code is checked against this guide: parameter names, defaults, log messages, ports and the web server's behaviour were compared with the source or run on a Windows PC.
- Systemd units, launcher scripts and the Chromium kiosk are templates in this guide. They are not part of the project and were not tested.
- There is no password and no encryption on the feed. The bridge does refuse connections from web pages that are not its own (the Origin check, on by default), but that is not a login: a script on the network can still read the feed. Read [step 10](#10-security-and-exposure) before connecting the Jetson to a network you do not control.
- The sensor heights (about 60 cm, LiDAR about 20 cm behind the cameras) are the owner's rough guesses. [Step 5](#5-calibration-lidarmount) shows how to correct them from the ground check.
- The list of what was not verified is at the end: [Not verified](#not-verified).

Related documents: [LiDAR bridge](02-bridge-lidar.md), [Camera labels](03-camera-labels.md), [Configuration](04-configuration.md), [Status and roadmap](06-status-and-roadmap.md), [Testing](07-testing.md), [Troubleshooting](08-troubleshooting.md).

## Contents

- [Status of the pieces this guide deploys](#status-of-the-pieces-this-guide-deploys)
- [0. Bill of materials and prerequisites](#0-bill-of-materials-and-prerequisites)
- [1. Network layout for the MID-360](#1-network-layout-for-the-mid-360)
- [2. Livox driver for ROS 2 Humble](#2-livox-driver-livox_ros_driver2-for-ros-2-humble)
- [3. Python dependencies on the Jetson](#3-python-dependencies-on-the-jetson)
- [4. Copy the project and make the first run](#4-copy-the-project-and-make-the-first-run)
- [5. Calibration: lidar.mount](#5-calibration-lidarmount)
- [6. Odometry and ego speed](#6-odometry-and-ego-speed-which-to-start-with)
- [7. Optional: camera labels](#7-optional-camera-labels)
- [8. Running it at boot: systemd](#8-running-it-at-boot-systemd)
- [9. Display options](#9-display-options)
- [10. Security and exposure](#10-security-and-exposure)
- [11. Performance and resource tuning](#11-performance-and-resource-tuning)
- [12. Updating, backup and rollback](#12-updating-backup-and-rollback)
- [13. Acceptance checklist](#13-acceptance-checklist)
- [Quick fault table](#quick-fault-table)
- [Developing on a PC without hardware](#developing-on-a-pc-without-hardware)
- [Not verified](#not-verified)

**What was run for this guide.** The no-hardware demo (`bridge/tests/demo_fake_sensors.py`, plain and `--with-camera`) was run on a Windows PC with Python 3.12.6, numpy 2.2.6, scipy 1.16.1 and websockets 15.0.1, and probed over HTTP and WebSocket. The full unit suite was run on the PC on the final code, in the project folder with the original test ports (`Ran 569 tests`, `OK (skipped=1)`; 4 tests are imported into a second test file and run twice). The viewer has five separate test suites (150 unit tests for the input cleaning, 43 for the structures drawing, 20 for the tree drawing, 10 for the object filter and 391 browser assertions in scenarios S0 to S22 from the last run), run on the same PC; see [Testing](07-testing.md#viewer-tests-node). The three fake-sensor demos (plain, `--with-camera`, `--with-zed`) were run again after the latest start-up changes and printed no error, warning or traceback lines. Upstream files (Livox driver, Livox SDK2, ZED wrapper, kiss-icp, PyPI pages) were read as text on 2026-12-16 and were not re-checked later. None of it was built or run. Where a step depends on the Jetson, on upstream software or on a package that was not installed, the text says so at that step.

Paths in this guide: the project folder is copied to `/opt/av_viz/app` on the Jetson. This is a choice made in this guide, not a requirement of the code. If you change it, change it everywhere.

**Do this once, before step 2.** Steps 2, 3 and 4 all write into `/opt/av_viz`, so create it now and make it yours:
```
sudo mkdir -p /opt/av_viz && sudo chown "$USER" /opt/av_viz
```
Wherever the guide says `YOURUSER`, use the Linux user you log in with (`echo $USER`). `<jetson-ip>` is the Jetson's address on your viewer network: `hostname -I` on the Jetson lists its addresses. The working `bridge_params.yaml` is the copy you make in step 4 at `/opt/av_viz/config/bridge_params.yaml`: every later "edit `bridge_params.yaml`" means that file, not the one inside the project folder. Type or paste the files in steps 2 and 8 on the Jetson itself (for example with `nano`). If you copy a script from a Windows PC, strip the Windows line ends first (`sed -i 's/\r$//' <file>`), or `bash` fails with `bad interpreter` or `$'\r': command not found`.

## Status of the pieces this guide deploys

| Piece | Status | What that means here |
|---|---|---|
| Web UI served by the bridge, WebSocket feed, 8-viewer cap, file allow-list | [DONE-TESTED] | Run in the demo and probed over HTTP and WebSocket (see [Developing on a PC](#developing-on-a-pc-without-hardware)). Automated tests also cover it. The allow-list now includes `/sanitize.js` (the viewer imports it); the earlier HTTP probes were made before that file existed and did not include it, and the unit test `test_server.py` now does. |
| Bridge node on real ROS 2 (parameters, subscriptions, timers) | [DONE-UNTESTED-ON-HARDWARE] | Only run against stub ROS modules. `import rclpy` fails on the PC used, so real rclpy was never involved. |
| LiDAR intake as PointCloud2 (`xfer_format = 0`) | [DONE-UNTESTED-ON-HARDWARE] | Tested with synthetic messages built to the layout read in the Livox driver source. |
| LiDAR intake as Livox CustomMsg (`lidar.msg_type: custom`) | [DONE-UNTESTED-ON-HARDWARE] | Implemented, but **no automated test calls it at all** (searched `bridge/tests` for `CustomMsg`, `on_livox_custom` and `custom`: only an unrelated COCO-label test matches). Treat it as unproven even in simulation. |
| Ground check and mount suggestion | [DONE-UNTESTED-ON-HARDWARE] | Tested in simulation only (a sweep was re-run, see [step 5](#5-calibration-lidarmount)). |
| Ego speed from KISS-ICP | [DONE-UNTESTED-ON-HARDWARE] | The kiss-icp package is not installed on the PC used, so its test is skipped and was not run. The draft author read kiss-icp 1.3.0's source: `lidar_odometry.py` matches its API (not re-read later). |
| Ego speed from an Odometry topic | [DONE-UNTESTED-ON-HARDWARE] | Stub tests only. |
| Fixed ego speed (`ego.fixed_speed`) | [DONE-TESTED] | It is the demo's default and has unit tests (`test_core.py` and `test_node.py`). |
| Camera labels | [DONE-UNTESTED-ON-HARDWARE] | See [Camera labels](03-camera-labels.md) and [step 7](#7-optional-camera-labels). |
| Start-up checks: every setting's type, range and spelling of topic and camera names (one-line error, exit code 2), bad choice settings, busy or impossible `ws_port` / `ui_port`, unknown setting names, `strict_settings`, no settings given, `cameras` names, `labels.*` fallbacks, clean-up of ports and threads after a failed start | [DONE-UNTESTED-ON-HARDWARE] | Unit tests with the stub node pass (they check the messages, the exit codes and that no port is left open). The unknown-name check reads rclpy's private `_parameter_overrides` and was never run on real ROS 2; a wrong node name is noticed only through the `no settings were given` warning (when nothing at all reached the node). The exception types that real ROS 2 raises for a refused topic name, node or start-up argument were not seen: the tests use stand-ins. See [step 4](#4-copy-the-project-and-make-the-first-run). |
| No-hardware demo and test suite | [DONE-TESTED] | The demo was run. The full suite (569 test runs; see [Testing](07-testing.md)) was last run in one go on the final code, in the project folder with the original test ports (passed, 1 skipped). The viewer's Node tests (150 + 43 + 20 + 10 tests) were run on the PC on the final code; the 391 browser assertions (scenarios S0 to S22) are from the last run. |
| systemd units and launcher scripts ([step 8](#8-running-it-at-boot-systemd)) | [NOT-DONE] | Not in the project. The text in this guide is a template, not tested on a Jetson. |
| Chromium kiosk start-up ([step 9](#9-display-options)) | [NOT-DONE] | Template only, not tested. |
| Origin check on the WebSocket feed (`ws_check_origin`, on by default; `ws_origins`, `ws_hosts`) | [DONE-TESTED] (no ROS, no Jetson) | Unit tests in `bridge/tests/test_server.py` (a real `FeedServer` and the `websockets` client with chosen `Origin` and `Host` headers) and `bridge/tests/test_node.py` (the settings). One by-hand check in headless Chrome was made (see [step 10](#10-security-and-exposure)); it is not an automated test. No real DNS-rebinding setup and no Jetson were used. |
| Login, password, encryption (TLS) | [NOT-DONE] | There is none. The Origin check keeps other web pages out; it does not stop a script or any other program on the network. See [step 10](#10-security-and-exposure). |
| Measuring `lidar.mount` x and yaw automatically | [NOT-DONE] | Manual procedure in [step 5c](#5-calibration-lidarmount). |
| Lane detection | [NOT-DONE] | `lanes` is always empty. |

---

## 0. Bill of materials and prerequisites

| Item | Needed for | Notes |
|---|---|---|
| Jetson with JetPack 6 (Ubuntu 22.04, Python 3.10) | everything | Not checked here. On the Jetson, `cat /etc/nv_tegra_release` shows the L4T release, `lsb_release -rs` should print `22.04`, `python3 --version` should print `3.10.x`. |
| ROS 2 Humble (`ros-humble-ros-base` or the desktop package) | the bridge and the Livox driver | **Install it before step 2.** This guide does not repeat the install: follow the official ROS 2 Humble instructions for Ubuntu 22.04 (they add ROS's apt source and key), then `sudo apt install ros-humble-ros-base`. Check with `ls /opt/ros/humble/setup.bash` and `source /opt/ros/humble/setup.bash && ros2 --help`. Not run here. The bridge needs `rclpy`, `sensor_msgs` and `nav_msgs` at start (module-level imports in `ros2_bridge.py`). `rcl_interfaces` is imported inside a `try`, so it is optional for the code. That `ros-base` contains these packages is not checked here. |
| Livox MID-360 with its power and data cable | LiDAR | Check the supply voltage range in the Livox manual (not looked up here). |
| Ethernet port on the Jetson, patch cable to the LiDAR | LiDAR data | The LiDAR talks UDP over Ethernet. |
| A second path for viewers: Wi-Fi or a second Ethernet port | viewers | See [step 1](#1-network-layout-for-the-mid-360): do not put both on the same subnet. |
| Display device | UI | A laptop, tablet or phone browser, or a screen on the Jetson ([step 9](#9-display-options)). Needs WebGL. |
| ZED X One GS camera, GMSL2 adapter or capture card matching your carrier board, ZED SDK, `zed-ros2-wrapper` | **optional**: camera labels only | The bridge works without it. Per the owner, only one image of the stereo pair reaches ROS, as a mono image, so the camera is only used to name LiDAR boxes (car, person, bicycle). Install steps are Stereolabs' and are not verified here. See [Camera labels](03-camera-labels.md). |
| Internet on the Jetson during set-up | `apt`, `pip`, `git clone`, model download | After set-up the bridge needs no internet. |
| `git`, `cmake`, `build-essential`, `colcon` | building the Livox driver | See [step 2](#2-livox-driver-livox_ros_driver2-for-ros-2-humble). |

A fixed supply for the Jetson and LiDAR in the vehicle, and a mounting position for the LiDAR, are outside what this project can check. The code assumes the LiDAR is upright. Any tilt goes into `lidar.mount` ([step 5](#5-calibration-lidarmount)).

---

## 1. Network layout for the MID-360

**What the code and upstream files say**

- The bridge does not talk to the LiDAR. The Livox driver does. The bridge only reads the ROS topic `/livox/lidar` (parameter `lidar.topic`).
- Upstream `config/MID360_config.json` (read from the driver's master branch on 2026-12-16, not re-read later) has two parts you edit:
  - `lidar_configs[0].ip`: the LiDAR's address. The file ships with `192.168.1.12`, which is an example.
  - `MID360.host_net_info`: the Jetson's address on the LiDAR link. The file ships with `192.168.1.5` in these fields: `cmd_data_ip`, `push_msg_ip`, `point_data_ip`, `imu_data_ip`. (`log_data_ip` is `""`.)
- The same file lists the UDP ports. The LiDAR's are 56100, 56200, 56300, 56400, 56500. The host's are 56101, 56201, 56301, 56401, 56501. You need these only if you run a firewall ([step 10](#10-security-and-exposure)).
- The bridge README says the LiDAR's factory address is `192.168.1.1XX`, where XX is the last two digits of its serial number. **This is from the Livox documentation as quoted by the README and could not be verified.** Read the serial number on the LiDAR's label.

**Set it up**

1. Find the Ethernet port name (names differ between Jetson carrier boards: do not assume `eth0`):
   ```
   ip -br link
   ```
2. Give that port a fixed address on the LiDAR's subnet. With NetworkManager (usual on Ubuntu desktop; **standard practice, not tested on a Jetson**):
   ```
   sudo nmcli connection add type ethernet ifname <port> con-name livox ipv4.method manual ipv4.addresses 192.168.1.5/24 ipv6.method disabled
   sudo nmcli connection up livox
   ip -4 addr show <port>
   ```
3. Check the LiDAR answers (use your LiDAR's real address):
   ```
   ping -c 3 192.168.1.1XX
   ```
4. Do not use `192.168.1.0/24` for your Wi-Fi or router network as well. Two interfaces on the same subnet confuse routing. The LiDAR's address is fixed by the factory (changing it needs Livox's own tools, which were not checked), so move your router to another subnet instead.

**Confirm the LiDAR is talking** (after step 2 is done and the driver runs). Use a second terminal: the driver keeps running in the first.
```
source /opt/ros/humble/setup.bash
source /opt/av_viz/ws_livox/install/setup.bash     # lets ros2 know the Livox message type, in case the driver sends CustomMsg
ros2 topic list                 # /livox/lidar must be listed
ros2 topic info /livox/lidar    # type must be sensor_msgs/msg/PointCloud2
ros2 topic hz /livox/lidar      # about 10 Hz
```
The "about 10 Hz" comes from `publish_freq = 10.0` in the upstream launch files as read by the draft author. The topic name comes from the driver source (`livox/lidar`, created with no namespace). Neither was run. If `ros2 topic info` shows `livox_ros_driver2/msg/CustomMsg`, the driver is in the wrong format: see step 2.

---

## 2. Livox driver (`livox_ros_driver2`) for ROS 2 Humble

All of this is from the upstream READMEs, launch files and `build.sh`, as read by the draft author. **Not run. Not tested on a Jetson.**

1. Install build tools and the ROS packages the driver lists in its `package_ROS2.xml` (`pcl_conversions`, `rosbag2`, `libpcl`, `apr`). The Ubuntu package names below are this guide's mapping of those names. If the build stops with a missing package, install what the first error names.
   ```
   sudo apt update
   sudo apt install -y git cmake build-essential python3-colcon-common-extensions \
        ros-humble-pcl-conversions ros-humble-rosbag2 libpcl-dev libapr1-dev
   ```
2. Build and install Livox-SDK2 (from its README: it installs into `/usr/local/lib`):
   ```
   cd ~
   git clone https://github.com/Livox-SDK/Livox-SDK2.git
   cd Livox-SDK2 && mkdir build && cd build
   cmake .. && make -j
   sudo make install
   sudo ldconfig
   ```
3. Clone the driver **inside a `src` folder** (the upstream README says compilation fails otherwise) and build it with its own script. `build.sh` goes two folders up and deletes `build/`, `devel/` and `install/` there, so use a workspace used for nothing else:
   ```
   sudo mkdir -p /opt/av_viz && sudo chown "$USER" /opt/av_viz     # already done at the top of this guide: repeating it is harmless
   git clone https://github.com/Livox-SDK/livox_ros_driver2.git /opt/av_viz/ws_livox/src/livox_ros_driver2
   cd /opt/av_viz/ws_livox/src/livox_ros_driver2
   source /opt/ros/humble/setup.bash
   ./build.sh humble
   ```
4. Edit `/opt/av_viz/ws_livox/src/livox_ros_driver2/config/MID360_config.json`: set `lidar_configs[0].ip` to your LiDAR's address and every IP in `host_net_info` that holds `192.168.1.5` to the Jetson's address from step 1. With the upstream launch files the config path is built from the launch file's own location, so after the build it is probably the copy that was installed at build time: you would have to rebuild after editing. The launch file below points straight at this source copy, so no rebuild is needed. Not tested.

**PointCloud2 (`xfer_format = 0`) versus CustomMsg (`xfer_format = 1`)**

- The bridge reads **PointCloud2** by default (`lidar.msg_type: pointcloud2`). It needs `x`, `y`, `z` as float32 and uses the per-point `timestamp` (float64) for KISS-ICP de-skewing if it exists (`core.cloud_xyz`, `core.cloud_timestamps`). The Livox PointCloud2 has `x, y, z, intensity, tag, line, timestamp` (upstream README and `lddc.cpp`, as read by the draft author).
- The upstream launch files hard-code `xfer_format` as a Python variable, not a launch argument:
  - `msg_MID360_launch.py`: `xfer_format = 1` (CustomMsg). **Wrong for the bridge's default.**
  - `rviz_MID360_launch.py`: `xfer_format = 0`, but it **also starts `rviz2`**. That is useless on a headless Jetson and will fail without a display. Do not use it for the boot service.
- So write your own launch file with `xfer_format = 0` and no rviz. This is the upstream `msg_MID360_launch.py` with that one value changed, an absolute config path and the rviz-free body. Save it on the Jetson as `/opt/av_viz/livox_mid360_pc2.launch.py` (the exact name that steps 4 and 8 use). **Template, untested:**
  ```python
  # /opt/av_viz/livox_mid360_pc2.launch.py
  from launch import LaunchDescription
  from launch_ros.actions import Node

  xfer_format = 0          # 0 = sensor_msgs/PointCloud2: what ros2_bridge.py reads by default
  multi_topic = 0          # one topic: /livox/lidar
  data_src = 0
  publish_freq = 10.0
  output_type = 0
  frame_id = 'livox_frame'
  lvx_file_path = '/home/livox/livox_test.lvx'      # unused with a real LiDAR (kept from upstream)
  cmdline_bd_code = 'livox0000000001'               # kept from upstream
  user_config_path = '/opt/av_viz/ws_livox/src/livox_ros_driver2/config/MID360_config.json'

  params = [
      {"xfer_format": xfer_format}, {"multi_topic": multi_topic}, {"data_src": data_src},
      {"publish_freq": publish_freq}, {"output_data_type": output_type}, {"frame_id": frame_id},
      {"lvx_file_path": lvx_file_path}, {"user_config_path": user_config_path},
      {"cmdline_input_bd_code": cmdline_bd_code},
  ]

  def generate_launch_description():
      return LaunchDescription([Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
                                     name='livox_lidar_publisher', output='screen', parameters=params)])
  ```
  (Checked: the file parses as Python 3. It was not launched. Launching a file by its path, `ros2 launch <path>`, is standard ROS 2 but not tested here. The other way is to edit `xfer_format` in the upstream `launch_ROS2/msg_MID360_launch.py` and run `./build.sh humble` again.)
- Run it, then do the checks in step 1:
  ```
  source /opt/ros/humble/setup.bash
  source /opt/av_viz/ws_livox/install/setup.bash
  ros2 launch /opt/av_viz/livox_mid360_pc2.launch.py
  ```
- **CustomMsg** is only needed for FAST-LIO odometry ([step 6](#6-odometry-and-ego-speed-which-to-start-with)). Set `lidar.msg_type: custom` and source the Livox workspace in the shell that runs the bridge. The bridge then builds the cloud in a Python loop over every point (`on_livox_custom` in `ros2_bridge.py`): slower, and the path is untested (status table). If the package is not sourced, the bridge logs `lidar.msg_type=custom needs the livox_ros_driver2 package sourced; or set xfer_format=0 and msg_type=pointcloud2` and subscribes to **no** LiDAR topic. The value of `lidar.msg_type` is compared in lower case; any value other than `custom` means PointCloud2.

---

## 3. Python dependencies on the Jetson

**What the code needs**

| Package | Needed? | If missing (from the code) | Check |
|---|---|---|---|
| ROS Python (`rclpy`, `sensor_msgs`, `nav_msgs`) | required | The bridge dies at start with `ModuleNotFoundError` (module-level imports). Usually the cause is a forgotten `source /opt/ros/humble/setup.bash`. The failure was reproduced on the PC for `rclpy`. | `python -c "import rclpy, sensor_msgs, nav_msgs"` after sourcing |
| `numpy` | required | Crash at import. | `python -c "import numpy; print(numpy.__version__)"` |
| `websockets` | required | The log shows `[feed] websocket server stopped: ModuleNotFoundError(...)`, then the bridge prints `av_viz_bridge: cannot start: WebSocket server could not start on 0.0.0.0:8765: ModuleNotFoundError: No module named 'websockets'` and exits with code 2. (The `FeedServer` failure was reproduced once by hiding the package, before the message wording was changed. The current wording, the one-line message and exit code 2 are read from `feed_server.py`, `Bridge.__init__` and `main()`; unit tests with the stub node run `main()` for other bad settings and check the single stderr line and exit code 2, but the missing-package case was not re-run after those changes.) | `python -c "import websockets; print(websockets.__version__)"` |
| `kiss_icp` | needed for `ego.odom_source: kiss_icp` (the default) | The bridge **still starts**. It logs `kiss-icp is not installed: run  pip install "kiss-icp>=1.3.0". Ego speed will read 0 until it is installed (or set ego.fixed_speed, or ego.odom_source: topic)` (text taken from `lidar_odometry.py` and `ros2_bridge.py`), then warns every 30 s `no messages from 'odom'`. A unit test covers this. If kiss-icp is installed but fails to start for any other reason, the bridge logs `LiDAR odometry could not start (<Type>: <message>). Ego speed will read 0 (or set ego.fixed_speed, or ego.odom_source: topic)` and runs (stub-tested). Its `ego.kiss_*` values are range-checked first, and a bad one stops the bridge. | `python -c "import kiss_icp"` |
| `scipy` | optional | Clustering falls back to a slower numpy/Python path with the same result (a unit test compares them). | `python -c "import scipy"` |
| `cv2` (OpenCV) | optional, camera labels only | A slower numpy resize is used. | `python -c "import cv2"` |
| `onnxruntime` | camera labels only | Labels stay off: `camera labels are off: onnxruntime is not installed (see bridge/README.md, 'Camera labels')`. | see [Camera labels](03-camera-labels.md) |
| `zed_msgs` | only if `zed.objects_enabled: true` (not the owner's setup) | `zed_msgs not found (sudo apt install ros-humble-zed-msgs): ZED objects are off` | |
| PyYAML | **not needed** by the bridge (no `yaml` import in `bridge/*.py`) | ROS reads the params file itself. | |

**Install (apt for system pieces, pip in a venv for the rest)**

kiss-icp, websockets and onnxruntime come from PyPI, so use one virtual environment that can still see the apt packages and ROS:
```
sudo apt install -y python3-venv python3-pip python3-numpy python3-scipy
python3 -m venv --system-site-packages /opt/av_viz/venv
. /opt/av_viz/venv/bin/activate
pip install "numpy<2" "kiss-icp>=1.3.0" "websockets==15.0.1"
```
Notes (the PyPI and wheel facts are from the draft author's reading on 2026-12-16 and were not re-checked later; no network was available):

- **kiss-icp wheel.** PyPI's newest kiss-icp was 1.3.0, and it has a `cp310 manylinux_2_17_aarch64` wheel, which is what Python 3.10 on a Jetson needs. The earlier versions looked at (0.4.0 to 1.2.3) have no aarch64 wheel for Python 3.10. So `>=1.3.0` is right; `lidar_odometry.py` says the same. The files in that wheel were read but it was not installed or run. Its dependencies (from its metadata) are natsort, numpy, pydantic>=2, pydantic-settings, pyquaternion, rich, tqdm and typer. pip needs internet for them.
- **numpy.** The bridge README asks for `numpy<2` only in its camera-label install lines (the onnxruntime ones). This guide applies the pin to the base install as well, as a precaution. The code itself ran fine on numpy 2.2.6 in the demo, so the reason must be other packages (onnxruntime, JetPack's OpenCV): that is a guess, not verified. Ubuntu 22.04's `python3-numpy` is a 1.x release (from memory of the distribution: check with the command above). The code was run on numpy 2.2.6 only, not on 1.x.
- **websockets.** `feed_server.py` says it works with websockets 9 to 15, and that Ubuntu 22.04's apt package is version 9. Only 15.0.1 was run. PyPI's newest websockets (17.4 when read) needs Python 3.11 or newer, so pip on the Jetson's Python 3.10 would choose an older one; this guide pins 15.0.1, the version seen working. If you prefer apt: `sudo apt install python3-websockets` instead of the pip pin. Either way, the smoke test below tells you.
- Inside the venv `python` and `python3` are the venv's Python. The bridge's first line is `#!/usr/bin/env python3`, and a file copied from Windows loses its execute bit, so always start it as `python -B bridge/ros2_bridge.py ...`.
- OpenCV: do not `pip install opencv-python` (README: JetPack ships its own). Only the camera labels use it.

**Check each import** (run inside the venv; the last line also needs ROS sourced):
```
. /opt/av_viz/venv/bin/activate
python -B -c "import numpy; print('numpy', numpy.__version__)"
python -B -c "import websockets; print('websockets', websockets.__version__)"
python -B -c "import kiss_icp; print('kiss_icp ok')"
python -B -c "import scipy; print('scipy', scipy.__version__)"
source /opt/ros/humble/setup.bash
python -B -c "import rclpy, sensor_msgs, nav_msgs; print('ros python ok')"
```

**Syntax compatibility with Python 3.10.** Only Python 3.12 was available. Every `.py` file under `bridge/` and `feed_example.py` was parsed with `ast.parse(..., feature_version=(3, 10))` and passed. That option only rejects a few newer constructs and does not catch the f-string forms that only 3.12 allows, so a text scan was also done for those (none found) and for 3.11-only library names (`tomllib`, `ExceptionGroup`, `typing.Self`, `datetime.UTC`, `asyncio.timeout`, `TaskGroup`, `except*`, `match`): none found. That is a syntax check, not a run on 3.10.

**Smoke test before any hardware is connected.** This runs the real bridge class against fake sensors, with no ROS. It shows that numpy, websockets and the UI server work on the Jetson:
Run it after step 4, part 1 (the project must already be copied to `/opt/av_viz/app`). ROS does not need to be sourced:
```
. /opt/av_viz/venv/bin/activate
cd /opt/av_viz/app
python -B bridge/tests/demo_fake_sensors.py --seconds 30
```
It binds `127.0.0.1` only (ports 28765 and 28000 by default; `--ws-port` and `--ui-port` change them). To look at it from your PC, tunnel both ports and open the URL on the PC:
```
ssh -L 28000:127.0.0.1:28000 -L 28765:127.0.0.1:28765 YOURUSER@<jetson-ip>
# on the PC:  http://127.0.0.1:28000/?ws=auto&wsport=28765
```
The tunnel is a suggestion and is untested. The demo prints two links and both were checked in a run on a PC (ports 29811 and 29812): its first line has the explicit form, `http://127.0.0.1:<ui-port>/?ws=ws://127.0.0.1:<ws-port>`, and the bridge's own log line has the `ws=auto` form, `http://127.0.0.1:<ui-port>/?ws=auto&wsport=<ws-port>`. Through the tunnel use the `ws=auto` form, because the page then connects to the same `127.0.0.1` it was loaded from, which the tunnel forwards. The demo ends by itself after `--seconds`, and exits with code 0.

---

## 4. Copy the project and make the first run

**Part 1: copy the project (whole folder)**

The UI needs `index.html`, `app.js`, `sanitize.js`, `sim.js`, `vendor/` and `models/`; the bridge needs `bridge/`. `sanitize.js` is easy to forget: `app.js` imports it, so a copy of the UI without it does not start (the scene stays empty, the pill keeps the `SIM` text from `index.html`, and the browser console shows a failed module load; from how ES modules work, not tried). The bridge's own web server serves it (`UI_FILES` in `feed_server.py`). Copy the whole project folder (about 2.6 MB without the `docs` folder, counted in bytes on the PC after `sanitize.js` and `tests/` were added). From the PC (Windows 10/11 has `scp`):
```
scp -r "<path to the project folder>" YOURUSER@<jetson-ip>:/opt/av_viz/app
```
This needs `ssh` to the Jetson to work first (try `ssh YOURUSER@<jetson-ip>`), and `/opt/av_viz` to belong to YOURUSER (see the top of this guide). Copy only once: when `/opt/av_viz/app` does not exist, `scp -r` creates it as a copy of your folder (standard `scp` behaviour, not run here). When it already exists, `scp -r` puts the copy **inside** it, as `/opt/av_viz/app/<folder name>`, and nothing below will be found. Check on the Jetson: `ls /opt/av_viz/app/bridge/ros2_bridge.py` must print the path. Keep your working parameters file **outside** the project folder ([step 12](#12-updating-backup-and-rollback)):
```
mkdir -p /opt/av_viz/config
cp /opt/av_viz/app/bridge/bridge_params.yaml /opt/av_viz/config/bridge_params.yaml
```
The shipped `bridge_params.yaml` was checked with a script: it parses, every key in it is read by `ros2_bridge.py` (the `camera.zed.*` keys through the f-string names), and every numeric list is all decimals. The keys the code reads but the file does not set (`ui_dir`, `labels.model`, `labels.intrinsics`, `labels.iou_min`, `labels.trt_cache`) are the commented-out optional ones. Every parameter has a default in the code, so a missing key is never an error. One unit test (`test_known_names_match_the_code_and_the_shipped_yaml`) reads this file, checks that it gives no unknown setting names and starts the stub-node bridge with its values (apart from the two ports and the host, which the test supplies itself), so the values also pass the type and range checks described below; no test checks that they are right for your vehicle. The full parameter list is in [Configuration](04-configuration.md).

**A misspelt setting name.** ROS 2 accepts any parameter name in a params file and ignores the ones the node never asks for (the code comment in `ros2_bridge.py` says so; not checked against real ROS 2). The bridge adds a check at start-up: each name that it does not read is logged as an error, for example `unknown setting 'ego.odom_sorce' (no such setting) is ignored; did you mean 'ego.odom_source'? (set strict_settings: true to stop the bridge instead)`. By default the bridge carries on with the default value. With `strict_settings: true` in the file it stops with one line and exit code 2 instead. `strict_settings` must be a real true or false: a YAML bool, or the text `true` / `false` in any case (a quoted `"false"` is false). Anything else, such as `'maybe'`, stops the bridge with `strict_settings: 'maybe' is not valid; use true or false`. Limits, stated plainly:
- The check lists the given names through rclpy's private `_parameter_overrides` dictionary (or a public `get_parameter_overrides()` if the rclpy has one; the public one is believed absent in Humble, not confirmed). It was run only against the stub ROS modules, never on real ROS 2. If the real rclpy cannot list them and `strict_settings` is false, the bridge logs one warning, `cannot list the given settings with this rclpy: a misspelt setting name would be ignored without a message`, skips the check and runs normally. If `strict_settings` is true in that case, the bridge stops (exit code 2, `strict_settings: true, but cannot list the given settings with this rclpy: ...`), because it cannot keep the promise to catch a misspelt name.
- A params file under the wrong node name is noticed only when nothing at all reaches the node. The bridge then logs one warning at start: `no settings were given to this node (av_viz_bridge): running on the built-in defaults. Check --params-file and that the YAML starts with `av_viz_bridge:` / `ros__parameters:``. This is the most common real mistake (wrong node name, or `--params-file` forgotten). The node name applies to the whole file, so a file with only some settings under the wrong name cannot happen. The top key must be `av_viz_bridge:` (a `/**:` wildcard section also works). Stub node only.
- `cameras`: a repeated name is used once (real ROS 2 refuses to declare `camera.<n>.topic` twice, as far as known; the stub node now refuses it the same way, and a test checks that repeats are removed), and a single name written without a list (`front`) counts as one camera. A `camera.<n>.*` setting for a camera that is not in `cameras` is reported as unknown. The one exception is `camera.<name>.mount` for `ego.odom_camera`, accepted only when `ego.odom_source` is `topic` and `ego.odom_frame` is `camera`.
- The "did you mean" suggestion can be missing for short names.
- The spelling check above does not look at values. The value checks are the next paragraph.

**Wrong value types and out-of-range values.** Every setting is read through a typed reader. A value that is the wrong kind or outside its allowed range stops the bridge at start with one line on stderr and exit code 2 (no port or thread is left open: the checks that come after the servers started close them again, see the next paragraph), in the form `av_viz_bridge: cannot start: <setting>: <value> is not valid; use <what>`. Examples (the first three texts are copied from unit tests with the stub node; none was seen on real ROS 2): `rate_hz: 'fast' is not valid; use a number from 0.1 to 1000`, `ws_port: 0 is not valid; use a whole number from 1 to 65535`, `lidar_objects.enabled: 'yes' is not valid; use true or false`. A mount that is not 6 numbers reads `lidar.mount: ... is not valid; use 6 numbers [x, y, z, roll, pitch, yaw] (metres and degrees)`, and a mount number outside -1000 to 1000 reads `... each of the 6 numbers must be between -1000 and 1000`. A long value is cut at 60 characters in the message. The ranges are in [Configuration](04-configuration.md); the main ones are `rate_hz` 0.1 to 1000, `ws_port` 1 to 65535 (0 is not accepted), `ui_port` 0 to 65535 (0 = no built-in UI), `lidar.max_points` 1 to 500000, `lidar.max_range` 1 to 500. What is accepted and what is refused:
- Accepted: a whole number where a decimal is wanted (`rate_hz: 10`); a whole-valued decimal where a whole number is wanted (`lidar.max_points: 8000.0`); lists as lists or ROS arrays; a flag as a real true/false or the text `true` / `false` in any case.
- Refused: a number written as text (`"8765"`, `"10"`), `1` / `0` for a flag, true/false where a number goes, NaN, infinity, text or a list where a number goes, a bare number or text where a list goes, and an empty `ws_host` or `ui_dir` (use `ui_port: 0` for no UI). Earlier versions used `float()` / `int()` / `bool()` and accepted some of these; the checks were tightened on purpose, so an old params file with a quoted number now stops the bridge.
- Topic settings (`lidar.topic`, `ego.odom_topic`, `camera.<name>.topic`, `labels.image_topic`, `labels.info_topic`) must follow the ROS topic-name rules: names of letters, digits and `_` that do not start with a digit, joined by single `/`, an optional leading `/` or `~/`, no trailing `/`. Camera names (in `cameras` and `ego.odom_camera`) use letters, digits and `_` only and do not start with a digit, so a hyphenated name such as `front-left` is refused.
- If ROS 2 itself refuses a topic name that passed these checks, the bridge stops with exit code 2 and a message such as `lidar.topic: could not subscribe to '/x': ValueError: <one-line text>`. The exception type real ROS 2 raises was not seen (stand-in in the tests).
- The exceptions to "a bad value stops the bridge" now also include the `crowns.*` settings (a bad `crowns.enabled` leaves the crowns layer off, any other bad `crowns.*` value uses its default), the `tracker.*` settings (a bad `tracker.foliage_tidy` leaves the tidy off, a bad `tracker.grey_gate` leaves the grey gate ON, a bad number uses its default) and the `lidar_objects.vehicle_evidence*` settings (a bad flag uses true, a bad `vehicle_evidence_seconds` uses 0.7). The `ground.*` settings (a bad `ground.enabled` leaves the experimental ground layer off, a bad `ground.rate_hz` uses 2.0; each with an error line), the `structures.*` settings (a bad `structures.enabled` leaves the structures layer off; a bad `structures.max_range`, `structures.min_height` or `structures.suppress` uses 40, 3.4 or true; each with an error line) and the `labels.*` settings other than `labels.enabled`. A bad value there turns the camera labels off, with an error line `camera labels are off: <setting>: ...`, and the bridge runs with LiDAR-only classes. `labels.unconfirmed` and `labels.miss_limit` fall back to `keep` and `8` with an error line (only when labels are on). A bad `labels.intrinsics` is logged as `<message> (ignored)` and the labels stay on, because it is only a fallback for a `camera_info` that never arrives. If ROS 2 refuses `labels.image_topic` or `labels.info_topic`, labels go off in the same way. See [Troubleshooting](08-troubleshooting.md).
- An empty YAML list reaches the node as nothing at all, so `cameras: []` and `zed.drop_classes: []` silently mean the defaults (to drop no ZED class, write a class name no object has).
- A value inside its range can still be physically wrong (a mount height of 5 m, for example); only the ground check in step 5b notices that.

**If the start fails half-way.** If something goes wrong after the WebSocket and UI servers were started (a setting error found later, a refused topic, or a bug), the bridge stops both servers, the camera-label thread and the node before it exits, so no port or thread is left behind (unit tests with the stub node check this; real ROS 2 was not involved). Other start-up failures: an error that is not a setting problem prints `av_viz_bridge: cannot start: unexpected <Type>: <message>  (not a setting error; details below)`, then the Python traceback, and exits with code 1. If `rclpy.init` refuses the command line, the line is `cannot start: ROS 2 refused its start-up arguments (<Type>: <message>). Check --ros-args, -p and --params-file` (exit code 2). If ROS cannot create the node, the line starts `ROS 2 could not create the node (...)` and says it is often a problem in `--params-file` or a `-p` option (exit code 2). Ctrl-C or an external shutdown during start-up exits quietly with code 130. The real exception types were not seen on real ROS 2.

**Port and address messages.** A busy `ws_port` prints `WebSocket server could not start on <host>:<port>: <operating-system text>. Is another program using port <port>? Change ws_port` (the log still has the separate `[feed] websocket server stopped: OSError(...)` line before it). A `ws_host` that is not an address of this machine prints `... ws_host '<host>' is not an address of this machine (use 0.0.0.0 for all, or 127.0.0.1 for this machine only)`. A busy `ui_port` prints `UI web server could not start on <host>:<port>: ... Is another program using port <port>? ...`. `ui_port` equal to `ws_port` is refused. With `ui_port` other than 0, a `ui_dir` that has no `index.html` gives a warning at start: `ui_dir '<dir>' has no index.html: the built-in UI on port <N> will answer 404 (the WebSocket feed is not affected). Fix ui_dir, or set ui_port: 0`. The bridge still runs.

**Part 2: first run, in two terminals (or two ssh sessions)**

Terminal A, the driver (step 2):
```
source /opt/ros/humble/setup.bash
source /opt/av_viz/ws_livox/install/setup.bash
ros2 launch /opt/av_viz/livox_mid360_pc2.launch.py
```
Terminal B, the bridge:
```
source /opt/ros/humble/setup.bash
source /opt/av_viz/ws_livox/install/setup.bash     # only needed if lidar.msg_type: custom
. /opt/av_viz/venv/bin/activate
cd /opt/av_viz/app
python -B bridge/ros2_bridge.py --ros-args --params-file /opt/av_viz/config/bridge_params.yaml
```
Run it from the project folder or give an absolute path for `--params-file`: a relative path is resolved against the current folder. Stop it with Ctrl-C.

**What the log must show.** The message text below is from the code. The lines marked (demo) are copied from demo runs; the demo's logger adds an `[info]` prefix, while ROS adds its own prefix (for example `[INFO] [time] [av_viz_bridge]:`), which could not be seen without ROS.

1. Right at start:
   ```
   WebSocket on ws://<this-host>:8765   UI: http://<this-host>:8000/?ws=auto   origin check: on (extra origins 0, extra hosts 0)
   ```
   With `ws_host: "0.0.0.0"` (or `"::"`) the log prints the literal text `<this-host>`. Replace it with the Jetson's address yourself (`hostname -I`). With another `ws_host` it prints that address instead. With a non-default `ws_port` the URL gets `&wsport=<port>` appended. With `ui_port: 0` no UI server is started and the `UI:` part is not printed. The last part says whether the Origin check is on and how many extra origins and host names you listed (`ws_origins`, `ws_hosts`); with `ws_check_origin: false` it says `origin check: OFF` and a warning line before it says that any web page can read the feed.
2. The settings line (demo, with fixed speed; yours should end `ego_source=kiss_icp`):
   ```
   lidar=/livox/lidar lidar.mount=[-0.2, 0.0, 0.6, 0.0, -0.0, 0.0] lidar_objects=True zed_cameras=[] ego_source=fixed
   ```
   (`-0.0` is only how a zero angle is printed.)
3. If kiss-icp is missing: the error line quoted in step 3.
4. On the first LiDAR frame, and then every 15 s (demo):
   ```
   ground check: 2260 ground points (95%); ground is +0.00 m from z=0 and tilted -0.0 deg (x) / -0.0 deg (y). If the car is on flat ground, lidar.mount should be [-0.2, 0.0, 0.6, -0.0, 0.0, 0.0] (x,y,z m; roll,pitch,yaw deg; yaw is not measurable here)
   ```
5. Every 5 s (demo):
   ```
   in the last 5 s: lidar=45, odom=0 | tracks=6 speed=10.0 m/s cloud processing 20 ms/frame (budget 100) clients=0
   ```
   The demo's LiDAR rate gives 44 to 46 per 5 s. On the real setup expect `lidar` near 50 (10 Hz for 5 s; an expectation from the 10 Hz driver setting, not seen) and `odom` close to `lidar` once KISS-ICP runs. `odom=0` is normal only with `ego.fixed_speed` set. `clients` is the number of open WebSocket connections (one per browser tab). With camera labels on, a `camera=N` count is added to the first part of the line.
6. Warnings that mean a fault (all from the code; each repeats at most every 30 s unless noted):
   - `no messages from 'lidar': check the Livox driver is running with xfer_format=0 (PointCloud2) and lidar.topic`
   - `no messages from 'odom': ego speed will read 0: install kiss-icp ...`
   - `point-cloud processing is close to the frame interval: set lidar_objects.enabled: false, raise ego.kiss_voxel, or take odometry from a topic (ego.odom_source: topic)`
   - `ground check: no ground plane found 2-25 m ahead. Either something blocks the view, the vehicle is not on open ground, or lidar.mount is off by more than ~10 deg / ~1 m (check which way the MID-360's +X faces)`
   - `point cloud skipped: ...` or `frame dropped: ...` (at most every 5 s): an exception inside one callback. The bridge carries on.
   - `no settings were given to this node (av_viz_bridge): running on the built-in defaults. ...` (once, at start, before the settings line): the params file did not reach the node. See "A misspelt setting name" above.

   More log lines and their causes are in [Troubleshooting](08-troubleshooting.md).

**How to open the UI from another machine**

- First check on the Jetson itself, in a third terminal: `curl -sI http://127.0.0.1:8000/ | head -1` must print a status line with `200`. If it does not, the bridge is not running or `ui_port` is not 8000. (The same request was answered `200` by the demo's UI server on a PC.) Then find the address to give the other device with `hostname -I`.
- Same network, any browser: `http://<jetson-ip>:8000/?ws=auto`. If this fails from another device but the `curl` above works, look at the firewall ([step 10](#10-security-and-exposure)) and at whether the two devices share a network. `ws=auto` makes the page connect to `ws://<the host it was loaded from>:8765`.
- If you changed `ws_port`: `http://<jetson-ip>:8000/?ws=auto&wsport=<port>`.
- Explicit form, which also works: `http://<jetson-ip>:8000/?ws=ws://<jetson-ip>:8765`.
- The address in the browser's address bar decides whether the feed accepts the page (the Origin check, [step 10](#10-security-and-exposure)). With no setting, an IP address (`http://192.168.1.20:8000/`), `localhost`, a short name without a dot (`http://jetson:8000/`) and a `.local` name (`http://jetson.local:8000/`) work. A longer name such as `http://jetson.lan:8000/` or `http://jetson.example.com:8000/` is refused until you add the name to `ws_hosts`; the pill then stays on `WAITING` and the bridge log says why ([Troubleshooting](08-troubleshooting.md#the-page-says-waiting-and-the-log-says-the-bridge-refused-a-page-origin)).
- **No `ws` in the URL means the built-in simulator**, not your LiDAR. The status pill (top right) tells you (from `app.js`): `SIM · 10 Hz` is the simulator (`STARTING` before its first frame). `WAITING ws://...` means no data has arrived yet. `LIVE · 10 Hz` is a live feed. If messages stop for over 1 s the pill shows `NO DATA`. `RECONNECTING` is shown only when the socket has closed and the last message is less than 1 s old; after that it turns to `NO DATA` while the page retries every second. For 1 s after the viewer had to drop anything from a message, the pill text starts with `DATA ERRORS · ` (for example `DATA ERRORS · LIVE · 10 Hz`). `VIEWER ERROR · see console` means a frame of the render loop threw. Both are explained in [Troubleshooting: viewer messages](08-troubleshooting.md#viewer-messages). The speed readout shows `--` while the sender's `ego.speed` is unusable.
- The page must be loaded over `http://`, not `https://`: it opens a plain `ws://` socket, which browsers block from a secure page. (Browser rule from general knowledge; the `ws://` is in `app.js`.)
- `LIVE` only means the bridge is sending. If the LiDAR dies, the bridge keeps sending but drops `points` once the last cloud is older than 0.5 s, and the grey cloud disappears while the pill stays `LIVE`. Check the log's `lidar=` count, not only the pill.
- At most 8 browser tabs get data at the same time ([step 10](#10-security-and-exposure)).

---

## 5. Calibration: `lidar.mount`

`lidar.mount: [x, y, z, roll, pitch, yaw]` in `bridge_params.yaml`. Metres, and **degrees** for the angles. The ego frame is x forward, y left, z up, origin on the ground. The sensor's pose is written in that frame. Positive pitch tilts the sensor's front (its x axis) **down** (from the rotation matrix `rot_rpy` in `bridge_core.py`).

**The numbers are guesses, so treat them as a starting point.** The shipped default is `[-0.20, 0.0, 0.60, 0.0, 0.0, 0.0]`: origin on the ground under the camera, LiDAR 0.20 m behind it and 0.60 m up. Write every number as a decimal (`0.0`, not `0`): ROS 2 rejects a list that mixes whole and decimal numbers (stated in `bridge_params.yaml` and the README; not run against real ROS). The ground-check line prints a list that is always all decimals.

**5a. Origin and vehicle size (tape measure)**

- The UI draws the ego vehicle (the project owner's go-kart) centred on the origin, and the bridge deletes the vehicle's own LiDAR returns inside a rectangle centred on the same origin: `ego.length + 0.3` m long and `ego.width + 0.3` m wide, below 2 m height. If the camera is not at the centre of the vehicle, add its distance ahead of the centre to **every** x in the file (`lidar.mount`, `labels.mount`, `camera.*.mount`), so the origin sits at the vehicle's centre. Why, and what goes wrong otherwise, is in [Overview: the origin/footprint trap](00-overview.md#coordinate-frames-and-units). Set `ego.length` and `ego.width` to the real vehicle (defaults 4.7 and 1.95). The viewer draws the project owner's go-kart (`models/gokart.glb`) at its true size, 1.653 x 1.295 m, whatever these say, and measures the lead-gap label from the drawn kart's nose (0.827 m ahead of the centre) whatever length is sent, so the 4.7 default does not misplace the label. For the go-kart still set them to about 1.65 and 1.3: that shrinks the self-return box to the kart (it changes which returns the detector sees, so the project's defaults are unchanged).
- Measure the LiDAR's x and y from the origin with a tape. Enter them.

**5b. Height, pitch and roll: the ground check** [DONE-UNTESTED-ON-HARDWARE]

1. Park on **flat, open ground**. The check fits a plane (RANSAC, then a least-squares refinement) to points 2 to 25 m ahead and within 8 m left and right of the car, using only the **latest single frame** each time, after the cloud has been thinned to `lidar.max_points`. Points lower than 1 m below the ego origin are already removed earlier (`to_ego`), so a mount whose height is wrong by much more than 1 m cannot be found. The window needs at least 200 points and the plane at least 100 points within 5 cm of it, otherwise `no ground plane found`.
2. Start the bridge. A `ground check:` line appears on the first frame and then every `lidar.ground_check_period` seconds (15; `0` turns it off).
3. The lines change a little from frame to frame. Wait for at least five (about 60 s) and use the middle value. In the demo the suggested height alternated between 0.599, 0.6 and 0.601.
4. Copy the list at the end of the line (after `lidar.mount should be`) into `lidar.mount`. **Do not compute from the numbers before it.** The README explains why: they describe the ground as seen with your *current* mount, not the new mount. Only height, roll and pitch change. x, y and yaw stay as you entered them.
5. Stop the bridge (Ctrl-C in terminal B, or `sudo systemctl stop av-bridge` once step 8 is in place), edit `/opt/av_viz/config/bridge_params.yaml`, start it again (the same command, or `sudo systemctl restart av-bridge`). The mount is read only at start. Keep every number in the list a decimal.
6. The next lines should say the ground is about `+0.00 m` from z=0 and tilted about `0 deg`, and suggest the list you just entered. If the suggestion still moves by more than about 0.02 m or 0.5 degrees, repeat once.

What was checked in simulation (a sweep with the project's `lidar_sim.py`, empty flat ground, 5 to 10 frames per case, believed mount `[-0.2, 0, 0.6, 0, 0, 0]`, the same chain the bridge uses). The table is in [LiDAR bridge, section 6](02-bridge-lidar.md#6-the-periodic-ground-check). In short:

- Pitch: found from 3 degrees nose-up to about 15 to 17 degrees nose-down. Not found nose-up from 4 degrees, and not nose-down from 18 degrees. Treat the working range as a few degrees uncertain either way.
- Height: found for a true height of 0.2 m to 1.4 m (believed 0.6 m); at 1.5 m only 1 frame in 5; not at 1.6 m and above or at 0.0 m.
- Roll: found for -15 to +15 degrees. In every found case the suggested value equalled the true one.
- A starting guess nearer the truth helps: with the true pitch at +20 and the believed pitch at +5, the ground was found in 10 of 10 frames.

If you get `no ground plane found`, the tilt or the height is probably further out than that. Put a different starting guess into the file (for example pitch 5.0 or -5.0, whichever is nearer your estimate of how the unit is tilted) and try again. Also look for something blocking the view ahead.

A fact that matters for the ground view: the simulator's MID-360 sees from -7 to +52 degrees vertically (`lidar_sim.py`; this is the figure it uses, not checked against Livox's datasheet). With the sensor 0.6 m up and level, the lowest beam reaches the ground about 4.9 m away (0.6 / tan 7 degrees). Nothing nearer than that is ground you can see. Objects nearer than that are seen only from their upper parts.

The ground check measures the height of the sensor's own coordinate origin above the ground, which is not necessarily the bottom of its case. If a tape measure to the case disagrees by a few centimetres, trust the ground check (the offset inside the case is in the Livox manual, which was not checked).

**5c. Forward offset (x), sideways offset (y) and yaw: by hand** [NOT-DONE] (there is no tool for this; the procedure is manual)

The ground check cannot measure these. The procedure below was derived from the code's rotation and offset maths. The maths was checked numerically in simulation (a point rotated by a wrong yaw gives back the true yaw with the formula below), not with a real LiDAR.

First, **which way the MID-360 faces.** Its +X direction is marked only in a figure in the Livox manual (README). Stand about 5 m directly in front of the vehicle. If the point cluster that is you appears behind or beside the car in the UI, change the yaw by 180 or by plus or minus 90 degrees.

Then fine-tune. You need a way to read object positions. The UI shows no scale, so read the numbers from the feed. This snippet prints speed, the median height of the ground points and every object. It was run against the demo (with the port changed) and works; for the real bridge it needs only the address:
```
python3 - <<'EOF'
import asyncio, json, statistics, websockets

async def main():
    async with websockets.connect("ws://127.0.0.1:8765") as ws:
        for _ in range(30):                      # about 3 s at 10 Hz
            m = json.loads(await ws.recv())
    pts = m.get("points", [])
    xs, ys, zs = pts[0::3], pts[1::3], pts[2::3]
    flat = [z for x, y, z in zip(xs, ys, zs) if 6 < x < 20 and abs(y) < 3 and z < 0.3]
    print("speed %.2f m/s, %d points" % (m["ego"]["speed"], len(xs)))
    if flat:
        print("ground z (median of %d points 6-20 m ahead, |y|<3, z<0.3): %.3f m" % (len(flat), statistics.median(flat)))
    for o in m["objects"]:
        print(o["id"], o["cls"], "x=%.2f y=%.2f l=%.1f w=%.1f h=%.1f vx=%.1f vy=%.1f" % (o["x"], o["y"], o["l"], o["w"], o["h"], o["vx"], o["vy"]))

asyncio.run(main())
EOF
```
Run it on the Jetson with the venv active. (`vx` and `vy` are over-ground velocities in ego axes, so a parked car reads about 0.)

- **Yaw.** Put a person on the vehicle's centre line, 10 m ahead (tape and a straight line on the ground). Read their `x` and `y`. If `y` is not near 0:
  ```
  new yaw (degrees) = old yaw - atan2(y, x) in degrees
  ```
  In a numerical check (true yaw 7 degrees, entered 2 degrees) this gave 7.10 at 10 m and 7.05 at 20 m. After the change, `y` should be near 0. If it is worse, undo the change and re-measure: the error may be an x offset or a measuring mistake, not yaw. Check again at 20 m: a yaw error grows with distance, an offset does not.
- **Forward offset x.** With the yaw right, put the person at a measured distance from the origin (for example 10 m). A shift of the whole mount shifts every object by the same amount: if the feed says `x = 10.5` and the tape says 10.0, **subtract** 0.5 from the mount's x. A person's box centre is about 0.1 to 0.2 m behind what you measured to their front: allow about 0.3 m of uncertainty. A car-sized box is completed to the car's typical size (4.6 m long for a `car`, `lidar_objects.py`), so for a car compare `x - l/2` (near face) instead of the centre.
- **Sideways offset y** works the same way: put the person at a measured sideways distance (left is positive) and subtract the difference between the feed's `y` and your tape value from the mount's y. Fix yaw first.

Speed also depends on the yaw ([step 6](#6-odometry-and-ego-speed-which-to-start-with)): if driving forward reads a negative speed, the yaw is 180 degrees out.

---

## 6. Odometry and ego speed: which to start with

The bridge needs the vehicle's own speed to tell parked objects from moving ones and to draw the speed readout and path arc. Pick one source in `ego.odom_source`:

| Source | Setting | Status | Needs |
|---|---|---|---|
| KISS-ICP [DONE-UNTESTED-ON-HARDWARE] | `kiss_icp` (default) | simulation only | `pip install "kiss-icp>=1.3.0"` in the venv. Uses only the LiDAR (no IMU). It can drift when the scene is empty (an open field). |
| Odometry topic [DONE-UNTESTED-ON-HARDWARE] | `topic`, with `ego.odom_topic`, `ego.odom_frame` | stub tests only | Another node that publishes `nav_msgs/Odometry`, for example FAST-LIO (needs CustomMsg, a stationary start and has a GPL-2.0 licence: the README says check it works for you). |
| Fixed speed [DONE-TESTED] | `ego.fixed_speed: <m/s>` (any value 0 or more) | demo default | Nothing. Overrides everything. Yaw rate is 0 and the path arc is straight. The bridge cannot read the vehicle's real speed. |

**Start with `kiss_icp`.** It is the default, needs nothing else on the vehicle and the bridge already expects it. If the kiss-icp install fails or you want to calibrate first, set `ego.fixed_speed: 0.0` while parked, then set it back to `-1.0` (any negative value means "measure it").

Spelling matters: `ego.odom_source` must be `kiss_icp` or `topic` (case and surrounding spaces are forgiven). Any other text (for example `kiss-icp`) stops the bridge at start with `av_viz_bridge: cannot start: ego.odom_source: 'kiss-icp' is not valid; use one of: kiss_icp, topic` and exit code 2 (covered by a unit test with the stub node). The same check covers `ego.odom_frame`, `lidar.msg_type` and `zed.velocity_source`.

Speed is the forward part of the pose change between scans, divided by the time between them, smoothed (each new value has a weight of 0.35), and it falls back to 0 if no pose arrived for 1 s. A negative value means reversing. The pose change is rotated by `lidar.mount`, so a wrong yaw gives a wrong or negative speed. A sample is rejected (warning `odometry sample rejected ...`) if it is not finite, out of order, implies more than 60 m/s, or a yaw rate above 3 rad/s (`EgoEstimator` in `bridge_core.py`).

What the README reports for KISS-ICP (ad hoc runs on a simulated MID-360, not repeated and not part of the tests): within 0.02 m/s going straight and about 0.6 m/s low in curves. **Nothing is known about real data.** Details: [LiDAR bridge](02-bridge-lidar.md).

---

## 7. Optional: camera labels

Full details are in [Camera labels](03-camera-labels.md). The steps in short:

1. In the venv: `pip install "numpy<2" onnxruntime` (CPU; the README says it always works). GPU builds are in the README and the camera document and are **not verified**. From the draft author's PyPI reading (not re-checked later), there is a cp310 aarch64 onnxruntime wheel up to 1.23.2 and none after it, so pip picks 1.23.2 on its own.
2. Download the model, from `/opt/av_viz/app`: `python -B bridge/fetch_detector.py --dest /opt/av_viz/models` (it needs only the standard library, so any Python 3 will do; it creates the folder; YOLOX-Tiny, checked against a pinned SHA-256; needs internet; `--help` was run and lists `--model {nano,s,tiny}` and `--dest`). Without `--dest` the file goes to `bridge/detector_models/`, which is where `labels.model` looks by default; a model outside the project folder survives updates. Options: `--model s` or `--model nano`. (Do not confuse `/opt/av_viz/models` with the project's own `models/` folder, which holds the UI's 3D models.)
3. Start the ZED node: `ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zedxonegs`. The draft author found `zedxonegs` to be a valid `camera_model` in the wrapper's launch file (not re-checked). The topic names the bridge uses (`/zed/zed_node/rgb/color/rect/image` and `.../camera_info`) are the defaults in the code and the README, not seen on a camera: check `ros2 topic list | grep rect`.
4. In `/opt/av_viz/config/bridge_params.yaml` (remove the `#` where a line is commented out): `labels.enabled: true`, `labels.model: /opt/av_viz/models/yolox_tiny.onnx`, and a measured `labels.mount`.
5. Restart. The log must show lines like these (copied from a fake-camera demo run, where the model was a stand-in named `stand_in.onnx`):
   ```
   camera labels: model=yolox_tiny.onnx provider=auto mount=[0.0, 0.0, 0.6, 0.0, -0.0, 0.0] unconfirmed=keep (the model loads in the background)
   camera detector ready: onnxruntime providers [...], input 416 px (if this says only CPUExecutionProvider the GPU is not used)
   camera intrinsics: 960x600 fx=480 fy=480 cx=480 cy=300 (horizontal field of view 90 deg)
   camera labels: 36 frames, detector 33 ms, avg per frame: 3.8 detections, 3.2 LiDAR objects in view, 1.8 matched, 0.5 clearly visible but undetected (frames skipped while busy: 0)
   ```
   The `unconfirmed=` value will be `keep` (the real default); the demo uses `unknown`.
6. Calibrate the camera mount after the LiDAR mount is right: the bridge prints `camera mount check: ...` lines with suggested `labels.mount` values (only when the correction is over 1 degree, at most once a minute). Treat the camera as optional: if anything is wrong with it, the bridge logs why and carries on with LiDAR classes only.

---

## 8. Running it at boot: systemd

**Template, not tested on a Jetson.** Nothing in this step is in the project. It is built from how the code starts and stops.

**How the bridge exits** (read from `ros2_bridge.py`):

- SIGINT (Ctrl-C): the code catches `KeyboardInterrupt` and `ExternalShutdownException`, then stops the web servers, stops the detector thread, destroys the node and shuts rclpy down. Exit code 0 is expected. This could not be run against real rclpy.
- SIGTERM: not handled in the project's code. Whether Humble's rclpy handles it was not verified. If it does not, the process just ends. The bridge itself writes no files except the optional TensorRT engine cache (ROS's own logging may write under `~/.ros/log`: upstream behaviour, not checked).
- Start-up failures end the process with a non-zero exit code. Setting problems print one line, `av_viz_bridge: cannot start: <reason>`, and exit with code 2: a value of the wrong kind or outside its range (`rate_hz: 'fast' is not valid; use a number from 0.1 to 1000`, `ws_port: 0 is not valid; use a whole number from 1 to 65535`; see step 4), a bad topic or camera name, a mount that is not 6 numbers, the WebSocket port or `ui_port` already in use, a `ws_host` that is not an address of this machine, `ui_port` equal to `ws_port` unless it is 0 (`ui_port and ws_port are both N: they need different ports (ui_port: 0 = no built-in UI)`), `websockets` missing, a mistyped `ego.odom_source`, `ego.odom_frame`, `lidar.msg_type` or `zed.velocity_source`, a `strict_settings` that is not true or false, ROS 2 refusing its start-up arguments or the node (a problem in `--params-file`, `-p` or `--ros-args`), ROS 2 refusing a topic name (`lidar.topic: could not subscribe to ...`), and (only with `strict_settings: true`) an unknown setting name or a rclpy that cannot list the given settings. Without `strict_settings` those two are only logged. Exit code 1 means something that is not a setting problem, such as a bug: the line is `av_viz_bridge: cannot start: unexpected <Type>: <message>  (not a setting error; details below)` and a Python traceback follows. Ctrl-C or a shutdown request during start-up exits quietly with code 130. ROS not sourced still ends with a `ModuleNotFoundError` traceback at import time. After a failed start the servers, the label thread and the node are shut down first (step 4). The one-line exit path (message and exit code 2) and the exit code 1 path are checked with the stub node by tests that run `main()`; the exception types real ROS 2 raises were not seen.
- Failures while running (one bad message, one bad frame) are caught inside each callback and only logged, so the bridge does not exit for them.

So: use `KillSignal=SIGINT` (the path the code handles), `TimeoutStopSec` as a safety net, and `Restart=always` with a start limit so a permanent config error does not loop forever. The units use `After=network.target` and not `network-online.target`: with the LiDAR cable unplugged `network-online` can wait a long time.

**Files** (save them as named; replace `YOURUSER` with the Linux user that owns `/opt/av_viz`; nothing else here is personal):

`/opt/av_viz/run_livox.sh`
```bash
#!/bin/bash
# TEMPLATE, not tested on a Jetson.
HOST_IP=192.168.1.5     # the Jetson's address on the LiDAR port: the same value as in MID360_config.json
# Do not add 'set -u': ROS setup scripts break under it.
for i in $(seq 1 60); do                      # wait for the LiDAR port to get its fixed address
  ip -4 -o addr show | grep -q " ${HOST_IP}/" && break
  sleep 1
done
ip -4 -o addr show | grep -q " ${HOST_IP}/" || { echo "address ${HOST_IP} is not up, giving up"; exit 1; }
source /opt/ros/humble/setup.bash
source /opt/av_viz/ws_livox/install/setup.bash
exec ros2 launch /opt/av_viz/livox_mid360_pc2.launch.py
```

`/opt/av_viz/run_bridge.sh`
```bash
#!/bin/bash
# TEMPLATE, not tested on a Jetson.
source /opt/ros/humble/setup.bash
source /opt/av_viz/ws_livox/install/setup.bash     # needed only for lidar.msg_type: custom; harmless otherwise
exec /opt/av_viz/venv/bin/python -B /opt/av_viz/app/bridge/ros2_bridge.py \
     --ros-args --params-file /opt/av_viz/config/bridge_params.yaml
```
(The `grep` pattern was checked on a sample `ip -4 -o addr show` line. The rest is untested.)

`/etc/systemd/system/av-livox.service`
```ini
[Unit]
Description=Livox MID-360 ROS 2 driver (template, not tested on a Jetson)
After=network.target
StartLimitIntervalSec=300
StartLimitBurst=10

[Service]
Type=simple
User=YOURUSER
ExecStart=/opt/av_viz/run_livox.sh
Restart=always
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=15
Environment=PYTHONUNBUFFERED=1
Environment=RCUTILS_COLORIZED_OUTPUT=0

[Install]
WantedBy=multi-user.target
```

`/etc/systemd/system/av-bridge.service`
```ini
[Unit]
Description=AV visualiser ROS 2 bridge (template, not tested on a Jetson)
After=network.target av-livox.service
Wants=av-livox.service
StartLimitIntervalSec=300
StartLimitBurst=10

[Service]
Type=simple
User=YOURUSER
WorkingDirectory=/opt/av_viz/app
ExecStart=/opt/av_viz/run_bridge.sh
Restart=always
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=15
Environment=PYTHONUNBUFFERED=1
Environment=RCUTILS_COLORIZED_OUTPUT=0

[Install]
WantedBy=multi-user.target
```
`Wants=` (not `Requires=`) because the bridge starts and runs fine without the driver (it only warns `no messages from 'lidar'`), so a driver restart should not restart the bridge. `RCUTILS_COLORIZED_OUTPUT=0` is a standard ROS 2 environment variable that keeps colour codes out of the journal (not checked here). `PYTHONUNBUFFERED=1` is standard Python.

If you also run the ZED node (camera labels), give it a third unit of the same shape, started before the bridge. It is not written here: its launch arguments are the wrapper's.

**Before you install:** stop the manual runs from step 4 (Ctrl-C in terminals A and B). If the bridge from terminal B is still running, the service's bridge cannot bind port 8765 and exits with `av_viz_bridge: cannot start: WebSocket server could not start ...` (exit code 2); a second driver would compete with the first for the LiDAR's UDP ports. Also check that `/opt/av_viz/run_livox.sh`, `/opt/av_viz/run_bridge.sh`, `/opt/av_viz/livox_mid360_pc2.launch.py` and `/opt/av_viz/config/bridge_params.yaml` exist, because the units name them and systemd only reports a missing file after it tries to start.

**Install and watch the logs** (run from the folder where you saved the two `.service` files)
```
sed -i "s/YOURUSER/$USER/" av-livox.service av-bridge.service     # or edit the User= lines by hand
chmod +x /opt/av_viz/run_livox.sh /opt/av_viz/run_bridge.sh
sudo cp av-livox.service av-bridge.service /etc/systemd/system/
systemd-analyze verify /etc/systemd/system/av-livox.service /etc/systemd/system/av-bridge.service     # prints nothing if the files are fine
sudo systemctl daemon-reload
sudo systemctl enable --now av-livox.service av-bridge.service
journalctl -u av-bridge -f          # the 5-second status lines should scroll here
journalctl -u av-livox -f
```
Test it by rebooting and checking the acceptance list ([step 13](#13-acceptance-checklist)) without touching anything. Also test the failure path once: stop the driver (`sudo systemctl stop av-livox`) and check that the bridge warns `no messages from 'lidar'` and the UI cloud disappears; start it again and the cloud should return without restarting the bridge (DDS reconnects: standard behaviour, not tested here).

---

## 9. Display options

**A. Laptop, tablet or phone browser** (the simplest, and the one the project was built for): open `http://<jetson-ip>:8000/?ws=auto` ([step 4](#4-copy-the-project-and-make-the-first-run)). Keys (from `app.js`): drag orbits, wheel zooms, `V` cycles the views, `P` toggles the point cloud, `U` switches km/h and mph, double-click resets the view. Each open tab is one of the 8 connections. A phone has no keyboard, so no `V`, `P` or `U`. More in [Viewer](01-viewer.md).

Bandwidth: in the demo each message was about 112 to 126 KB (about 7k points at the default `lidar.max_points: 8000`, after voxel thinning), 9 to 10 messages a second. That is about 1.2 MB/s, roughly 10 Mbit/s **per viewer** (figures in [Overview](00-overview.md#main-path-lidar-to-browser)). Wi-Fi is fine for one viewer; lower `lidar.max_points` (points are nearly all of the message) if several share a weak link.

**B. A screen attached to the Jetson, Chromium in kiosk mode** [NOT-DONE] (not a project feature; the template below is untested)

Set `ws_host: "127.0.0.1"` if this is the only display ([step 10](#10-security-and-exposure)). The command line (Chromium flags are standard; not run on a Jetson; on Ubuntu 22.04 `chromium-browser` may be a snap, which was not checked):
```
chromium-browser --kiosk --noerrdialogs --disable-infobars --user-data-dir=$HOME/.config/av-kiosk "http://127.0.0.1:8000/?ws=auto"
```
Use `127.0.0.1` in the URL, not `localhost`: the bridge binds IPv4 only when `ws_host` is `127.0.0.1` (`FeedServer` uses an IPv6 server only when the host contains a colon), and `localhost` can resolve to IPv6 first.

Chromium shows an error page and **does not retry** if the server is not up yet when it starts, so a start-up script should wait. `/opt/av_viz/run_kiosk.sh`:
```bash
#!/bin/bash
until curl -sf -o /dev/null http://127.0.0.1:8000/; do sleep 1; done
exec chromium-browser --kiosk --noerrdialogs --disable-infobars --user-data-dir="$HOME/.config/av-kiosk" "http://127.0.0.1:8000/?ws=auto"
```
Make it executable (`chmod +x /opt/av_viz/run_kiosk.sh`; the install block in step 8 does not cover this file) and test it by hand from a terminal inside the desktop session before relying on autostart. Start it from the desktop session, not from systemd (it needs the display). For example `~/.config/autostart/av-kiosk.desktop` (standard desktop autostart, untested):
```ini
[Desktop Entry]
Type=Application
Name=AV kiosk
Exec=/opt/av_viz/run_kiosk.sh
```
Also turn off screen blanking in the desktop's power settings.

**What the UI needs from the browser**

- WebGL. The page creates a `THREE.WebGLRenderer` (three.js r160, from `vendor/`; the revision string `"160"` is in `three.module.min.js`) with antialiasing, and caps the pixel ratio at 2. If the browser has WebGL disabled or no GPU acceleration, you get a black page or a slideshow. In Chromium open `chrome://gpu` to see what it uses.
- ES modules and import maps (`index.html` uses `<script type="importmap">`). Browsers from the last few years have both; which versions exactly was not checked.
- A plain `http://` page (see step 4).
- The page was loaded in headless Chrome on a PC with software rendering by the draft author: it drew the scene and the HUD, so the page itself renders where WebGL exists. That screenshot was taken before the feed connected (status `WAITING`), and was not repeated later. [Viewer](01-viewer.md) reports a separate headless Edge run in which synthetic messages sent through a stub socket were drawn. Later, during the viewer input-check work, the bridge demo was opened in headless Chrome (Windows, software WebGL) once: the pill read `LIVE · 9 Hz`, 0 bad values were counted, 5 objects and 7573 points were drawn and the console had no errors. That is the only time data from the bridge's WebSocket was seen in a browser; it was not repeated, and it was not on a Jetson. WebGL on the Jetson's own GPU is not tested.

---

## 10. Security and exposure

**What the code does** (read in `feed_server.py` and `ros2_bridge.py`, and probed on a running demo on 127.0.0.1):

- With `ws_host: "0.0.0.0"` (the shipped value), **both** the WebSocket (port 8765) and the UI web server (port 8000) listen on every IPv4 interface. There is no password, login or encryption. Anyone who can reach those ports can watch the feed (your surroundings as a point cloud with tracked objects). `ws_host: "::"` makes both servers listen on IPv6 instead (not tested).
- Clients cannot change anything: the server ignores whatever they send. A message longer than 4096 bytes makes the server close that connection (probed: close code 1009).
- **Files served** (every other path returned 404; the probe was made before `sanitize.js` existed, so it did not include `/sanitize.js`; the unit test `test_server.py` now checks that it is served, 200): `/`, `/index.html`, `/app.js`, `/sim.js`, `/sanitize.js`, and any file under `/vendor/` and `/models/` (including their licence files and `models/Textures/`; no listings; `..` and backslashes are refused). Refused: `/bridge/ros2_bridge.py`, `/bridge/bridge_params.yaml`, `/README.md`, `/CREDITS.md`, `/feed_example.py`, `/docs/...`, `/vendor/`, `/vendor`, `/models/` and `/models/Textures/` as folders, and the `/vendor/../app.js`, `%2e%2e` and `..%5c` traversal forms that were tried. `GET` and `HEAD` work; `POST`, `PUT` and `OPTIONS` returned 501. Every response carries `Cache-Control: no-store`.
- **At most 8 WebSocket connections.** Ten were opened: 8 got data and the other 2 were closed at once with code 1013 ("too many viewers"). The page of a refused viewer keeps showing `WAITING` and retries every second until a slot frees. The 8-limit counts WebSocket connections only; the UI files have no limit. The cap is the `max_clients` argument of `FeedServer`; the bridge does not pass it, so it is not a ROS parameter.
- **History: there used to be no Origin check.** The first version of the server did not check the page's origin (no `origins` option was passed to `websockets.serve`). On a running demo on 127.0.0.1, a connection that sent an `Origin: http://evil.example` header was accepted and received frames. So any web page opened in a browser that could reach the Jetson could connect to `ws://<jetson>:8765` and read the feed. The feed is read-only, but it is a data leak on an untrusted network. The check described next replaces that behaviour. The evidence for the new behaviour is the tests in `bridge/tests/test_server.py` and `bridge/tests/test_node.py` (see [Testing](07-testing.md)); the old probe was not repeated with a browser.
- A viewer that reads too slowly is skipped for that frame, not queued, so one slow tablet does not stall the others.

**The Origin check** (settings `ws_check_origin`, `ws_origins`, `ws_hosts`; on by default)

*What it protects against.* A browser lets any web page open a WebSocket to any address the PC can reach, including the Jetson's, and the page does not have to come from you. This is called cross-site WebSocket hijacking. Without a check, a page you open on the vehicle network (or a page on the internet, opened on a PC that can reach the Jetson) could read the feed through your browser. A variant is DNS rebinding: the attacker's own host name, for example `evil.example`, is made to point at the Jetson's address. The bridge now reads the `Origin` header that a browser always adds to a WebSocket request, and the `Host` header. If the page is not one of the expected ones, the connection is closed at once with code 1008 and the reason `origin not allowed`, before the bridge sends anything (not even the last frame).

*What it does not protect against.*
- It is not a login. A script or any other program that is not a browser sends no `Origin` header (or one it makes up) and still connects and reads the feed. Anyone on the network who can reach port 8765 can do that.
- `ws_host` still defaults to `0.0.0.0`, so the network exposure is the same as before. The UI files on port 8000 are public too, as before.
- The check compares the host, not the port. Another web app on the bridge's own address (any other port) can read the feed, and so can another web app on the viewer's own machine (`localhost`, any port).
- The DNS-rebinding defence is complete against an attacker on the internet, but not against an attacker on the same local network who also steers the victim's browser. A host name is accepted (rule 6 in [LiDAR bridge, section 12](02-bridge-lidar.md)) when it is an IP address, `localhost`, a name without a dot (like `jetson`), or a name ending in `.local` or `.localhost`. A person on the same network who can answer name lookups (mDNS, LLMNR or NetBIOS) can make a victim's browser use such a name (`evil.local`, `evil`) and then point it at the bridge, and the check accepts it.
- Anything you list in `ws_origins` or `ws_hosts` is trusted completely.
- There is no encryption (no TLS); the feed travels as plain text.
- The bridge's own log cap (below) is not the only log output. The `websockets` library itself answers a handshake that carries two `Origin` headers with HTTP 400 before the check runs (all versions tested), and on versions 14 and 15 it prints a traceback to the log for each such request; the cap of 20 lines does not cover that.
- The log function runs on the WebSocket server's event-loop thread. If you start `feed_server.py` yourself with `log=print` and never read the output pipe, a full pipe can stall the server. The ROS node's logger does not block.

*What happens with no setting* (the usual setups):

| Page opened from (address bar) | Result | Why |
|---|---|---|
| The bridge's own UI by IP address, `http://192.168.1.20:8000/?ws=auto` | allowed | the page's host is the host it asked the feed from, and an IP address is accepted |
| The bridge's own UI by a short name, `http://jetson:8000/?ws=auto`, or a `.local` name, `http://jetson.local:8000/?ws=auto` | allowed | same, and a name without a dot or ending in `.local` is accepted |
| The viewer on the Jetson itself, `http://127.0.0.1:8000/?ws=auto`, or through an SSH tunnel (item 3 of the recommendations below) | allowed | a page from `localhost`, `127.x.x.x` or `::1` is always allowed (a page on another machine cannot have such an origin) |
| The viewer opened from the PC's own static server, `http://localhost:8000/?ws=ws://192.168.1.20:8765` | allowed | the loopback rule |
| The bridge's own UI by a longer name, `http://jetson.lan:8000/?ws=auto` or `http://jetson.example.com:8000/?ws=auto` | **refused** | a name with dots that is not `.local` could be an attacker's name pointed at the Jetson. Add it to `ws_hosts` |
| A viewer page served from another machine or a public host name, for example `http://192.168.1.50:3000/` | **refused** | its origin is not the host it connects to and not loopback. Add it to `ws_origins` |
| A `file://` copy of `index.html` (the browser sends `Origin: null`) | **refused** | `null` is also what sandboxed frames and some redirects send, so allowing it would let in every such page. See the warning below |
| Any other web page, on the internet or the LAN | **refused** | |
| A script or a `websockets` client, anything that sends no `Origin` header | allowed | not a web page. See "What it does not protect against" |

**The first problem most people will meet: a host name with a domain suffix is refused until you list it.** Home and office routers often give names such as `jetson.lan` or `pc.fritz.box`, and a company network gives names such as `jetson.example.com`. If you open the viewer by such a name (`http://jetson.lan:8000/?ws=auto`), the page loads but the pill stays on `WAITING` and the log shows a refusal. Add the name to `ws_hosts` (`ws_hosts: ["jetson.lan"]`) and restart the bridge, or open the page by IP address, a short name (`jetson`) or a `.local` name.

*The three settings* (in `bridge_params.yaml`, under `ros__parameters`; every one is read once at start):

```
ws_check_origin: true                          # false = no check at all (not recommended)
ws_origins: ["http://192.168.1.50:3000"]       # more pages that may read the feed: full origins, scheme://host:port, no path
ws_hosts: ["jetson.lan"]                       # more host names the bridge's own page may be opened by (names only: no scheme, no port)
```

- `ws_origins` entries must be full origins as the browser writes them: `http://192.168.1.50:3000`. The port 80 of `http` and the port 443 of `https` may be left out; capitals and a trailing dot in the host do not matter. A bare name without `http://` does not match anything and is reported in the log.
- `ws_hosts` entries are host names written as in the address bar, without `http://` and without a port. It is the right setting when the page is the bridge's own (`http://<name>:8000/?ws=auto`) and only the name is unusual. `ws_origins` is the right one when the page comes from somewhere else.
- **Do not put `"null"` in `ws_origins`.** It is accepted, but it lets in every `file://` page, every sandboxed frame and some redirected pages, from any site. The bridge logs a warning when it sees it.
- An entry or a value that is not valid is **reported** in the log as an error that names the setting, and skipped. A bad `ws_check_origin` (anything but `true` or `false`) leaves the check **on**. None of this stops the bridge or turns the check off.
- If you change a setting, restart the bridge.

*How to read a refusal.* The bridge logs one line for each different refused page, but only for the first 20 different ones, so that a hostile page cannot flood the log:

```
[feed] refused a WebSocket connection (Origin 'http://192.168.1.50:3000', Host '192.168.1.20:8765': if this page is yours, add the page's origin 'http://192.168.1.50:3000' to ws_origins). ws_check_origin: false turns the check off (unsafe)
[feed] refused a WebSocket connection (Origin 'http://jetson.lan:8000', Host 'jetson.lan:8765': if this name is yours, add the host name 'jetson.lan' to ws_hosts). ws_check_origin: false turns the check off (unsafe)
```

The first example is a page from another machine; the second is the bridge's own page opened by a name the check does not know. The line names the setting to add. After 20 different refusals the bridge writes ONE more line, `[feed] more different refused connections than the log shows (only the first 20 are logged). If a page of yours is refused, add its origin to ws_origins, or the host name it was opened by to ws_hosts`, and then nothing more (a hostile page could use up the 20 lines with made-up origins, which is why that line exists). The counter `FeedServer.refused` keeps counting every refusal. In the viewer the pill keeps saying `WAITING ws://...` (or `RECONNECTING` / `NO DATA` if it had data before): the browser opens the connection, the bridge closes it at once with code 1008, and the page tries again every second. The matching entry is in [Troubleshooting](08-troubleshooting.md#the-page-says-waiting-and-the-log-says-the-bridge-refused-a-page-origin). A refused connection does not take one of the 8 viewer slots.

*Switching it off.* `ws_check_origin: false` removes the check completely, as in the first version. The bridge then logs a line at start (at the log's error level, like every message of the feed server: `ws_check_origin is false, so any web page opened in a browser that can reach this machine can read the live feed`) and the start-up line ends with `origin check: OFF`. Do this only for a quick test to find out whether the check is what blocks your viewer, or on a network where no other browser can reach the Jetson. Fixing the page's entry in `ws_origins` or `ws_hosts` is the better answer.

*One more case.* With the `websockets` versions the project supports (9 to 15), the bridge reads the request headers in the way each version offers. If it cannot read them at all, it **refuses every connection** (fail closed) and logs once that this `websockets` version does not let it read the headers; `ws_check_origin: false` then turns the check off. The project's own tests ran version 15.0.1 only. In a review harness that is not part of the project, versions 10.4, 12.0, 13.1, 14.2 and 15.0.1 passed 20 real handshake cases each; version 9 was tested only with a fake object that stands in for its connection (see [Testing](07-testing.md)).

*What was and was not tested.* The tests (`bridge/tests/test_server.py`, `bridge/tests/test_node.py`) cover the rules with a table of origins and attack strings, a real `FeedServer` with real handshakes (a refused client receives no frame, an allowed one gets the cached and the live frames), and the settings and their bad values. They ran on a Windows PC with no ROS. The code's author also made one check by hand, which is not an automated test: on Windows with headless Chrome and `websockets` 15.0.1, the viewer served by `FeedServer` at `http://127.0.0.1` showed LIVE at about 9 Hz; a test page opened from a LAN address, from another LAN interface and from the machine name, connecting to `ws://127.0.0.1:<port>`, saw `open`, then a close with code 1008 (`origin not allowed`) and no message; the same page opened from `http://localhost` and `http://127.0.0.1` received messages. Not tried: a real DNS-rebinding setup, a Jetson, real ROS 2, and (apart from the review harness named above) any `websockets` version except 15.0.1.

**Recommendations**

1. Put the Jetson and the viewers on a **private network** you control (the vehicle's own Wi-Fi with a good password, or a cable). Do not forward 8000 or 8765 through a router to the internet.
2. For a single display on the Jetson itself, set `ws_host: "127.0.0.1"`. This binds **both** servers to the Jetson only (the UI server is bound to the same host in `FeedServer.start`).
3. To watch from a PC while keeping everything local: `ws_host: "127.0.0.1"` and an SSH tunnel from the PC. This follows from the code (the page derives the socket address from the host it was loaded from) but a tunnel was not tested:
   ```
   ssh -L 8000:127.0.0.1:8000 -L 8765:127.0.0.1:8765 YOURUSER@<jetson-ip>
   # then on the PC:  http://127.0.0.1:8000/?ws=auto
   ```
4. Firewall (ufw example, **untested, and it is not known whether ufw is installed on JetPack 6**). Do the SSH rule first or you lock yourself out. The LiDAR's data comes **to** the Jetson over UDP: if you block inbound traffic, you must allow it from the LiDAR, using the host ports from `MID360_config.json`:
   ```
   sudo ufw allow ssh
   sudo ufw allow from 192.168.1.1XX to any port 56101,56201,56301,56401,56501 proto udp   # the LiDAR's own address
   sudo ufw allow from <viewer-subnet>/24 to any port 8000,8765 proto tcp                    # e.g. your Wi-Fi subnet
   sudo ufw enable
   sudo ufw status
   ```
   Test with the LiDAR attached (`ros2 topic hz /livox/lidar`) right after enabling it. If the topic goes silent, the UDP rule is the first thing to check.
5. There is no way to add a password with the project as it is. If you need access control, keep the servers local and use SSH. The Origin check is not access control: it only keeps web pages out.
6. Leave `ws_check_origin` on. If the viewer is refused, add the page to `ws_origins` or `ws_hosts` instead of switching the check off.

---

## 11. Performance and resource tuning

**What to watch.** Every 5 s the bridge logs `cloud processing N ms/frame (budget B)`. `B` is `1000 / rate_hz` (100 ms by default). `N` is a smoothed average (each new frame has a weight of 0.2) of the time spent in the whole LiDAR callback: KISS-ICP, the range and body filter, the object detector and tracker update, thinning and the ground check. When it exceeds 80% of the budget, the bridge warns (at most every 30 s):
`point-cloud processing is close to the frame interval: set lidar_objects.enabled: false, raise ego.kiss_voxel, or take odometry from a topic (ego.odom_source: topic)`.

- The `budget` is tied to `rate_hz`, not to the LiDAR's frame interval. If you lower `rate_hz` to send fewer messages, the budget grows and the warning goes quiet, but the LiDAR still delivers 10 frames a second and the work per frame is unchanged. Judge by the `lidar=` count (about 50 per 5 s at 10 Hz): if it is clearly lower than what `ros2 topic hz /livox/lidar` shows, frames are being dropped (the bridge's subscription is best-effort with a queue of 3).
- All LiDAR callbacks and the `rate_hz` send timer run on one thread (rclpy's default single-threaded executor), so a slow frame also delays sending. The camera detector has its own thread.

**What to turn down, in the order suggested by the code's own warning and the README:**

1. `ego.kiss_voxel`: raise it from 0.5 (fewer points into KISS-ICP). Lower `ego.kiss_max_range` (50 m), or `ego.kiss_threads` (4).
2. `ego.odom_source: topic` with another odometry node, or `ego.fixed_speed`: removes KISS-ICP entirely.
3. `lidar_objects.enabled: false`: no boxes, only the grey cloud. The README puts the detector at about 10 ms of the 12 to 24 ms per frame seen on a desktop PC without KISS-ICP, and KISS-ICP at 12 to 16 ms per frame, so these two are the big parts there (PC figures, not Jetson).
4. The experimental ground layer, if you turned it on: `ground.enabled: false` (on the development PC its update step took 2.8 ms for 9k points and 8.5 ms for 50k, included in the cloud processing time; not measured on a Jetson). The structures layer (on by default): `structures.enabled: false` (on the development PC its update took about 6 ms a frame on average, 12.9 ms at the 99th percentile, and its grid takes 11.5 MB at the default range; not measured on a Jetson; the status line shows its share as `the structures layer X ms`, and the slow-processing warning ends with `, or structures.enabled: false` when it is on). The vehicle gate and the object kinds cost about 1.6 ms per cluster on a PC, so a scene with 100 or more clusters can pass 100 ms; `lidar_objects.vehicle_gate: false` and `lidar_objects.kinds: false` remove them. The vehicle evidence, the crowns layer and the foliage tidy are also on by default and also cost time on the PC; no figure was quoted for them and none was measured on a Jetson (the status line shows `the crowns layer X ms`, and the slow-processing warning ends with `, or crowns.enabled: false` when it is on). Their off switches are `lidar_objects.vehicle_evidence: false`, `lidar_objects.vehicle_evidence_time: false`, `crowns.enabled: false` and `tracker.foliage_tidy: false`.
5. Camera labels: `labels.enabled: false`, or `labels.max_fps` lower (default 5.0), `labels.threads` (2), or the Nano model.
6. Livox's own `publish_freq` in the launch file (upstream, as read by the draft author, lists 5.0, 10.0, 20.0 and so on as typical values). 5.0 halves the work. How KISS-ICP and the tracker behave at 5 Hz was not tested.
- `lidar.max_points` does **not** reduce CPU: it only caps what is sent to the browser, after the heavy work. It does reduce the data rate ([step 9](#9-display-options)). The browser itself caps at 30,000 points (`MAX_PTS` in `app.js`).
- `lidar.max_range` and `lidar_objects.max_range` (both 40 m): lowering them shortens range and reduces points.

**Idle behaviour with no viewer.** The `rate_hz` timer still runs, but it returns before building the JSON when no browser is connected. **All LiDAR processing continues regardless of viewers**: in the demo with `clients=0` the log still showed `cloud processing` of 14 to 20 ms/frame. So a stopped viewer saves the JSON and network work, not the CPU work.

**Measured on a PC, not on a Jetson.** On a desktop PC without KISS-ICP the demo showed about 14 to 30 ms per frame (45 ms once) in the runs for this guide (the plain demo and the `--with-camera` demo). The README reports KISS-ICP at 12 to 16 ms per frame on a desktop with 4 threads. **There is no Jetson figure. Expect it to be slower, and measure it.**

**Power mode (standard Jetson practice, not verified here).** The Jetson's power mode caps CPU/GPU clocks. `sudo nvpmodel -q` shows the current mode; `sudo nvpmodel -m <id>` sets one (the mode numbers depend on your module, and the higher modes draw more power). `sudo jetson_clocks` pins the clocks at the mode's maximum (it does not survive a reboot unless you start it at boot). `tegrastats` prints live CPU, GPU and memory load. Use these to find out whether a slow frame is a power-mode limit.

---

## 12. Updating, backup and rollback

The working parameters file lives **outside** the project folder, in `/opt/av_viz/config/`, so replacing the folder never overwrites your calibration. The models live in `/opt/av_viz/models/`.

**Update**
```
sudo systemctl stop av-bridge
mv /opt/av_viz/app /opt/av_viz/app.prev-$(date +%Y%m%d)
scp -r "<path to the new project folder>" YOURUSER@<jetson-ip>:/opt/av_viz/app    # from the PC
diff /opt/av_viz/app/bridge/bridge_params.yaml /opt/av_viz/config/bridge_params.yaml
sudo systemctl start av-bridge
journalctl -u av-bridge -f
```
The `diff` shows parameters the new version has that your file does not. Your file stays valid anyway: every parameter has a default in the code. Re-run the acceptance list ([step 13](#13-acceptance-checklist)) after an update.

**Rollback**
```
sudo systemctl stop av-bridge
mv /opt/av_viz/app /opt/av_viz/app.bad
mv /opt/av_viz/app.prev-<date> /opt/av_viz/app
sudo systemctl start av-bridge
```
**Back up** (the whole project is about 2.6 MB without the `docs` folder, so copy freely): `/opt/av_viz/config/`, the Livox `MID360_config.json`, `/opt/av_viz/livox_mid360_pc2.launch.py`, `/opt/av_viz/run_*.sh`, the two unit files, and a note of the tape-measure numbers behind `lidar.mount`:
```
tar czf ~/av_viz_backup-$(date +%Y%m%d).tgz /opt/av_viz/config /opt/av_viz/run_livox.sh /opt/av_viz/run_bridge.sh \
    /opt/av_viz/livox_mid360_pc2.launch.py /opt/av_viz/ws_livox/src/livox_ros_driver2/config/MID360_config.json \
    /etc/systemd/system/av-livox.service /etc/systemd/system/av-bridge.service
```
After a JetPack upgrade, re-check step 3 (Python version, venv) and rebuild the Livox workspace (step 2).

---

## 13. Acceptance checklist

Tick each one yourself. The expected values come from the code or from the demo runs; where a value is an expectation for real hardware, it says so.

**Stage A: no hardware (on the Jetson)**
- [ ] `python -B bridge/tests/demo_fake_sensors.py --seconds 30` prints `fake sensors running -> UI ...`, then settings and `in the last 5 s:` lines, and ends by itself (exit code 0, as in the runs made for this guide).
- [ ] Through the tunnel or on the Jetson's own browser, the pill shows `LIVE · 10 Hz` and you see traffic.

**Stage B: LiDAR and driver**
- [ ] `ping` to the LiDAR works.
- [ ] `ros2 topic hz /livox/lidar` shows about 10 Hz and `ros2 topic info` says `sensor_msgs/msg/PointCloud2`.
- [ ] Bridge start-up lines are as in step 4 (including the settings line with your mount), with no `unknown setting` error, no `no settings were given` warning, no `cannot list the given settings` warning (see "A misspelt setting name" in step 4), no `ui_dir ... has no index.html` warning and no `camera labels are off` or `LiDAR odometry could not start` error that you did not expect.
- [ ] The bridge did not exit with `cannot start:` (exit code 2 means a setting value or a port; exit code 1 means an unexpected error with a traceback).
- [ ] Status lines show `lidar=` near 50 and no `no messages from 'lidar'` warning.

**Stage C: viewing**
- [ ] `http://<jetson-ip>:8000/?ws=auto` from a second device: pill `LIVE · 10 Hz`, a grey point cloud around the ego go-kart.
- [ ] The start-up line ends with `origin check: on (extra origins N, extra hosts M)` (unless you switched the check off on purpose), and the viewer works from the address you will really type, for example `http://jetson:8000/?ws=auto`. If it stays on `WAITING` and the log has a `refused a WebSocket connection` line, read the line: it names the setting to add (step 10).
- [ ] The ego vehicle's own body does not show as points (the removal rectangle works).
- [ ] A 9th browser tab stays on `WAITING` (the cap) while the first 8 keep working.
- [ ] The pill does not start with `DATA ERRORS · ` and `__viz.world.badTotal` in the browser console stays 0. (An expectation: a bridge-shaped message and the bridge demo gave 0 bad values in the PC tests; real data was not seen. A feed with more than 200 objects in one message would show the flag all the time.)

**Stage D: geometry**
- [ ] Ground check lines (five in a row) agree and none says `no ground plane found`.
- [ ] After entering the suggested mount and restarting: the lines say the ground is about `+0.00 m` from z=0 and tilted about `0 deg`, and the suggestion no longer moves.
- [ ] The snippet in step 5c prints a median ground z within about 0.05 m of 0 (0.05 is the tolerance `test_node.py` uses for its end-to-end ground test).
- [ ] A person standing on the centre line 10 m ahead reads `y` near 0 and `x` near your tape distance (step 5c).
- [ ] You standing 5 m in front shows up in front of the car, not behind or beside it.

**Stage E: objects**
- [ ] A person walking across 5 to 15 m ahead appears as a `pedestrian` box that follows the points. (The class needs a visible footprint under 1.2 x 1.0 m and a height of 0.9 to 2.2 m, from `classify()` in `lidar_objects.py`; this has not been seen on a real scene.)
- [ ] A parked car appears as a car-class box (`car`, `suv`, `van`...) of about 4.6 x 1.9 m in the right place. The label is earned over about 0.5 to 1 s: during that time it can be drawn as a tree-like or grey piece, or not at all. Note how long it takes, and whether a car close to a wall or under a tree keeps the label (a real vehicle was never seen by this project). It should show a velocity near zero once the vehicle speed is subtracted (`vx` around 0 in the snippet's feed for a parked car).
- [ ] Walls, hedges and fences: note what they turn into. The README warns they can read as vehicles or grey `unknown` boxes.
- [ ] Small things (a crate, a bin, a post, a kerb piece, a cone): put one where the car will pass, once beside the road and once near a wall, and note after how many seconds it is drawn, whether it flickers and whether it is drawn at all. The grey gate (`tracker.grey_gate`, on by default) draws an `unknown` box or a small `structure` box only after it has enough points and has lived `tracker.grey_age` seconds (1.5 by default, half of that in the car's path); in the simulator this made real objects appear a median 0.7 s later (up to about 2.1 s at 20 m) and a small object within about 1 m of a wall was shown 91% as often. No real obstacle was ever seen. If an object comes too late, lower `tracker.grey_age` (try 0.8) and restart; to see what the gate holds back, set `tracker.grey_gate: false` for one run. See [Troubleshooting](08-troubleshooting.md).
- [ ] Trees and hedges: after about 3 to 5 s of driving each should be drawn as one bounded crown (a long hedge as a row of crowns), with no flat plate under it. Note any tree box lying over a wall or reaching into your lane, and whether the gap label fires on a tree beside the lane.

**Stage F: speed and path**
- [ ] Standing still: the speed reads about 0.
- [ ] Driving steadily forward: the readout is positive and within about 1 m/s (3.6 km/h) of the vehicle's speedometer. (1 m/s is the tolerance of the project's own straight-drive test in `test_node.py`; real accuracy is unknown.) Negative while going forward means the mount yaw is 180 degrees out.
- [ ] Turning left bends the blue path arc left (from `predicted_path`: positive yaw rate bends toward +y, left). The arc is straight below 1.5 m/s and absent when reversing, so test this while moving forward.

**Stage G: health**
- [ ] `cloud processing` stays below 80 ms/frame (80% of the 100 ms budget) while driving.
- [ ] No `point-cloud processing is close to the frame interval`, `frame dropped`, `point cloud skipped` or `KISS-ICP failed on a frame` in a 10 minute run.
- [ ] No `odometry sample rejected` warnings (those mean a non-finite or out-of-order sample, a jump above 60 m/s, or a yaw rate above 3 rad/s).

**Stage H: camera (only if used)**
- [ ] `camera detector ready:` appears, and the providers line lists what you intended.
- [ ] `camera intrinsics:` appears (otherwise `labels.intrinsics` must be set).
- [ ] A person or car gets its label within about a second of coming into view. (A label shows once the summed detector confidence reaches 0.9: one detection of 0.9 or more, two of 0.5 to 0.8, or three of 0.35 to 0.45, README. The LiDAR box must have been tracked for at least 2 frames first. The time is an expectation, not seen.)
- [ ] The `camera mount check:` line is absent or has corrections under 1 degree. (Check by eye that labels sit on the right boxes: absence does not prove the mount is right.)

**Stage I: operation**
- [ ] Reboot with nothing touched: both services start, the UI comes back.
- [ ] Unplug the LiDAR: the warning `no messages from 'lidar'` appears within about 30 s and the cloud disappears. Plug it back in and the cloud returns.
- [ ] `journalctl -u av-bridge` shows the 5-second lines and no repeated errors.

---

## Quick fault table

More causes and messages are in [Troubleshooting](08-troubleshooting.md).

| What you see | Likely cause (from the code) |
|---|---|
| Page shows `SIM · 10 Hz` and a made-up road | The URL has no `?ws=auto`. |
| The pill never leaves its first text `SIM` (the text in `index.html`), nothing is drawn, and the console shows a failed import of `sanitize.js` (expected from how ES modules work; not tried) | `sanitize.js` was not copied to the Jetson (or the web server is not the bridge's). Copy it next to `app.js` (step 4). |
| Pill starts with `DATA ERRORS · ` | The viewer dropped something from a message in the last second. Open the browser console and type `__viz.world.badKinds` to see what. See [Troubleshooting](08-troubleshooting.md#counter-kinds-in-badkinds). |
| Pill reads `VIEWER ERROR · see console` | A frame of the viewer's render loop threw. The loop keeps running. Read the console. |
| Speed readout shows `--` | The sender's `ego.speed` is not a usable number (text, NaN, infinity or beyond 150 m/s). The bridge sends a number, so look at what else feeds the viewer. |
| `WAITING ws://...` forever | Bridge not running, wrong `wsport`, firewall, you are the 9th viewer, or the Origin check refused the page (the bridge log has a `refused a WebSocket connection` line; see [step 10](#10-security-and-exposure)). |
| `LIVE` but no grey cloud | LiDAR silent: look for `no messages from 'lidar'`. Check the driver, its `xfer_format`, `lidar.topic`. |
| Cloud is there, speed always 0 | kiss-icp missing (error at start), or `ego.fixed_speed` set to a number. (A misspelt `ego.odom_source` now stops the bridge at start.) |
| `x/y/z must be FLOAT32 (set the Livox driver's xfer_format=0)` | Driver is publishing a different format. |
| Boxes float above or sink into the ground | `lidar.mount` height or pitch is wrong: step 5b. |
| Buildings show as grey boxes, or no building outlines appear | The structures layer needs the ego motion (odometry or `ego.fixed_speed`), a few seconds of driving, and walls at least 3.4 m tall and 5 m long. See the symptom rows in [Troubleshooting](08-troubleshooting.md). |
| A small object appears late or not at all, or a grey box shows where nothing is | The grey gate (`tracker.grey_gate`, `tracker.grey_age`) decides which `unknown` and small `structure` boxes are drawn. See the two symptom rows "An object appears late or not at all" and "A grey box I do not expect" in [Troubleshooting](08-troubleshooting.md). |
| You appear behind or beside the car | Mount yaw is off by 180 or 90 degrees: step 5c. |
| Bridge exits at once with `av_viz_bridge: cannot start: WebSocket server could not start on <host>:<port>: ... Is another program using port <port>? Change ws_port` | Port 8765 (`ws_port`) already in use (another bridge, or a leftover process). |
| Bridge exits at once with `cannot start: WebSocket server could not start on ...: ws_host '...' is not an address of this machine` | `ws_host` is not an address of the Jetson. Use `0.0.0.0` (all) or `127.0.0.1` (this machine only). |
| Bridge exits at once with `cannot start: UI web server could not start on ...` | Port 8000 (`ui_port`) already in use. Change `ui_port`, or set `ui_port: 0` for no built-in UI. |
| Bridge exits at once with `cannot start: <setting>: <value> is not valid; use ...` (for example `ws_port: 0 is not valid; use a whole number from 1 to 65535`, or `rate_hz: 'fast' is not valid; use a number from 0.1 to 1000`) | A setting has the wrong kind of value or is outside its range. Exit code 2. The message says what to write; numbers written as text (`"8765"`) and `1` / `0` for flags are refused. See step 4. |
| Bridge exits with `cannot start: unexpected <Type>: ...  (not a setting error; details below)` and a traceback, exit code 1 | Not a setting problem: probably a bug or an unexpected ROS 2 failure. Keep the traceback and report it. |
| Bridge exits with `cannot start: ROS 2 refused its start-up arguments (...)` or `ROS 2 could not create the node (...)` | The `--ros-args`, `-p` or `--params-file` text, or the YAML, is not accepted by ROS 2 (for example a list mixing whole numbers and decimals). Exit code 2. |
| Log has `ui_dir '...' has no index.html: the built-in UI on port N will answer 404` | `ui_dir` points at a folder without the viewer's `index.html`. The bridge runs and the WebSocket feed works; fix `ui_dir`, or set `ui_port: 0`. |
| Log has `camera labels are off: <setting>: ...` though `labels.enabled: true` | A `labels.*` setting has a bad value, or ROS refused a label topic. The bridge runs with LiDAR-only classes. Fix the named setting. |
| Log has `LiDAR odometry could not start (<Type>: <message>). Ego speed will read 0 ...` | kiss-icp is installed but refused to start. The bridge runs; set `ego.fixed_speed` or `ego.odom_source: topic`, or fix the install. |
| Bridge exits at once with `cannot start: ui_port and ws_port are both N: they need different ports ...` | The two settings name the same port. Change one, or set `ui_port: 0`. |
| Bridge exits at once with `cannot start: strict_settings: ...` | Either `strict_settings` is not a true or false (`'maybe'`), or it is true and this rclpy cannot list the given settings (see "A misspelt setting name" in step 4). |
| `av-bridge` keeps restarting, then stops with `start-limit-hit` | A setting error exits with code 2 each time (template units from step 8, not tested). Read `journalctl -u av-bridge` for the `cannot start:` line. |
| A setting seems to have no effect | Look for `unknown setting '...' ... is ignored` in the log: the name is misspelt (the line suggests the right one). If the log has `no settings were given to this node`, the params file did not reach the node: check `--params-file` and that the top key is `av_viz_bridge:`. If the log has `cannot list the given settings`, the name check is off: compare the spelling with `bridge_params.yaml`. |
| Bridge exits with `ModuleNotFoundError: rclpy` | ROS not sourced in that shell (or in `run_bridge.sh`). |

---

## Developing on a PC without hardware

The runs below were made on Windows with Python 3.12.6, numpy 2.2.6, scipy 1.16.1 and websockets 15.0.1 (PyYAML 6.0.2, OpenCV and onnxruntime also installed; kiss-icp not). No ROS and no Livox are needed: the demo uses stand-in ROS modules (`bridge/tests/ros_stubs.py`) and the **real** bridge class. Details of the demos and tests are in [Testing](07-testing.md).

What you need on the PC: Python 3 and `pip install numpy websockets` (`scipy` is optional). Nothing else: no ROS, no build step. The demo serves the viewer itself, so you do not start `python -m http.server`. Node is needed only to run the viewer's own tests (see [Testing](07-testing.md#viewer-tests-node); Node v24.12.0 was used, the oldest version that works was not checked), and for the browser test also Chrome or Edge.
```
cd <project folder>
python -B bridge/tests/demo_fake_sensors.py --seconds 30
#   it prints two links; open either in a browser while it runs:
#   http://127.0.0.1:28000/?ws=ws://127.0.0.1:28765          (first line of output)
#   http://127.0.0.1:28000/?ws=auto&wsport=28765             (the bridge's own "UI:" log line)
python -B bridge/tests/demo_fake_sensors.py --with-camera --seconds 30     # camera labels with a stand-in detector
python -B bridge/tests/demo_fake_sensors.py --with-camera --yaw-error 3    # mount check line after about 15 to 35 s (README; not repeated here)
python -B bridge/tests/demo_fake_sensors.py --with-zed                     # the older stereo-ZED path
```
- The options and their defaults are listed once, in [Configuration: command-line arguments](04-configuration.md#bridgetestsdemo_fake_sensorspy). Without `--seconds` there is no time limit (Ctrl-C stops it). On Linux use `python3`.
- **What was run** [DONE-TESTED]: the plain demo (`--seconds 40`, and `--seconds 14` for the snippet check) and `--with-camera --seconds 28`, on ports 29750 to 29755. Each ended with exit code 0 on its own (checked for the `--with-camera` run). The log lines in steps 4 and 7 match these runs. The plain demo fixes the ego speed at 10 m/s.
- **PC walk-through check for this guide and for [Viewer](01-viewer.md)** [DONE-TESTED], 2026-12-16, Windows, ports 29810 to 29813. `python -B -m http.server 29810` in the project folder answered `200` for `/`, `/index.html`, `/app.js`, `/sim.js`, `/models/sedan.glb` (172,216 bytes), `/vendor/three.module.min.js` (670,681 bytes), the other three `vendor/` scripts and `models/Textures/colormap.png`. It also served `/bridge/ros2_bridge.py` (`200`): the plain `http.server` serves everything in the folder, the bridge's own server does not. This check was made before `sanitize.js` was added to the project, so `/sanitize.js` was not in its list of probed files. Then `demo_fake_sensors.py --seconds 15 --ws-port 29811 --ui-port 29812` printed `fake sensors running -> UI http://127.0.0.1:29812/?ws=ws://127.0.0.1:29811`, then the bridge's `WebSocket on ws://127.0.0.1:29811   UI: http://127.0.0.1:29812/?ws=auto&wsport=29811`, and ended by itself. A WebSocket client on 29811 received 74 messages in 8 s (7,546 points, 6 objects, `ego.speed` 10.0, about 123 KB each), and GET on 29812 gave `200` for `/`, `/app.js`, `/models/sedan.glb` and `/vendor/three.module.min.js` and `404` for `/bridge/ros2_bridge.py`. The step 5c snippet, with the port changed, ran against the demo and printed a median ground z of 0.000 m. No browser was opened in this check. Both servers were stopped by process id and the demo exits with code 0 (checked with a 3 s run).
- With the plain demo running it was confirmed: the page and `app.js` are served (200); the file allow-list in step 10; 8 WebSocket viewers accepted and the 9th and 10th closed with code 1013; a 5000-byte client message closes the connection with 1009; about 9 to 10 messages per second of 120 to 123 KB; a second demo on the same WebSocket port fails at start (that run was made before the one-line message existed and showed a `RuntimeError`; the demo calls `Bridge()` without catching, so it now ends with a `ConfigError` traceback whose text is the one-line message, from reading the code). An earlier run, also before the UI-port check existed, showed that a second demo on the same UI port did **not** fail on Windows (it ran to the end). Since then `FeedServer.start()` raises an error when the UI port cannot be bound (covered by a unit test that holds a port open); that was not re-run with two demos, and how Windows and Linux differ for a shared port was not tested.
- Unit tests: `python -m unittest discover -s bridge/tests` (needs numpy and websockets; no ROS). Counting with unittest's loader gives **569** runs (4 tests are imported into a second file and run twice; see [Testing](07-testing.md)). The last full run in one go was on the PC on the final code, in the project folder with the original test ports, and ended `Ran 569 tests`, `OK (skipped=1)`; the whole run took about 6.5 to 7 minutes on the dev PC (Windows, stub ROS; not a benchmark, see [Testing](07-testing.md)); `test_crowns.py` alone takes about 4 minutes. By file (distinct tests): `test_core.py` 73, `test_node.py` 91 (including the 4 imported `CloudTests`), `test_vehicle_evidence_time.py` 64, `test_grey_gate.py` 53, `test_structures.py` 48, `test_camera.py` 41, `test_crowns.py` 39, `test_ground_surface.py` 29, `test_lidar_objects.py` 25, `test_vehicle_evidence.py` 21, `test_foliage_tidy.py` 21, `test_camera_detector.py` 16, `test_replay_video.py` 12, `test_server.py` 36. `test_node.py` binds ports from 38765 up to 38869 (38765 plus offsets between 0 and 85, and 95 to 104) and `test_server.py` uses 38770, 38772, 38773, 38774, the Origin-check ports 38851 to 38855, and 38071 (the viewer port), so a busy port makes a test fail. The viewer's Node tests are separate: `tests/sanitize.test.mjs` (150 tests, no ports), `tests/structures.test.mjs` (43 tests, no ports), `tests/trees.test.mjs` (20 tests, no ports), `tests/viewer_filter.test.mjs` (10 tests, no ports) and `tests/viewer_e2e.mjs` (391 assertions in scenarios S0 to S22, ports 38901, 38902 and 38909); see [Testing](07-testing.md#viewer-tests-node). Do not run two suites at once. The README says three tests are skipped when scipy, kiss-icp or OpenCV is missing, and that a full run prints a harmless `[feed] websocket server stopped: OSError(...)` line and some `ResourceWarning` lines and ends with `OK`.
- Only one test reads `bridge_params.yaml`: it checks the setting names (no unknown names) and starts the stub-node bridge with the file's values, so they pass the type and range checks; the decimal-list rule was checked separately with a script (see step 4): all keys are read by the code, all numeric lists are decimals.

---

## Not verified

Hardware and software that was never run for this project:

- Anything on a real Jetson: JetPack 6 package versions, Python 3.10 behaviour, WebGL on the Jetson's GPU, Chromium or snap availability, `ufw`, `nvpmodel`, `jetson_clocks`.
- Real ROS 2 Humble: `rclpy` behaviour (signal handling, parameter-file parsing of mixed lists, `ros2 launch <path>`), whether `ros-base` contains `sensor_msgs` and `nav_msgs`, DDS reconnection, ROS log file locations.
- The Livox MID-360 and its driver: addresses, ports, the `192.168.1.1XX` factory address, topic name and rate, `config/MID360_config.json` field names, `build.sh` behaviour, the apt package names in step 2, the sensor's real vertical field of view and +X direction. All came from upstream text read by the draft author on 2026-12-16 and were not re-read in the fact-check.
- The ZED X One GS and `zed-ros2-wrapper`: the `camera_model:=zedxonegs` argument, the image and camera_info topic names, GMSL2 hardware.
- PyPI facts: the kiss-icp 1.3.0 aarch64 wheel, onnxruntime 1.23.2 as the last cp310 aarch64 wheel, websockets 17.4 needing Python 3.11 (not re-checked later).
- The CustomMsg input path (`lidar.msg_type: custom`): no test calls it.
- The unknown-setting-name check (step 4): it depends on rclpy's private `_parameter_overrides` (Humble; the public getter is believed absent there, not confirmed) and was run only against the stub node. Whether real rclpy lists the given names this way is not known. A wrong node name is noticed only through the `no settings were given` warning (when nothing at all reached the node).
- The start-up value checks and the one-line errors with exit code 2 (wrong-typed or out-of-range values, topic and camera names, busy or impossible `ws_port` / `ui_port`, bad choice settings, `strict_settings`), the exit code 1 path for unexpected errors, the exit code 130 on Ctrl-C during start-up, and the clean-up of servers and threads after a failed start: tested with the stub node only (including tests that run `main()`), not through a real `ros2_bridge.py` process on ROS 2. The exception types real ROS 2 raises when it refuses a start-up argument, the node or a topic name were not seen.
- Known limits of the value checks: an empty YAML list reaches the node as nothing, so `cameras: []` and `zed.drop_classes: []` silently mean the defaults; a value inside its range can still be physically wrong; numeric text and `1` / `0` flags are refused, not converted; hyphenated camera names are refused; a wrong-typed `labels.*` value (other than `labels.enabled`) only turns the labels off.
- The deployment checks were made by reading the code and by stub-node tests; the demos were re-run after the change and printed no error, warning or traceback lines. A real Jetson start was never made.
- KISS-ICP in the bridge: its test is skipped here because the package is not installed. Its accuracy on real data is unknown.
- All systemd units, launcher scripts, the Chromium kiosk, the SSH tunnels, the `nmcli` and `ufw` commands: templates, not run. What was checked for them without a Jetson: both shell scripts and the kiosk script pass `bash -n`; the two unit files and the autostart file parse as INI; the launch file parses as Python; the `grep` pattern matches a sample `ip` line; the paths, user, working directory and ports agree between the units, the scripts, the launch file, the firewall rules and the bridge's defaults (8000, 8765). No Linux machine or systemd was available, so `systemd-analyze verify`, `sed -i`, `curl -sI`, `hostname -I` and `scp -r` behaviour are from general knowledge, not run.
- Installing ROS 2 Humble itself, and `ssh` access to the Jetson: no instructions are given or tested here.
- The numpy 1.x case (only numpy 2.2.6 was used) and websockets 9 to 14 for the project's own tests (only 15.0.1 was used). That includes the Origin check, whose way of reading the request headers differs between these versions; a review harness outside the project passed 20 real handshake cases each on 10.4, 12.0, 13.1 and 14.2, and version 9 was tested only with a fake object.
- The Origin check on a real Jetson network (names such as `jetson.local` and your router's own names), against a real DNS-rebinding setup, and how a browser writes the `Origin` of a page served over `https://`: not tried. The automated tests send the headers from the `websockets` client and from raw sockets; the one by-hand browser check is described in step 10.
- Live data rendered in a browser was seen once (the bridge demo in headless Chrome on Windows with software WebGL: `LIVE · 9 Hz`, 5 objects, 7573 points, 0 bad values, no console errors) and not repeated. No other browser, no touch screen and no real GPU were used. The earlier headless load taken before the feed connected is a separate, older check.
- Performance on a Jetson. All timings and bandwidth figures are from a Windows PC with simulated data.
- Real-scene behaviour of the object detector, the ground check and the camera labels (simulation only).
- The sensor heights and offsets (60 cm, 20 cm) are the owner's rough guesses from memory.
