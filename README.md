# slam_project

> **Monocular/Stereo Camera + RPLIDAR A1 SLAM on NVIDIA Jetson Orin Nano**
> ROS 2 Humble · Ubuntu 22.04 · Cyclone DDS

A ready-to-build colcon workspace with **two** SLAM pipelines sharing the same camera/lidar
drivers:

- **Legacy** (`slam_fusion.launch.py`): ORB-SLAM3 (mono) *or* lidar ICP odometry feeds
  **RTAB-Map**, which does its own odometry fusion, loop closure, and mapping.
- **New** (`gtsam_fusion.launch.py`): ORB-SLAM3 (**mono or stereo**) and lidar ICP odometry
  run concurrently and are fused by a **GTSAM iSAM2 pose graph** (`gtsam_fusion_node`), which
  also performs geometric loop closure and occupancy-grid mapping \u2014 replacing RTAB-Map's role
  and the old mutually-exclusive odometry selection. See [Architecture](#architecture) below.

---

## Table of Contents

1. [Architecture](#architecture)
2. [Hardware Requirements](#hardware-requirements)
3. [Software Prerequisites](#software-prerequisites)
4. [Repository Layout](#repository-layout)
5. [Initial Setup](#initial-setup)
6. [Building ORB-SLAM3](#building-orb-slam3)
7. [Building RTAB-Map from Source](#building-rtab-map-from-source)
8. [Building the Workspace](#building-the-workspace)
9. [Running the SLAM Pipeline (legacy, RTAB-Map)](#running-the-slam-pipeline-legacy-rtab-map)
10. [Running the GTSAM-Fused Pipeline](#running-the-gtsam-fused-pipeline)
11. [Recording Bags](#recording-bags)
12. [RViz Visualization](#rviz-visualization)
13. [Topic & Frame Reference](#topic--frame-reference)
14. [Tuning Tips](#tuning-tips)
15. [Troubleshooting](#troubleshooting)
16. [License](#license)

---

## Architecture

### Legacy pipeline (`slam_fusion.launch.py`, RTAB-Map)

The original design picks **one** odometry source at launch time
(`use_orb_slam3:=true|false`) and hands it to RTAB-Map, which does its own
internal odometry fusion, loop-closure detection, and occupancy mapping:

```mermaid
flowchart TB
    cam[USB Camera] --> vslam["ORB-SLAM3 mono"]
    lidar[RPLIDAR] --> scan["/scan"]
    scan --> icp["ICP Odometry\n(rtabmap_odom)"]

    vslam -. "use_orb_slam3:=true\n(mutually exclusive)" .-> odom(("/odom"))
    icp -. "use_orb_slam3:=false" .-> odom

    odom --> rtabmap["RTAB-Map\n(odometry + loop closure + mapping)"]
    scan --> rtabmap
    cam --> rtabmap

    rtabmap --> map[("/map")]
    rtabmap --> tf1["map\u2192odom TF"]
```

This had three concrete problems fixed by the new pipeline below:

1. **Mutually exclusive odometry** — you could use the camera *or* the lidar
   for odometry, never both, so neither sensor's drift was ever corrected
   by the other.
2. **ORB-SLAM3 published nothing** — the `mono`/`stereo` nodes called
   `TrackMonocular`/`TrackStereo` but discarded the returned pose, and the
   mono launch file passed a ROS-parameters YAML to an executable that only
   reads `argv[1]`/`argv[2]` (vocabulary + settings paths) — so
   `use_orb_slam3:=true` silently produced no `/odom` at all.
3. **No tight coupling** — RTAB-Map treated whichever odometry arrived as
   ground truth between its own loop closures; there was no principled way
   to weight two independent, concurrently-running odometry sources against
   each other.

### New pipeline (`gtsam_fusion.launch.py`, GTSAM)

ORB-SLAM3 (mono **or** stereo) and lidar ICP odometry now run
**concurrently**, both feeding a GTSAM iSAM2 pose graph as independent
relative-motion constraints. RTAB-Map is no longer in the loop — the
`gtsam_fusion_node` takes over odometry fusion, geometric loop closure, and
occupancy-grid mapping itself:

```mermaid
flowchart TB
    subgraph sensors [Sensors]
        cam["USB Camera\n(mono or stereo)"]
        lidar[RPLIDAR]
    end

    cam --> vslam["ORB-SLAM3\nmono / stereo"]
    vslam -->|"/vo (nav_msgs/Odometry)\nonly while tracking == OK"| gtsam

    lidar --> scan["/scan"]
    scan --> icp["ICP Odometry\n(rtabmap_odom)"]
    icp -->|"/odom"| gtsam
    scan -->|"keyframe scans"| gtsam

    subgraph backend ["gtsam_fusion_node"]
        gtsam["iSAM2 Pose Graph\n(Pose2 BetweenFactors)"]
        loop["Geometric Loop Closure\n(2D ICP scan match)"]
        grid["Occupancy Grid\n(log-odds raycasting)"]
        gtsam --> loop --> gtsam
        gtsam --> grid
    end

    gtsam -->|"/odom_fused"| out1(("Fused Odometry"))
    grid -->|"/map"| out2(("Occupancy Grid"))
    gtsam -->|"map\u2192odom TF"| out3(("TF tree"))
    icp -->|"odom\u2192base_link TF"| out3
```

Key properties:

- **Either sensor can drop out** (ORB-SLAM3 loses tracking, lidar
  disconnects) without breaking the estimate — a keyframe is created from
  whichever odometry is fresh, and missing sources are simply omitted from
  that keyframe's factors instead of stalling the whole pipeline.
- **Loop closure is geometric, not appearance-based**: when the optimized
  pose revisits the vicinity of an earlier non-adjacent keyframe, a
  lightweight 2D point-to-point ICP match between the two keyframes' lidar
  scans is attempted; a converged, low-residual match adds a loop-closure
  factor and iSAM2 relinearizes the whole graph.
- **`map`→`odom` is a correction, not a replacement**: the existing
  `odom`→`base_link` TF from lidar ICP keeps publishing at full rate;
  `gtsam_fusion_node` only broadcasts the keyframe-rate `map`→`odom`
  correction on top of it (the same two-frame pattern used by
  slam_toolbox/cartographer).
- The legacy RTAB-Map pipeline is untouched and still available via
  `scripts/bringup.sh` / `slam_fusion.launch.py` for comparison.

See [`ros2_ws/src/gtsam_fusion`](ros2_ws/src/gtsam_fusion) for the
implementation.

---

## Hardware Requirements

| Component | Tested Model | Notes |
|-----------|-------------|-------|
| SBC | NVIDIA Jetson Orin Nano (8 GB) | JetPack 5.x / Ubuntu 22.04 |
| Camera | Any USB UVC monocular camera | Appears at `/dev/video0` |
| Lidar | Slamtec RPLIDAR A1 or R1 | UART at `/dev/ttyUSB0`, 115200 baud |
| Storage | ≥ 64 GB microSD / NVMe | NVMe strongly recommended for build speed |
| Power | 5 V / 3 A barrel jack | Use the official Jetson power supply |

## Software Prerequisites

```bash
# 1. ROS 2 Humble (full desktop install recommended)
#    https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html
sudo apt update && sudo apt install -y \
  ros-humble-desktop \
  ros-humble-v4l2-camera \
  ros-humble-image-transport \
  ros-humble-image-transport-plugins \
  ros-humble-diagnostic-updater \
  python3-colcon-common-extensions \
  python3-rosdep

# 2. Cyclone DDS (recommended for Jetson – lower latency than Fast-DDS)
sudo apt install -y ros-humble-rmw-cyclonedds-cpp
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
source ~/.bashrc

# 3. RPLIDAR driver (if not using the submodule)
#    Option A – apt:
sudo apt install -y ros-humble-rplidar-ros
#    Option B – build from source (submodule already configured):
#    See "Initial Setup" below.

# 4. Build tools for ORB-SLAM3
sudo apt install -y \
  cmake g++ git libgl1-mesa-dev libglew-dev \
  libopencv-dev libeigen3-dev libpangolin-dev \
  libboost-serialization-dev libssl-dev

# 5. RTAB-Map build dependencies
sudo apt install -y \
  libsqlite3-dev libpcl-dev liboctomap-dev \
  ros-humble-pcl-conversions ros-humble-tf2-geometry-msgs \
  ros-humble-nav-msgs ros-humble-octomap-msgs

# 6. rosdep
sudo rosdep init 2>/dev/null; rosdep update
```

> **Cyclone DDS tip:** Create `~/cyclonedds.xml` for fine-tuning:
> ```xml
> <CycloneDDS>
>   <Domain>
>     <General>
>       <NetworkInterfaceAddress>lo</NetworkInterfaceAddress>
>     </General>
>     <Internal>
>       <MinimumSocketReceiveBufferSize>10MB</MinimumSocketReceiveBufferSize>
>     </Internal>
>   </Domain>
> </CycloneDDS>
> ```
> Then `export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml`.

---

## Repository Layout

```
slam_project/
├── README.md
├── LICENSE                           # MIT
├── .gitignore
├── .gitmodules                       # rplidar_ros, orb_slam3_ros2 submodule refs
├── scripts/
│   ├── build_and_flash.sh            # One-shot workspace build
│   ├── bringup.sh                    # Launch the legacy RTAB-Map pipeline
│   ├── bringup_gtsam.sh              # Launch the new GTSAM-fused pipeline
│   └── record_bag.sh                 # Record key topics to a rosbag
└── ros2_ws/
    └── src/
        ├── rplidar_ros/              # ← git submodule (Slamtec driver)
        ├── orb_slam3_ros2/           # ← git submodule (ORB-SLAM3 ROS 2 wrapper)
        ├── camera_launch/            # v4l2_camera launch + config (mono + stereo)
        │   ├── package.xml / CMakeLists.txt
        │   ├── launch/camera.launch.py
        │   ├── launch/stereo_camera.launch.py
        │   ├── config/camera_mono.yaml
        │   └── config/camera_stereo.yaml
        ├── rplidar_launch/           # rplidar driver launch + config
        │   ├── package.xml / CMakeLists.txt
        │   ├── launch/rplidar.launch.py
        │   └── config/rplidar.yaml
        ├── orb_slam3_wrapper/        # Thin wrapper for ORB-SLAM3 mono/stereo nodes
        │   ├── package.xml / CMakeLists.txt
        │   ├── launch/orb_slam3_mono.launch.py
        │   ├── launch/orb_slam3_stereo.launch.py
        │   ├── config/mono_camera.yaml
        │   └── config/stereo_camera.yaml
        ├── rtabmap_launch/           # RTAB-Map launch + tuned config (legacy pipeline)
        │   ├── package.xml / CMakeLists.txt
        │   ├── launch/rtabmap.launch.py
        │   └── config/rtabmap.yaml
        ├── gtsam_fusion/             # GTSAM iSAM2 fusion backend (new pipeline)
        │   ├── package.xml / CMakeLists.txt
        │   ├── include/gtsam_fusion/
        │   │   ├── pose_graph_backend.hpp
        │   │   ├── scan_matcher.hpp
        │   │   └── occupancy_mapper.hpp
        │   ├── src/
        │   │   ├── gtsam_fusion_node.cpp
        │   │   ├── pose_graph_backend.cpp
        │   │   ├── scan_matcher.cpp
        │   │   └── occupancy_mapper.cpp
        │   ├── launch/gtsam_fusion.launch.py
        │   └── config/gtsam_fusion.yaml
        ├── tf_broadcasters/          # Static TF: base_link → camera_link, laser
        │   ├── package.xml / CMakeLists.txt
        │   └── launch/static_tf.launch.py
        └── slam_bringup/            # Top-level orchestrator
            ├── package.xml / CMakeLists.txt
            ├── launch/
            │   ├── slam_fusion.launch.py     # legacy RTAB-Map pipeline
            │   ├── gtsam_fusion.launch.py     # new GTSAM-fused pipeline
            │   └── rviz.launch.py
            └── rviz/slam_default.rviz
```

---

## Submodules and External Dependencies

This repository uses Git submodules for the two upstream packages that are not vendored in the main project tree:

- `ros2_ws/src/orb_slam3_ros2` → `https://github.com/zang09/ORB_SLAM3_ROS2.git` (`branch: humble`)
- `ros2_ws/src/rplidar_ros` → `https://github.com/Slamtec/rplidar_ros.git` (`branch: ros2`)

These must be initialized on every machine before building the workspace.

```bash
# Fresh clone with submodules included
git clone --recurse-submodules https://github.com/<your-user>/slam_project.git
cd slam_project

# Existing clone that was created without --recurse-submodules
git submodule sync --init --recursive

# Verify that both submodules are present and pinned to the expected commits
git submodule status
```

If a submodule is missing or the repo shows a stale state, initialize it explicitly:

```bash
git submodule add -b humble https://github.com/zang09/ORB_SLAM3_ROS2.git ros2_ws/src/orb_slam3_ros2
git submodule add -b ros2 https://github.com/Slamtec/rplidar_ros.git ros2_ws/src/rplidar_ros
```

Do not commit generated folders such as `build/`, `install/`, `log/`, or bag/frame outputs. Keep the repo reproducible by committing only the source files and the submodule metadata in `.gitmodules`.

---

## Initial Setup

```bash
# Clone with submodules
git clone --recurse-submodules https://github.com/<your-user>/slam_project.git
cd slam_project

# If you already cloned without --recurse-submodules:
git submodule sync --init --recursive

# Source ROS 2
source /opt/ros/humble/setup.bash
```

---

## Building ORB-SLAM3

ORB-SLAM3 must be built **outside** colcon first (it uses its own CMake build).

```bash
# 1. Clone (if not using the submodule)
cd ~/
git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git
cd ORB_SLAM3

# 2. Build Thirdparty libraries
cd Thirdparty/DBoW2 && mkdir -p build && cd build && cmake .. && make -j$(nproc)
cd ../../g2o && mkdir -p build && cd build && cmake .. && make -j$(nproc)
cd ../../Sophus && mkdir -p build && cd build && cmake .. && make -j$(nproc)

# 3. Uncompress vocabulary
cd ~/ORB_SLAM3/Vocabulary
tar xf ORBvoc.txt.tar.gz

# 4. Build ORB-SLAM3
cd ~/ORB_SLAM3
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
sudo make install   # Installs to /usr/local by default

# ── IMPORTANT ──
# Update the vocabulary path in:
#   ros2_ws/src/orb_slam3_wrapper/config/orb_slam3.yaml
# Set `vocabulary_file` to: /home/<user>/ORB_SLAM3/Vocabulary/ORBvoc.txt
```

> **Jetson tip:** If the build runs out of memory, reduce parallelism: `make -j2`.

---

## Building RTAB-Map from Source

```bash
# Option A: apt (if available for Humble on arm64)
sudo apt install -y ros-humble-rtabmap-ros

# Option B: Build from source
cd ~/
git clone https://github.com/introlab/rtabmap.git
cd rtabmap && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
sudo make install

cd ~/
git clone --branch ros2 https://github.com/introlab/rtabmap_ros.git \
  ~/slam_project/ros2_ws/src/rtabmap_ros
```

---

## Building the Workspace

```bash
cd ~/slam_project

# One-shot build script (sets Cyclone DDS, runs rosdep, builds)
chmod +x scripts/build_and_flash.sh
./scripts/build_and_flash.sh

# ── OR manually ──
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

---

## Running the SLAM Pipeline (legacy, RTAB-Map)

```bash
# Terminal 1 – full pipeline
chmod +x scripts/bringup.sh
./scripts/bringup.sh

# ── OR launch directly ──
source ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch slam_bringup slam_fusion.launch.py

# Terminal 2 – RViz (on the Jetson or over SSH with X forwarding)
ros2 launch slam_bringup rviz.launch.py
```

### Launch Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `camera_device` | `/dev/video0` | V4L2 device path |
| `lidar_serial` | `/dev/ttyUSB0` | RPLIDAR serial port |
| `lidar_baudrate` | `115200` | RPLIDAR baud rate |
| `use_rviz` | `false` | Launch RViz alongside the pipeline |

Example:
```bash
ros2 launch slam_bringup slam_fusion.launch.py camera_device:=/dev/video2
```

---

## Running the GTSAM-Fused Pipeline

```bash
# Terminal 1 – GTSAM-fused pipeline (mono camera, default)
chmod +x scripts/bringup_gtsam.sh
./scripts/bringup_gtsam.sh

# Mono webcam (EMeet C960): /dev/video2
ros2 launch camera_launch camera.launch.py camera_device:=/dev/video2

# Stereo ASJ dual-lens module (single combined-frame device): /dev/video0
ros2 launch camera_launch stereo_camera.launch.py camera_device:=/dev/video0 split_mode:=top_bottom

# ── OR launch directly ──
source ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch slam_bringup gtsam_fusion.launch.py camera_mode:=mono camera_device:=/dev/video2 use_rviz:=true
ros2 launch slam_bringup gtsam_fusion.launch.py camera_mode:=stereo camera_device:=/dev/video0 use_rviz:=true

# Terminal 2 – RViz
ros2 launch slam_bringup rviz.launch.py
```

> **Stereo hardware note:** many inexpensive USB "stereo" modules (e.g. the
> NOVATEK ASJ ZNX_NVT module used in this project) expose only **one** real
> v4l2 capture device that streams both eyes packed into a single frame —
> not two independent `/dev/videoN` cameras. Run `v4l2-ctl --list-devices`
> and `v4l2-ctl -d /dev/videoN --list-formats-ext` for each node; the real
> capture device lists formats, the other one won't. In this project the mono
> webcam is typically `/dev/video2`, while the stereo ASJ module is typically
> `/dev/video0`.
>
> Point the stereo launch at the ASJ device — `camera_launch/stereo_camera.launch.py`
> captures it once and a `stereo_splitter` node un-packs it into
> `/camera/left/image_raw` and `/camera/right/image_raw`.
>
> **Expected camera behavior:** the split feed is usually noisy, soft, or
> imperfect compared with a properly calibrated stereo rig. This is normal
> for these cheap USB modules and does not mean the camera is broken. The
> default `gtsam_fusion.launch.py` workflow treats the two streams as two
> image displays instead of using RViz's native 3D stereo rendering, because
> many machines report `Stereo is NOT SUPPORTED` even when the raw camera
> stream is valid.
>
> If the left/right images appear squashed or mirrored, try `--split-mode`
> `top_bottom` instead of the default `side_by_side`.

### Launch Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `camera_mode` | `mono` | `mono` or `stereo` |
| `camera_device` | `/dev/video2` for mono, `/dev/video0` for stereo | V4L2 device path for the active camera mode |
| `stereo_split_mode` | `side_by_side` | `side_by_side` or `top_bottom` — how the combined stereo frame packs both eyes |
| `vocabulary_file` | package default | Path to `ORBvoc.txt` |
| `lidar_serial` | `/dev/ttyUSB0` | RPLIDAR serial port |
| `lidar_baudrate` | `115200` | RPLIDAR baud rate |
| `use_rviz` | `false` | Launch RViz alongside the pipeline |

> Before first use, recalibrate `ros2_ws/src/orb_slam3_wrapper/config/mono_camera.yaml`
> (or `stereo_camera.yaml`) with your actual camera intrinsics/baseline — the shipped
> values are placeholders.

---

## Recording Bags

```bash
chmod +x scripts/record_bag.sh
./scripts/record_bag.sh          # Saves to bags/<timestamp>/
```

Records: `/camera/image_raw`, `/camera/camera_info`, `/scan`, `/odom`, `/tf`, `/tf_static`, `/map`.

---

## RViz Visualization

The project includes separate RViz layouts for each camera mode:

- `ros2_ws/src/slam_bringup/rviz/mono_camera.rviz` – mono mode, shows `/camera/image_raw`
- `ros2_ws/src/slam_bringup/rviz/stereo_camera.rviz` – stereo mode, shows `/camera/left/image_raw`
  and `/camera/right/image_raw`

The launcher selects the correct config automatically when you run
`ros2 launch slam_bringup rviz.launch.py camera_mode:=mono` or
`camera_mode:=stereo`.

Common displays included:
- **TF** – all frames
- **LaserScan** – `/scan`
- **Image** – `/camera/image_raw` in mono mode, or both left/right images in stereo mode
- **Map** – `/map` (OccupancyGrid — from RTAB-Map on the legacy pipeline, or from
  `gtsam_fusion_node` on the new pipeline; note the latter publishes with
  `transient_local` QoS, so the Map display's Durability Policy must be set to
  `Transient Local`, not `Volatile`)
- **Odometry** – `/odom_fused` (GTSAM-fused pose; `/odom` on the legacy pipeline
  is lidar-ICP-only)

> **Important:** the project does not rely on RViz's native stereo rendering for
> the Novatek camera. On many systems RViz reports `Stereo is NOT SUPPORTED`, but
> the left/right image displays still work and are the recommended way to view the
> camera feed in stereo mode.

---

## Topic & Frame Reference

### Topics

| Topic | Type | Source |
|-------|------|--------|
| `/camera/image_raw` | `sensor_msgs/Image` | v4l2_camera (mono) |
| `/camera/left/image_raw`, `/camera/right/image_raw` | `sensor_msgs/Image` | v4l2_camera (stereo) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | v4l2_camera |
| `/scan` | `sensor_msgs/LaserScan` | rplidar_ros |
| `/odom` | `nav_msgs/Odometry` | ICP odometry (lidar only) |
| `/vo` | `nav_msgs/Odometry` | ORB-SLAM3 mono/stereo (visual odometry; published only while tracking state is `OK`) |
| `/odom_fused` | `nav_msgs/Odometry` | **new pipeline** — `gtsam_fusion_node`, fusion of `/odom` + `/vo` |
| `/map` | `nav_msgs/OccupancyGrid` | RTAB-Map (legacy pipeline) **or** `gtsam_fusion_node` (new pipeline) |
| `/path` | `nav_msgs/Path` | **new pipeline** — `gtsam_fusion_node` keyframe trajectory |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | tf_broadcasters + ICP odometry + `gtsam_fusion_node` |

### Frames

Legacy pipeline:
```
map
 └── odom            (published by ORB-SLAM3 / rtabmap)
      └── base_link
           ├── camera_link   (static TF)
           └── laser          (static TF)
```

New GTSAM-fused pipeline:
```
map
 └── odom            (odom→base_link published by ICP odometry;
      │                 map→odom correction published by gtsam_fusion_node)
      └── base_link
           ├── camera_link   (static TF)
           └── laser          (static TF)
```

---

## Tuning Tips

### Camera (640×480 @ 15 fps)
- Lower resolution reduces ORB-SLAM3 CPU load significantly on Jetson.
- If tracking is lost frequently, try 800×600 or increase `nFeatures`.

### ORB-SLAM3
- `nFeatures: 800` – reduce to 500 if CPU-bound; increase to 1200 for better accuracy.
- `scaleFactor: 1.2` and `nLevels: 8` – standard pyramid; reducing `nLevels` to 6 saves compute.
- `vocabulary_file` – **must** point to the uncompressed `ORBvoc.txt`.

### RTAB-Map
- `Mem/IncrementalMemory: "true"` – enables online mapping.
- `RGBD/LinearUpdate: "0.1"` – minimum 10 cm translation to add a node (increase for slower mapping).
- `RGBD/AngularUpdate: "0.05"` – minimum ~3° rotation to add a node.
- `Grid/RangeMax: "5.0"` – clip lidar range for indoor mapping.
- `Rtabmap/DetectionRate: "1.0"` – loop closure detection rate in Hz; lower to 0.5 on Jetson if CPU-bound.
- Set `approx_sync: true` if camera and lidar timestamps drift.

### Cyclone DDS
- Use `lo` interface for single-machine setups to avoid multicast overhead.
- Increase socket buffer for high-bandwidth image topics.

### Jetson Power Mode
```bash
sudo nvpmodel -m 0        # MAXN (max performance)
sudo jetson_clocks         # Lock clocks to max frequency
```

---

## Troubleshooting

| Symptom | Fix |
|---------|-----|
| `v4l2_camera` fails to open device | Check `ls /dev/video*`; try `sudo chmod 666 /dev/video0` or add user to `video` group |
| RPLIDAR not detected | Verify `ls /dev/ttyUSB0`; add udev rule (see below); check baud rate |
| ORB-SLAM3 "vocabulary not found" | Update `vocabulary_file` path in `orb_slam3.yaml` |
| ORB-SLAM3 tracking lost immediately | Ensure adequate lighting; increase `nFeatures`; check camera intrinsics |
| RTAB-Map "no odometry received" | Verify `/odom` is published: `ros2 topic hz /odom` |
| High CPU / thermal throttling | Use `sudo nvpmodel -m 0 && sudo jetson_clocks`; reduce camera resolution |
| TF tree broken | Run `ros2 run tf2_tools view_frames` and check for missing links |
| DDS discovery slow | Set `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and use loopback interface |
| GTSAM pipeline: `/map` never appears in RViz | Check the Map display's Durability Policy is `Transient Local` (matches `gtsam_fusion_node`'s QoS), and confirm the topic is remapped to `/map` (not `gtsam/map`) in `gtsam_fusion.launch.py` |
| GTSAM pipeline: no map until a few seconds in | Expected \u2014 the occupancy grid is only (re)published when the first keyframe is created, which requires at least one `/odom` message from the lidar ICP node |
| `orbslam3 mono`/`stereo` exits immediately with a usage message | It takes vocabulary/settings paths as CLI args, not ROS parameters \u2014 pass them via the launch file's `vocabulary_file`/`settings_file` arguments, not `parameters:=` |
| ORB-SLAM3 never publishes `/vo` | Confirm `GetTrackingState() == OK` (check `ros2 topic echo /vo`); recently-lost/lost tracking is intentionally not published |
| Stereo mode: no image in RViz, `/camera/left`-`/right` empty | Your dual-lens camera likely only has ONE real capture device, not two — run `v4l2-ctl --list-devices` + `v4l2-ctl -d /dev/videoN --list-formats-ext` on each node and point `--camera` at the one that lists formats; the other node can't be opened as a camera at all |

### RPLIDAR udev Rule

```bash
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", \
  MODE="0666", SYMLINK+="rplidar"' | sudo tee /etc/udev/rules.d/99-rplidar.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
# Now use /dev/rplidar as the serial port
```

### Camera udev Rule

```bash
echo 'SUBSYSTEM=="video4linux", ATTRS{idVendor}=="<VID>", ATTRS{idProduct}=="<PID>", \
  MODE="0666", SYMLINK+="slam_camera"' | sudo tee /etc/udev/rules.d/99-slam-camera.rules
# Replace <VID> and <PID> with your camera's USB vendor/product ID (lsusb)
sudo udevadm control --reload-rules && sudo udevadm trigger
```

---

## License

This project is licensed under the [MIT License](LICENSE).

> **Note:** ORB-SLAM3 is licensed under GPLv3. RTAB-Map is licensed under BSD.
> Check upstream licenses before commercial deployment.
