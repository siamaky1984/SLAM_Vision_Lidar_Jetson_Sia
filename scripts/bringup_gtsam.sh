#!/usr/bin/env bash
# MIT License – see LICENSE in repo root
# ─────────────────────────────────────────────────────────────
# bringup_gtsam.sh – Launch the GTSAM-fused SLAM pipeline
# (camera mono/stereo + lidar, fused by gtsam_fusion_node)
#
# NOTE on stereo: many cheap USB "dual-lens" modules (e.g. the NOVATEK
# ASJ ZNX_NVT used here) expose only ONE real v4l2 capture device that
# streams both eyes packed into a single frame — not two separate
# /dev/videoN cameras. Point --camera at that single device; the pipeline
# splits it internally into /camera/left/image_raw and
# /camera/right/image_raw.
#
# Expected behavior:
#   - mono mode publishes /camera/image_raw and RViz should show that image.
#   - stereo mode publishes /camera/left/image_raw and /camera/right/image_raw.
#   - the split feed is usually noisy/soft compared with a proper calibrated
#     stereo rig; this is normal for these cheap USB modules.
#   - RViz's native stereo rendering is not supported on many systems, so the
#     project uses side-by-side Image displays instead of true 3D stereo.
#
# Run `v4l2-ctl --list-devices` and `v4l2-ctl -d /dev/videoN
# --list-formats-ext` to find the real capture node (the other node for these
# cameras often reports no formats at all).
#
# Usage:
#   chmod +x scripts/bringup_gtsam.sh
#   ./scripts/bringup_gtsam.sh
#   ./scripts/bringup_gtsam.sh --rviz
#   ./scripts/bringup_gtsam.sh --mode stereo --camera /dev/video2
#   ./scripts/bringup_gtsam.sh --mode stereo --camera /dev/video2 --split-mode top_bottom
#   ./scripts/bringup_gtsam.sh --mode mono --camera /dev/video0
# ─────────────────────────────────────────────────────────────
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
WS_DIR="$PROJECT_DIR/ros2_ws"

# ── Defaults ──
USE_RVIZ="true"
CAMERA_MODE="mono"
STEREO_SPLIT_MODE="side_by_side"
LIDAR_SERIAL="/dev/ttyUSB0"
LIDAR_BAUD="115200"

# Real hardware mapping on this machine:
#   mono webcam (EMeet C960) -> /dev/video2
#   stereo ASJ ZNX_NVT -> /dev/video0
CAMERA_DEVICE="/dev/video2"

# ── Parse arguments ──
while [[ $# -gt 0 ]]; do
    case "$1" in
        --rviz)          USE_RVIZ="true"; shift ;;
        --mode)          CAMERA_MODE="$2"; shift 2 ;;
        --camera)        CAMERA_DEVICE="$2"; shift 2 ;;
        --split-mode)    STEREO_SPLIT_MODE="$2"; shift 2 ;;
        --lidar)         LIDAR_SERIAL="$2"; shift 2 ;;
        --baud)          LIDAR_BAUD="$2"; shift 2 ;;
        -h|--help)
            echo "Usage: $0 [--rviz] [--mode mono|stereo] [--camera /dev/videoN]"
            echo "          [--split-mode side_by_side|top_bottom]"
            echo "          [--lidar /dev/ttyUSBN] [--baud RATE]"
            exit 0 ;;
        *)
            echo "[WARN] Unknown argument: $1"; shift ;;
    esac
done

if [[ "$CAMERA_MODE" != "mono" && "$CAMERA_MODE" != "stereo" ]]; then
    echo "[ERROR] --mode must be 'mono' or 'stereo' (got: $CAMERA_MODE)"
    exit 1
fi

# Set a mode-aware default device so plain `./bringup_gtsam.sh` launches the
# correct camera for the selected mode instead of accidentally targeting the
# wrong hardware.
if [[ "$CAMERA_MODE" == "mono" ]]; then
    CAMERA_DEVICE="/dev/video2"
else
    CAMERA_DEVICE="/dev/video0"
fi

# ── Source ROS 2 + workspace ──
export AMENT_TRACE_SETUP_FILES=""
export AMENT_PYTHON_EXECUTABLE=""
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

if [ -f "$WS_DIR/install/setup.bash" ]; then
    export COLCON_TRACE=""
    export COLCON_PYTHON_EXECUTABLE=""
    # shellcheck disable=SC1091
    source "$WS_DIR/install/setup.bash"
else
    echo "[ERROR] Workspace not built. Run ./scripts/build_and_flash.sh first."
    exit 1
fi

# ORB-SLAM3 is built standalone (not installed system-wide), so its
# shared library isn't on the default loader path. Override ORB_SLAM3_DIR
# if yours lives somewhere else.
export ORB_SLAM3_DIR="${ORB_SLAM3_DIR:-$HOME/SLAM/ORB_SLAM3}"
export LD_LIBRARY_PATH="$ORB_SLAM3_DIR/lib:${LD_LIBRARY_PATH:-}"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "═══════════════════════════════════════════════════"
echo "  slam_project – GTSAM Fusion Bringup"
echo "  Camera mode : $CAMERA_MODE"
echo "  Camera      : $CAMERA_DEVICE"
if [ "$CAMERA_MODE" = "stereo" ]; then
    echo "  Split mode  : $STEREO_SPLIT_MODE"
fi
echo "  Lidar       : $LIDAR_SERIAL @ $LIDAR_BAUD"
echo "  RViz        : $USE_RVIZ"
echo "  DDS         : $RMW_IMPLEMENTATION"
echo "═══════════════════════════════════════════════════"
echo ""

ros2 launch slam_bringup gtsam_fusion.launch.py \
    camera_mode:="$CAMERA_MODE" \
    camera_device:="$CAMERA_DEVICE" \
    stereo_split_mode:="$STEREO_SPLIT_MODE" \
    lidar_serial:="$LIDAR_SERIAL" \
    lidar_baudrate:="$LIDAR_BAUD" \
    use_rviz:="$USE_RVIZ"
