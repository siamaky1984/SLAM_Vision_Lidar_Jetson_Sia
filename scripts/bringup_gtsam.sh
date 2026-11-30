#!/usr/bin/env bash
# MIT License – see LICENSE in repo root
# ─────────────────────────────────────────────────────────────
# bringup_gtsam.sh – Launch the GTSAM-fused SLAM pipeline
# (camera mono/stereo + lidar, fused by gtsam_fusion_node)
#
# Usage:
#   chmod +x scripts/bringup_gtsam.sh
#   ./scripts/bringup_gtsam.sh
#   ./scripts/bringup_gtsam.sh --rviz
#   ./scripts/bringup_gtsam.sh --mode stereo --left-camera /dev/video0 --right-camera /dev/video2
#   ./scripts/bringup_gtsam.sh --mode mono --camera /dev/video2
# ─────────────────────────────────────────────────────────────
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
WS_DIR="$PROJECT_DIR/ros2_ws"

# ── Defaults ──
USE_RVIZ="true"
CAMERA_MODE="mono"
CAMERA_DEVICE="/dev/video0"
LEFT_CAMERA_DEVICE="/dev/video0"
RIGHT_CAMERA_DEVICE="/dev/video2"
LIDAR_SERIAL="/dev/ttyUSB0"
LIDAR_BAUD="115200"

# ── Parse arguments ──
while [[ $# -gt 0 ]]; do
    case "$1" in
        --rviz)          USE_RVIZ="true"; shift ;;
        --mode)          CAMERA_MODE="$2"; shift 2 ;;
        --camera)        CAMERA_DEVICE="$2"; shift 2 ;;
        --left-camera)   LEFT_CAMERA_DEVICE="$2"; shift 2 ;;
        --right-camera)  RIGHT_CAMERA_DEVICE="$2"; shift 2 ;;
        --lidar)         LIDAR_SERIAL="$2"; shift 2 ;;
        --baud)          LIDAR_BAUD="$2"; shift 2 ;;
        -h|--help)
            echo "Usage: $0 [--rviz] [--mode mono|stereo] [--camera /dev/videoN]"
            echo "          [--left-camera /dev/videoN] [--right-camera /dev/videoN]"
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

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "═══════════════════════════════════════════════════"
echo "  slam_project – GTSAM Fusion Bringup"
echo "  Camera mode : $CAMERA_MODE"
if [ "$CAMERA_MODE" = "mono" ]; then
    echo "  Camera      : $CAMERA_DEVICE"
else
    echo "  Left camera : $LEFT_CAMERA_DEVICE"
    echo "  Right camera: $RIGHT_CAMERA_DEVICE"
fi
echo "  Lidar       : $LIDAR_SERIAL @ $LIDAR_BAUD"
echo "  RViz        : $USE_RVIZ"
echo "  DDS         : $RMW_IMPLEMENTATION"
echo "═══════════════════════════════════════════════════"
echo ""

ros2 launch slam_bringup gtsam_fusion.launch.py \
    camera_mode:="$CAMERA_MODE" \
    camera_device:="$CAMERA_DEVICE" \
    left_camera_device:="$LEFT_CAMERA_DEVICE" \
    right_camera_device:="$RIGHT_CAMERA_DEVICE" \
    lidar_serial:="$LIDAR_SERIAL" \
    lidar_baudrate:="$LIDAR_BAUD" \
    use_rviz:="$USE_RVIZ"
