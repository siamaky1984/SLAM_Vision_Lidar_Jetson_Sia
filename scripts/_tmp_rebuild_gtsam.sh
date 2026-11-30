#!/usr/bin/env bash
# Rebuild the ORB-SLAM3-dependent packages inside the orb_slam conda env.
set -euo pipefail

source /home/sia/miniconda3/etc/profile.d/conda.sh
conda activate orb_slam

cd /home/sia/SLAM/SIA_SLAM/slam_project/ros2_ws
export AMENT_TRACE_SETUP_FILES=""
export AMENT_PYTHON_EXECUTABLE=""
source /opt/ros/humble/setup.bash

colcon build \
    --packages-select orbslam3 orb_slam3_wrapper camera_launch slam_bringup gtsam_fusion \
    --event-handlers console_direct+
