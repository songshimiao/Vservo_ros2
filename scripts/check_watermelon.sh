#!/usr/bin/env bash
# No camera/robot/Web start. Build, isolated offline regression and weight load only.
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo '需要在 Jetson 原生 ROS Humble 终端运行；GVFS 挂载端不能代替远端验证。' >&2
  exit 2
fi
set +u
source /opt/ros/humble/setup.bash
set -u
colcon build --symlink-install --packages-select vservo_ros2
set +u
source install/local_setup.bash
set -u
export ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
bash scripts/test_offline.sh
python3 -m vservo_ros2.yolo_check --load
python3 -m vservo_ros2.yolo_check --load --target watermelon_center
