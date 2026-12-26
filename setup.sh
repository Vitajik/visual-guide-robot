#!/usr/bin/env bash
# Run only in Ubuntu 24.04 with the ROS 2 Jazzy apt repository configured.
set -eo pipefail
cd "$(dirname "$0")"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "Install ROS 2 Jazzy first: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html"
  exit 1
fi
sudo apt update
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-cv-bridge ros-jazzy-rqt-image-view python3-venv python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
# Download YOLO before running Gazebo; no delay while the actor is walking.
python -c 'from ultralytics import YOLO; YOLO("yolov8n.pt")'
python /usr/bin/colcon build --symlink-install
echo "Ready. Run: bash run.sh"
