#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
if [[ ! -f install/setup.bash || ! -f .venv/bin/activate || ! -f yolov8n.pt ]]; then
  echo "Run bash setup.sh first."
  exit 1
fi
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install/setup.bash
# Allow ROS-executed Python nodes to locate the venv packages too.
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):${PYTHONPATH:-}"
exec ros2 launch visual_guide guide.launch.py weights:="$PWD/yolov8n.pt" "$@"
