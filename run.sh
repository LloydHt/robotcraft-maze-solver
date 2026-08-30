#!/usr/bin/env bash
set -euo pipefail

MODE="${1:-pro}"
IMAGE_NAME="robotcraft_maze:noetic"

case "$MODE" in
  basic)
    LAUNCH_FILE="maze_BASIC.launch"
    ;;
  pro)
    LAUNCH_FILE="maze_PRO.launch"
    ;;
  *)
    echo "Usage: ./run.sh [basic|pro]"
    echo "Examples:"
    echo "  ./run.sh basic"
    echo "  ./run.sh pro"
    exit 1
    ;;
esac

if ! command -v docker >/dev/null 2>&1; then
  echo "Docker is not installed or not in PATH."
  exit 1
fi

if command -v xhost >/dev/null 2>&1; then
  xhost +local:root >/dev/null 2>&1 || true
fi

docker build -t "$IMAGE_NAME" .

docker run -it --rm \
  --name "robotcraft_maze_${MODE}" \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD":/catkin_ws/src/robotcraft_maze \
  -w /catkin_ws \
  "$IMAGE_NAME" \
  bash -lc "source /opt/ros/noetic/setup.bash && cd /catkin_ws && catkin_make && source devel/setup.bash && roslaunch robotcraft_maze ${LAUNCH_FILE}"
