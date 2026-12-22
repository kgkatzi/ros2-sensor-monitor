set -eo pipefail
cd "$(dirname "$0")/.."

GUI_ARGS=()
if [ -n "${DISPLAY:-}" ]; then
  xhost +local: >/dev/null 2>&1 || true
  GUI_ARGS+=(-e "DISPLAY=${DISPLAY}" -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix)
fi
if [ -d /dev/dri ]; then
  GUI_ARGS+=(--device /dev/dri)
fi

docker run -it --rm --name sensor_monitor_dev \
  -v "$(pwd)":/ws \
  "${GUI_ARGS[@]}" \
  ros2-sensor-monitor:humble