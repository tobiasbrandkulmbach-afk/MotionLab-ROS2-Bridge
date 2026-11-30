#!/bin/bash
# RViz of the Motion Lab as a web page: RViz on a virtual display (Xvfb, software OpenGL),
# x11vnc on localhost, noVNC/websockify on the lab address. Started by motionlab-rviz-web.service, installed as /opt/motionlab-ros2/rviz_web.sh.
#   http://192.168.90.101:6080/vnc.html?autoconnect=true&resize=scale
source /etc/profile.d/motionlab-ros2.sh    # before set -u: the ROS setup scripts use unset variables
set -euo pipefail

DISPLAY_NR=${DISPLAY_NR:-99}
WIDTH=${WIDTH:-1280}
HEIGHT=${HEIGHT:-720}
FPS=${FPS:-10}
VNC_PORT=${VNC_PORT:-5999}
WEB_ADDR=${WEB_ADDR:-192.168.90.101:6080}
export DISPLAY=:${DISPLAY_NR}
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=${LP_NUM_THREADS:-2}      # render threads of the software OpenGL (llvmpipe)

pids=()
stop() { kill "${pids[@]}" 2>/dev/null || true; wait || true; rm -f "${CONFIG:-}"; }
trap stop EXIT INT TERM

Xvfb "${DISPLAY}" -screen 0 "${WIDTH}x${HEIGHT}x24" -nolisten tcp & pids+=($!)
for _ in $(seq 50); do [ -e "/tmp/.X11-unix/X${DISPLAY_NR}" ] && break; sleep 0.1; done

# configuration of the package, with the window filling the screen (no window manager) and fewer frames:
# software rendering costs CPU, and the bridge on the same server has to keep its 100 Hz
CONFIG=$(mktemp --suffix=.rviz)
sed "s/^    Frame Rate: .*/    Frame Rate: ${FPS}/" \
    "$(ros2 pkg prefix motionlab_description)/share/motionlab_description/rviz/motionlab.rviz" > "${CONFIG}"
cat >> "${CONFIG}" <<GEOMETRY
Window Geometry:
  X: 0
  Y: 0
  Width: ${WIDTH}
  Height: ${HEIGHT}
  Hide Left Dock: false
  Hide Right Dock: true
GEOMETRY
ros2 run rviz2 rviz2 -d "${CONFIG}" & pids+=($!)
x11vnc -display "${DISPLAY}" -localhost -rfbport "${VNC_PORT}" -forever -shared -nopw -quiet & pids+=($!)
websockify --web /usr/share/novnc "${WEB_ADDR}" "localhost:${VNC_PORT}" & pids+=($!)

wait -n "${pids[@]}"    # one of them ended: stop all, systemd restarts the service
