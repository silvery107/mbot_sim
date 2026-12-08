#!/bin/bash
# Optional noVNC desktop for the "vnc" compose profile.
# Open http://localhost:6080/vnc.html and run GUI tools (gz sim -g, rviz2) there.
set -euo pipefail

display="${DISPLAY:-:1}"
Xvfb "${display}" -screen 0 "${VNC_GEOMETRY:-1600x900}x24" -nolisten tcp &

for _ in $(seq 100); do
  [ -e "/tmp/.X11-unix/X${display#:}" ] && break
  sleep 0.1
done

fluxbox > /dev/null 2>&1 &
x11vnc -display "${display}" -rfbport 5900 -localhost -forever -shared -nopw -quiet &
exec websockify --web /usr/share/novnc 6080 localhost:5900
