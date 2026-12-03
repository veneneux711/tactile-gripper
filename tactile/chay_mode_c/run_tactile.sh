#!/bin/bash
# Chay chuong trinh phat hien truot tren man hinh desktop cua Jetson (xem qua RustDesk / man hinh cam truc tiep).
# Dung: ./run_tactile.sh [--port /dev/ttyACM0] [cac tham so khac cua tactile_slip_detection.py]
cd "$(dirname "$0")"
export DISPLAY=${DISPLAY:-:0}
if [ -z "$XAUTHORITY" ]; then
  for f in /run/user/$(id -u)/gdm/Xauthority "$HOME/.Xauthority"; do [ -f "$f" ] && export XAUTHORITY="$f" && break; done
fi
exec python3 tactile_slip_detection.py "$@"
