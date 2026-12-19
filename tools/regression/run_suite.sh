#!/usr/bin/env bash
set -euo pipefail

cd /root/amr_ws
set +u
source /opt/ros/humble/setup.bash
source /root/amr_ws/install/setup.bash
set -u

if pgrep -x gzserver >/dev/null 2>&1; then
  echo "[ERROR] Detected running gzserver. Please stop existing sim/nav stack first to avoid port 11345 and /cmd_vel conflicts."
  exit 1
fi

python3 /root/amr_ws/tools/regression/generate_maps.py
exec python3 /root/amr_ws/tools/regression/run_regression.py "$@"
