#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="${PORT:-8080}"

set +u
source /opt/ros/humble/setup.bash
if [ -f /root/amr_ws/install/setup.bash ]; then
  source /root/amr_ws/install/setup.bash
fi
set -u

if ! python3 -c "import amr_fleet_msgs.action" 2>/dev/null; then
  echo "[ERROR] 找不到 amr_fleet_msgs，请先执行 colcon build。" >&2
  exit 1
fi

if ! python3 -c "import fastapi, uvicorn, websockets" 2>/dev/null; then
  echo "[ERROR] 缺少 Python 依赖，请先执行: pip3 install --no-cache-dir fastapi uvicorn websockets" >&2
  exit 1
fi

cd "$SCRIPT_DIR"
echo "Starting AMR v3.0 Fleet Console on http://0.0.0.0:${PORT}"
exec python3 -m uvicorn backend:app --host 0.0.0.0 --port "$PORT"
