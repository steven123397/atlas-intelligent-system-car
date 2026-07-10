#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PROJECT_PYTHON="${PROJECT_PYTHON:-/usr/local/miniconda3/bin/python}"
SERIAL_DEVICE="${SERIAL_DEVICE:-/dev/ttyUSB0}"
PORT="${PORT:-9000}"

cd "${PROJECT_ROOT}"
mkdir -p tmp

pkill -f "[s]cripts/remote_control.py" 2>/dev/null || true
nohup "${PROJECT_PYTHON}" scripts/remote_control.py \
  --port "${PORT}" \
  --live \
  --serial "${SERIAL_DEVICE}" \
  > tmp/remote_control.log 2>&1 &

echo "remote-control pid=$!"
sleep 1
curl -s "http://127.0.0.1:${PORT}/api/status" || true
echo
echo "phone url: http://192.168.1.100:${PORT}"
echo "log: ${PROJECT_ROOT}/tmp/remote_control.log"
