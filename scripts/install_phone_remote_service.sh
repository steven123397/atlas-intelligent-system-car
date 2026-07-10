#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/HwHiAiUser/intelligent-car}"
PROJECT_PYTHON="${PROJECT_PYTHON:-/usr/local/miniconda3/bin/python}"
SERIAL_DEVICE="${SERIAL_DEVICE:-/dev/ttyUSB0}"
PORT="${PORT:-9000}"
SERVICE_PATH="/etc/systemd/system/smartcar-remote.service"

if [[ "$(id -u)" -ne 0 ]]; then
  echo "error: run as root" >&2
  exit 1
fi

pkill -f "[s]cripts/remote_control.py" 2>/dev/null || true

cat > "${SERVICE_PATH}" <<EOF
[Unit]
Description=SmartCar phone remote control web service
After=network-online.target

[Service]
Type=simple
WorkingDirectory=${PROJECT_ROOT}
ExecStart=${PROJECT_PYTHON} ${PROJECT_ROOT}/scripts/remote_control.py --port ${PORT} --live --serial ${SERIAL_DEVICE}
Restart=on-failure
RestartSec=2
User=root

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable smartcar-remote.service
systemctl restart smartcar-remote.service
systemctl --no-pager --full status smartcar-remote.service || true
echo "phone url: http://192.168.1.100:${PORT}"
