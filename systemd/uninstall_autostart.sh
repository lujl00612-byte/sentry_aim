#!/usr/bin/env bash
set -euo pipefail

SERVICE_NAME="rm-auto-aim.service"
SERVICE_DST="/etc/systemd/system/$SERVICE_NAME"

if [ "${EUID:-$(id -u)}" -ne 0 ]; then
  exec sudo "$0" "$@"
fi

systemctl disable --now "$SERVICE_NAME" 2>/dev/null || true
rm -f "$SERVICE_DST"
systemctl daemon-reload
echo "已停止并移除开机自启动: $SERVICE_NAME"
