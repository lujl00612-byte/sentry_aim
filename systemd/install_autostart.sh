#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVICE_NAME="rm-auto-aim.service"
SERVICE_SRC="$SCRIPT_DIR/$SERVICE_NAME"
SERVICE_DST="/etc/systemd/system/$SERVICE_NAME"

if [ "${EUID:-$(id -u)}" -ne 0 ]; then
  exec sudo "$0" "$@"
fi

install -m 0644 "$SERVICE_SRC" "$SERVICE_DST"
systemctl daemon-reload
systemctl enable "$SERVICE_NAME"

echo "已安装并启用开机自启动: $SERVICE_NAME"
if [ "${1:-}" = "--now" ]; then
  systemctl restart "$SERVICE_NAME"
  systemctl --no-pager -l status "$SERVICE_NAME" || true
else
  echo "提示：如果当前终端已经手动运行了 ./run_sentry.sh，请先 Ctrl+C 停止，再执行："
  echo "  sudo systemctl start $SERVICE_NAME"
  echo "查看实时日志："
  echo "  journalctl -u $SERVICE_NAME -f"
fi
