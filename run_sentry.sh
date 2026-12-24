#!/usr/bin/env bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f /home/zm/pb2025_sentry_ws/script/setup_jazzy_env.sh ]; then
  JAZZY_ENV_SKIP_WORKSPACE=1 source /home/zm/pb2025_sentry_ws/script/setup_jazzy_env.sh
fi
source "$SCRIPT_DIR/install/setup.bash"
exec ros2 launch rm_vision_bringup vision_bringup.launch.py "$@"
