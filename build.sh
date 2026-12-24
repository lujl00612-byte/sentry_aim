#!/usr/bin/env bash
set -e
if [ -f /home/zm/pb2025_sentry_ws/script/setup_jazzy_env.sh ]; then
  JAZZY_ENV_SKIP_WORKSPACE=1 source /home/zm/pb2025_sentry_ws/script/setup_jazzy_env.sh
fi
colcon build --symlink-install --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DUSE_OPENVINO=ON \
  -DSophus_DIR=/usr/local/share/sophus/cmake
