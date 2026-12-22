#!/usr/bin/env bash
set -e
export XDG_RUNTIME_DIR="/tmp/ros-runtime-$(id -u)"
mkdir -p "$XDG_RUNTIME_DIR"
chmod 700 "$XDG_RUNTIME_DIR"
source /drone-config/env.sh
exec "$@"
