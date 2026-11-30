#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-102}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
python "$here/map2_navigation.py" "$@" &
navigation=$!
rviz2 -d "$here/map2.rviz" &
viewer=$!
trap 'kill -TERM "$viewer" 2>/dev/null || true; kill -TERM "$navigation" 2>/dev/null || true; wait "$navigation" 2>/dev/null || true' EXIT
wait -n "$navigation" "$viewer"
