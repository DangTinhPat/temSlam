#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-102}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
config="$here/map2.rviz"
for argument in "$@"; do
  if [[ "$argument" == "--lidar-2d" ]]; then
    config="$(mktemp --suffix=.rviz /tmp/bmap1_lidar_navigation.XXXXXX)"
    sed -e 's/Map2 - observed ToF map/bmap1 - LiDAR occupancy map/' \
        -e 's/confirmed ToF/confirmed LiDAR/' -e 's@/tof_overlay@/lidar_overlay@' \
        -e 's/Map2 navigation/LiDAR navigation/' \
        -e '/Name: LiDAR scan/{n;s/Enabled: false/Enabled: true/;}' \
        -e '/Name: DWA candidate trajectories/{n;s/Enabled: false/Enabled: true/;}' \
        "$here/map2.rviz" > "$config"
    break
  fi
done
python "$here/map2_navigation.py" "$@" &
navigation=$!
rviz2 -d "$config" &
viewer=$!
cleanup() {
  kill -TERM "$viewer" 2>/dev/null || true
  kill -TERM "$navigation" 2>/dev/null || true
  wait "$navigation" 2>/dev/null || true
  if [[ "$config" != "$here/map2.rviz" ]]; then
    rm -- "$config"
  fi
}
trap cleanup EXIT
wait -n "$navigation" "$viewer"
