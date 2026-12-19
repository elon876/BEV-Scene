#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 1 || ! -f "$1/keyframes.csv" ]]; then
  echo "Usage: bash scripts/rebuild_map.sh RUN_DIR [geo|rgb] [corrected|odom|keyframe] [VOXEL_METRES] [OUT.pcd]" >&2
  exit 2
fi
root=$(cd "$(dirname "$0")/.." && pwd)
run=$1
cloud=${2:-geo}
poses=${3:-corrected}
resolution=${4:-0.05}
out=${5:-"$run/map_${cloud}_${poses}.pcd"}
build=${BEV_MAP_BUILD_DIR:-"$root/build-map"}
if [[ ! -f "$build/CMakeCache.txt" ]]; then
  cmake -S "$root" -B "$build" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
fi
cmake --build "$build" --target export_map -j2
exec "$build/export_map" --loop-dir "$run" --cloud "$cloud" --poses "$poses" --resolution "$resolution" --out "$out"
