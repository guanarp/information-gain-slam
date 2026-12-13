#!/usr/bin/env bash
# Launch RViz first, then the recorded /clock and other topics in a second terminal.
set -euo pipefail
cd "$(dirname "$0")/.."
usage() { echo "Usage: $0 RUN_DIRECTORY [--rviz | --rate POSITIVE_NUMBER]"; }
if [[ ${1:-} == --help ]]; then usage; exit 0; fi
if (( $# < 1 )); then usage >&2; exit 2; fi
bag=$(realpath -e -- "$1/bag") || { echo "Missing run/bag directory" >&2; exit 2; }
shift
if [[ $bag != "$PWD/"* || ! -s "$bag/metadata.yaml" ]]; then
  echo "Expected a run inside this checkout with finalized bag/metadata.yaml" >&2
  exit 2
fi
files=("$bag"/*.mcap)
for file in "${files[@]}"; do
  [[ -s $file ]] || { echo "Missing or empty MCAP in $bag" >&2; exit 2; }
done
path="/ws/${bag#"$PWD/"}"
compose=(docker compose run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp
         -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}" dev)
if [[ $# == 1 && $1 == --rviz ]]; then
  exec "${compose[@]}" rviz2 -d /ws/src/ig_slam_bringup/rviz/benchmark_replay.rviz \
    --ros-args -p use_sim_time:=true
fi
rate=1
if (( $# )); then
  if [[ $# != 2 || $1 != --rate || ! $2 =~ ^[0-9]+([.][0-9]+)?$ || ! $2 =~ [1-9] ]]; then
    usage >&2
    exit 2
  fi
  rate=$2
fi
exec "${compose[@]}" ros2 bag play "$path" --rate "$rate"
