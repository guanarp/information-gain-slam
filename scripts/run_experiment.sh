#!/usr/bin/env bash
# One Compose container owns this run and all its child processes.
set -euo pipefail
cd "$(dirname "$0")/.."
exec docker compose run --rm -T --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}" -e GZ_PARTITION="ig_slam_${UID}_$$" \
  dev python3 -u scripts/run_experiment.py "$@"
