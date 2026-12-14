#!/usr/bin/env bash
# Launch Gazebo + SLAM + Nav2 + RViz2 + autonomous exploration in one command.
# Usage: ./scripts/run_demo.sh [POLICY] [--world house|world] [--duration SEC] [--seed N] [--headless] [--software-gl]
set -euo pipefail

POLICY="info_gain"
WORLD="house"
DURATION="300.0"
SEED="42"
HEADLESS="false"
USE_RVIZ="true"
SOFTWARE_GL="${LIBGL_ALWAYS_SOFTWARE:-0}"
POLICY_SET="false"

usage() {
  cat <<'EOF'
Usage: ./scripts/run_demo.sh [POLICY] [OPTIONS]

Run Gazebo, slam_toolbox, Nav2, RViz2, and explorer_node together in Docker.
If RViz fails to start with hardware OpenGL, it automatically retries with
LIBGL_ALWAYS_SOFTWARE=1.

Arguments:
  POLICY              Exploration policy (default: info_gain)
                      Choices: random_walk, random_frontier, nearest_frontier, info_gain, temporary_goal

Options:
  --world NAME        Simulation world: house or world (default: house)
  --duration SEC      Experiment duration budget in seconds (default: 300.0)
  --seed N            Policy RNG seed (default: 42)
  --headless          Run without Gazebo GUI and RViz2
  --software-gl       Force software OpenGL rendering (LIBGL_ALWAYS_SOFTWARE=1)
  -h, --help          Show this help message
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --headless)
      HEADLESS="true"
      USE_RVIZ="false"
      shift
      ;;
    --software-gl)
      SOFTWARE_GL="1"
      shift
      ;;
    --world)
      WORLD="${2:?Missing value for --world}"
      shift 2
      ;;
    --duration)
      DURATION="${2:?Missing value for --duration}"
      shift 2
      ;;
    --seed)
      SEED="${2:?Missing value for --seed}"
      shift 2
      ;;
    -*)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
    *)
      if [ "${POLICY_SET}" = "true" ]; then
        echo "Unexpected argument: $1" >&2
        usage >&2
        exit 2
      fi
      POLICY="$1"
      POLICY_SET="true"
      shift
      ;;
  esac
done

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ "${HEADLESS}" = "false" ] && command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

docker compose -f "${REPO_ROOT}/docker-compose.yml" run --rm \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-76}" \
  -e LIBGL_ALWAYS_SOFTWARE="${SOFTWARE_GL}" \
  -e DEMO_POLICY="${POLICY}" \
  -e DEMO_WORLD="${WORLD}" \
  -e DEMO_SEED="${SEED}" \
  -e DEMO_DURATION="${DURATION}" \
  -e DEMO_HEADLESS="${HEADLESS}" \
  -e DEMO_USE_RVIZ="${USE_RVIZ}" \
  dev \
  bash -c '
    set -euo pipefail
    if [ ! -f /ws/install/setup.bash ]; then
      colcon build --symlink-install
    fi
    set +u
    source /ws/install/setup.bash
    set -u

    LAUNCH_PGID=""
    start_base() {
      echo "Starting base stack (LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-0})... logs: /tmp/base_launch.log"
      setsid ros2 launch ig_slam_bringup base.launch.py \
        headless:="${DEMO_HEADLESS}" use_rviz:="${DEMO_USE_RVIZ}" world:="${DEMO_WORLD}" \
        >/tmp/base_launch.log 2>&1 &
      LAUNCH_PGID=$!
    }

    stop_base() {
      [ -n "${LAUNCH_PGID}" ] || return 0
      kill -TERM -"${LAUNCH_PGID}" 2>/dev/null || true
      for _ in 1 2 3 4 5; do
        kill -0 -"${LAUNCH_PGID}" 2>/dev/null || break
        sleep 1
      done
      kill -KILL -"${LAUNCH_PGID}" 2>/dev/null || true
      LAUNCH_PGID=""
    }

    trap stop_base EXIT INT TERM

    if [ "${DEMO_HEADLESS}" = "false" ] && [ "${LIBGL_ALWAYS_SOFTWARE:-0}" != "1" ]; then
      if command -v glxinfo >/dev/null 2>&1; then
        glx_out="$(glxinfo -B 2>&1 || true)"
        if ! glxinfo -B >/dev/null 2>&1 || echo "${glx_out}" | grep -qiE "Failed to query drm device|failed to create dri3 screen|failed to load driver|Accelerated: no"; then
          echo "Hardware OpenGL unavailable in container; falling back to LIBGL_ALWAYS_SOFTWARE=1."
          export LIBGL_ALWAYS_SOFTWARE=1
        fi
      fi
    fi

    echo "=== Demo: policy=${DEMO_POLICY}, world=${DEMO_WORLD}, seed=${DEMO_SEED}, duration=${DEMO_DURATION}s, headless=${DEMO_HEADLESS} ==="
    start_base

    # base.launch.py starts rviz2 after 4s; verify OpenGL actually initializes, else retry with software GL.
    if [ "${DEMO_HEADLESS}" = "false" ] && [ "${LIBGL_ALWAYS_SOFTWARE:-0}" != "1" ]; then
      rviz_ok=false
      for _ in $(seq 1 15); do
        if grep -qE "rviz2.*process has died|Could not initialize OpenGL|Failed to create an OpenGL context|Ogre::RenderingAPIException|failed to load driver" /tmp/base_launch.log 2>/dev/null; then
          break
        fi
        if pgrep -x rviz2 >/dev/null 2>&1 && grep -qE "\[rviz2.*\]: OpenGl version:" /tmp/base_launch.log 2>/dev/null; then
          rviz_ok=true
          break
        fi
        sleep 1
      done

      if [ "${rviz_ok}" != "true" ]; then
        echo "RViz did not initialize with hardware OpenGL; retrying with LIBGL_ALWAYS_SOFTWARE=1..."
        stop_base
        export LIBGL_ALWAYS_SOFTWARE=1
        start_base
      fi
    fi

    ros2 launch ig_slam_exploration explore.launch.py \
      policy:="${DEMO_POLICY}" policy_seed:="${DEMO_SEED}" experiment_duration_sec:="${DEMO_DURATION}"
  '
