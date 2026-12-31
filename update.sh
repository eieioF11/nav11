#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

MODE="real"
RUN_ROSDEP="auto"
CLEAN_SIM=false
ROS_DISTRO_NAME="${ROS_DISTRO:-jazzy}"

usage() {
  cat <<'EOF'
Usage: ./update.sh [OPTIONS]

Configure and update the nav11 ROS 2 workspace repositories.

Options:
  --real          Setup for real robot (default). Imports nav11.repos only.
                  If src/ign_gazebo_sim already exists, adds COLCON_IGNORE to skip building it.
  --sim           Setup for simulation. Imports nav11.repos and nav11_sim.repos (ign_gazebo_sim).
  --clean-sim     Remove src/ign_gazebo_sim when running in --real mode.
  --rosdep        Run apt/rosdep dependency installation on host.
  --skip-rosdep   Skip host rosdep installation (useful when building inside Docker).
  -h, --help      Show this help message.

Examples:
  ./update.sh --real
  ./update.sh --sim
  ./update.sh --sim --skip-rosdep
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --real)
      MODE="real"
      shift
      ;;
    --sim)
      MODE="sim"
      shift
      ;;
    --clean-sim)
      CLEAN_SIM=true
      shift
      ;;
    --rosdep)
      RUN_ROSDEP="yes"
      shift
      ;;
    --skip-rosdep)
      RUN_ROSDEP="no"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage
      exit 1
      ;;
  esac
done

mkdir -p src

echo "[nav11] Mode: ${MODE}"
echo "[nav11] Importing core repositories from nav11.repos..."
vcs import --recursive < nav11.repos

if [[ "${MODE}" == "sim" ]]; then
  echo "[nav11] Importing simulation repositories from nav11_sim.repos..."
  vcs import --recursive < nav11_sim.repos
  rm -f src/ign_gazebo_sim/COLCON_IGNORE
else
  if [[ -d "src/ign_gazebo_sim" ]]; then
    if [[ "${CLEAN_SIM}" == true ]]; then
      echo "[nav11] Removing src/ign_gazebo_sim (--clean-sim)..."
      rm -rf src/ign_gazebo_sim
    else
      echo "[nav11] Real mode: marking src/ign_gazebo_sim with COLCON_IGNORE (use --clean-sim to remove)."
      touch src/ign_gazebo_sim/COLCON_IGNORE
    fi
  fi
fi

echo "[nav11] Pulling latest updates in src..."
vcs pull src

# Update git submodules recursively for cloned repositories
for repo in src/ros2_common_tools src/simple_slam; do
  if [[ -d "${repo}/.git" ]]; then
    git -C "${repo}" submodule update --init --recursive
  fi
done

if [[ "${RUN_ROSDEP}" == "auto" ]]; then
  if [[ -f "/opt/ros/${ROS_DISTRO_NAME}/setup.bash" ]] && command -v rosdep >/dev/null 2>&1; then
    RUN_ROSDEP="yes"
  else
    RUN_ROSDEP="no"
    echo "[nav11] Host ROS 2 (${ROS_DISTRO_NAME}) or rosdep not found; skipping host rosdep install."
    echo "[nav11] Use Docker Compose to build and run inside the container."
  fi
fi

if [[ "${RUN_ROSDEP}" == "yes" ]]; then
  echo "[nav11] Installing ROS dependencies via rosdep (${ROS_DISTRO_NAME})..."
  sudo apt-get update
  rosdep update
  rosdep install -yi --rosdistro "${ROS_DISTRO_NAME}" --from-paths src --ignore-src
fi

echo "[nav11] Workspace setup complete (mode=${MODE})."
