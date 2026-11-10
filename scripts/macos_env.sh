#!/bin/bash
# Execute a command in a clean macOS ROS environment; does not alter the caller.
set -e
environment_kind=${1:-}
case "$environment_kind" in
  runtime) environment_name=xr_research_runtime ;;
  telemetry|build) environment_name=xr_research_telemetry ;;
  *) echo 'Usage: bash scripts/macos_env.sh runtime|telemetry|build COMMAND [ARGS...]' >&2; exit 2 ;;
esac
shift
if [[ $# -eq 0 || $(uname -s) != Darwin || $(uname -m) != arm64 ]]; then
  echo 'A command and an Apple Silicon Mac are required.' >&2; exit 2
fi
script_directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
simulator_repository=$(cd "$script_directory/.." && pwd)
projects_directory=$(dirname "$simulator_repository")
export CASBOT_WS=${CASBOT_WS:-$projects_directory/casbot_ws}
export XR_MACOS_RUN_DIR=${XR_MACOS_RUN_DIR:-$simulator_repository/.local/macos}
conda_root=${XR_CONDA_ROOT:-$HOME/miniconda3}
# Do not inherit a Linux workspace, temporary overlay, or another ROS environment.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH ROS_PACKAGE_PATH
unset DYLD_LIBRARY_PATH LD_LIBRARY_PATH ROS_WORKSPACE_SETUP
source "$conda_root/etc/profile.d/conda.sh"
conda activate "$environment_name"
if [[ "$environment_kind" != build ]]; then
  if [[ ! -f "$CASBOT_WS/install_macos/local_setup.bash" ]]; then
    echo 'Mac messages are missing. Run scripts/build_macos_messages.sh first.' >&2; exit 1
  fi
  source "$CASBOT_WS/install_macos/local_setup.bash"
  if [[ "$environment_kind" == runtime ]]; then
    export PYTHONPATH="$simulator_repository/src:${PYTHONPATH:-}"
  else
    export PYTHONPATH="$projects_directory/xr_research_telemetry_server/src:${PYTHONPATH:-}"
  fi
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-73}
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$XR_MACOS_RUN_DIR/ros-logs"
mkdir -p "$ROS_LOG_DIR"
exec "$@"
