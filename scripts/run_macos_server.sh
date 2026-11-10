#!/bin/bash
set -e
script_directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
simulator_repository=$(cd "$script_directory/.." && pwd)
projects_directory=$(dirname "$simulator_repository")
export XR_MACOS_RUN_DIR=${XR_MACOS_RUN_DIR:-$simulator_repository/.local/macos}
case "${1:-}" in
  simulator)
    cd "$simulator_repository"
    exec bash "$script_directory/macos_env.sh" runtime python -u -m simulator_server.main \
      --config "$simulator_repository/configs/simulator_server.yaml"
    ;;
  telemetry)
    cd "$projects_directory/xr_research_telemetry_server"
    exec bash "$script_directory/macos_env.sh" telemetry python -u -m telemetry_server.main \
      --config "$XR_MACOS_RUN_DIR/telemetry-local.yaml"
    ;;
  teleop)
    exec bash "$script_directory/macos_env.sh" runtime python -u "$script_directory/macos_teleop_launcher.py"
    ;;
  *) echo 'Usage: bash scripts/run_macos_server.sh simulator|telemetry|teleop' >&2; exit 2 ;;
esac
