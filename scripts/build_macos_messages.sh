#!/bin/bash
set -e
script_directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
simulator_repository=$(cd "$script_directory/.." && pwd)
casbot_workspace=${CASBOT_WS:-$(dirname "$simulator_repository")/casbot_ws}
if [[ ! -f "$casbot_workspace/src/crb_ros_msg/package.xml" ]]; then
  echo "Missing crb_ros_msg source: $casbot_workspace" >&2; exit 1
fi
cd "$casbot_workspace"
exec bash "$script_directory/macos_env.sh" build colcon \
  --log-base "$casbot_workspace/log_macos" build \
  --base-paths "$casbot_workspace/src/crb_ros_msg" \
  --packages-select crb_ros_msg \
  --build-base "$casbot_workspace/build_macos" \
  --install-base "$casbot_workspace/install_macos" \
  --cmake-args -DBUILD_TESTING=OFF
