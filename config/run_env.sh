#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${SCRIPT_DIR}/cyclonedds.xml"

# Ensure loaned messages are not disabled in environment
unset ROS_DISABLE_LOANED_MESSAGES || true

if [[ -f "${ROOT_DIR}/ros2_ws/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${ROOT_DIR}/ros2_ws/install/setup.bash"
fi

echo "[mindvision_env] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
echo "[mindvision_env] CYCLONEDDS_URI=${CYCLONEDDS_URI}"

if ! pgrep -x "iox-roudi" >/dev/null 2>&1; then
  echo "[mindvision_env] WARNING: iox-roudi is not running yet."
  echo "  Start it in another terminal first:"
  echo "  iox-roudi -c ${SCRIPT_DIR}/roudi_config.toml"
fi

