#!/usr/bin/env bash
# Must be sourced into an interactive shell:
#   source config/run_env.sh
# NOTE: Never use `set -euo pipefail` in a script meant to be sourced,
# because ROS 2 setup.bash references optional/unset env vars and would kill the shell.

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "[mindvision_env] ERROR: Please source this script instead of executing it:"
  echo "  source ${0}"
  exit 1
fi

_MV_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_MV_ROOT_DIR="$(cd "${_MV_SCRIPT_DIR}/.." && pwd)"

if [[ -z "${ROS_DISTRO:-}" ]]; then
  for _distro in humble jazzy iron; do
    if [[ -f "/opt/ros/${_distro}/setup.bash" ]]; then
      # shellcheck disable=SC1090
      source "/opt/ros/${_distro}/setup.bash"
      break
    fi
  done
  unset _distro
fi

if [[ -f "${_MV_ROOT_DIR}/ros2_ws/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${_MV_ROOT_DIR}/ros2_ws/install/setup.bash"
else
  echo "[mindvision_env] WARNING: ${_MV_ROOT_DIR}/ros2_ws/install/setup.bash not found (did you run colcon build?)."
fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${_MV_SCRIPT_DIR}/cyclonedds.xml"
export ROS_DISABLE_LOANED_MESSAGES=0

if [[ -n "${MVSDK_ROOT:-}" ]]; then
  for _libdir in "${MVSDK_ROOT}/lib" "${MVSDK_ROOT}/lib/x64" "${MVSDK_ROOT}/lib/arm64"; do
    if [[ -d "${_libdir}" && ":${LD_LIBRARY_PATH:-}:" != *":${_libdir}:"* ]]; then
      export LD_LIBRARY_PATH="${_libdir}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
    fi
  done
  unset _libdir
fi

echo "[mindvision_env] ROS_DISTRO=${ROS_DISTRO:-unknown}"
echo "[mindvision_env] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
echo "[mindvision_env] CYCLONEDDS_URI=${CYCLONEDDS_URI}"
echo "[mindvision_env] ROS_DISABLE_LOANED_MESSAGES=${ROS_DISABLE_LOANED_MESSAGES}"

if ! pgrep -x "iox-roudi" >/dev/null 2>&1; then
  echo "[mindvision_env] WARNING: iox-roudi is not running yet."
  echo "  Start it in Terminal 1 first:"
  echo "  iox-roudi -c ${_MV_SCRIPT_DIR}/roudi_config.toml"
fi

unset _MV_SCRIPT_DIR _MV_ROOT_DIR
