#!/usr/bin/env bash
# rosdep init (when needed) and rosdep update for CI and the Docker build, tried several times:
# raw.githubusercontent.com sometimes answers HTTP 503 for a minute or two.
#
# Usage: rosdep_update_with_retry.sh ROS_DISTRO
set -euo pipefail

ROS_DISTRO_NAME="${1:?usage: rosdep_update_with_retry.sh ROS_DISTRO}"
ATTEMPTS="${ROSDEP_ATTEMPTS:-5}"
# The wait doubles after every failure: 15, 30, 60 and 120 s.
DELAY="${ROSDEP_RETRY_DELAY:-15}"
SOURCES_LIST="${ROSDEP_SOURCES_LIST:-/etc/ros/rosdep/sources.list.d/20-default.list}"

init_and_update() {
  if [[ ! -e "${SOURCES_LIST}" ]]; then
    rosdep init || return 1
  fi
  rosdep update --rosdistro "${ROS_DISTRO_NAME}"
}

for ((attempt = 1; attempt <= ATTEMPTS; attempt++)); do
  if init_and_update; then
    exit 0
  fi
  if ((attempt < ATTEMPTS)); then
    echo "rosdep update failed (attempt ${attempt}/${ATTEMPTS}); retrying in ${DELAY} s" >&2
    sleep "${DELAY}"
    DELAY=$((DELAY * 2))
  fi
done
echo "rosdep update failed after ${ATTEMPTS} attempts" >&2
exit 1
