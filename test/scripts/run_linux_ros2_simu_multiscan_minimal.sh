#!/usr/bin/env bash

# Minimal ROS2 multiScan simulation
# Uses the existing sick_scan_xd simulation framework.
# Listen-only mode, without SOPAS emulator.

set -Eeo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SICK_WS="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"

cd "${SICK_WS}"

echo "=================================================="
echo " SICK multiScan ROS2 minimal simulation"
echo " Workspace: ${SICK_WS}"
echo "=================================================="

# Source ROS2 environment
if [ -z "${ROS_DISTRO:-}" ]; then
    echo "ERROR: ROS2 environment not sourced."
    exit 1
fi

source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "${SICK_WS}/install/setup.bash"

# Existing working simulator configuration
CFG_FILE="${SICK_WS}/src/sick_scan_xd/test/docker/data/multiscan_compact_listen_only_cfg.json"

if [ ! -f "${CFG_FILE}" ]; then
    echo "ERROR: Configuration file not found: ${CFG_FILE}"
    exit 1
fi

echo "Configuration: ${CFG_FILE}"
echo "Starting multiScan listen-only simulation..."

python3 "${SICK_WS}/src/sick_scan_xd/test/docker/python/sick_scan_xd_simu.py" \
    --ros=lyrical \
    --api=none \
    --run_rviz=0 \
    --cfg="${CFG_FILE}"

status=$?

echo "=================================================="
echo "multiScan simulation exit status: ${status}"
echo "=================================================="

exit "${status}"

