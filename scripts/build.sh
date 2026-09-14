#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build phase: run rbnx codegen so atlas_bridge can import atlas_pb2 +
# lifecycle_pb2.
#
# No colcon step here, unlike the arm primitive: this package ships no ROS
# messages and vendors no ROS source tree. Its IDL is stock
# sensor_msgs/JointState, and its contracts are plain .toml — codegen reads
# those directly.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"
CLEAN="${RBNX_BUILD_CLEAN:-}"

if [[ "$CLEAN" == "1" ]]; then
    echo "[hand_ctl/build] clean: removing rbnx-build/"
    rm -rf rbnx-build
fi
mkdir -p rbnx-build/data

FLAGS=(--out-dir "$PKG/rbnx-build/codegen")
[[ "$CLEAN" == "1" ]] && FLAGS+=(--clean)
echo "[hand_ctl/build] rbnx codegen ${FLAGS[*]}"
rbnx codegen -p "$PKG" "${FLAGS[@]}"

touch "$PKG/rbnx-build/.rbnx-built"
echo "[hand_ctl/build] done."
