#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

ROS_DISTRO="${ROS_DISTRO:-humble}"
# shellcheck disable=SC1091
set +u; source "/opt/ros/${ROS_DISTRO}/setup.bash"; set -u

if [[ ! -d "$PKG/rbnx-build/codegen" ]]; then
    echo "[hand_ctl/start] ERR: codegen output missing at $PKG/rbnx-build/codegen" >&2
    echo "[hand_ctl/start]      Run \`bash scripts/build.sh\` first." >&2
    exit 2
fi

# robonix_api: ask rbnx where its python package lives (installed alongside the
# Rust binaries), and fall back to the read-only mount in the container.
if ROBONIX_API="$(rbnx path robonix-api 2>/dev/null)"; then
    export PYTHONPATH="$ROBONIX_API:$PKG:${PYTHONPATH:-}"
else
    export PYTHONPATH="/root/workspace/refs/robonix/pylib/robonix-api:$PKG:${PYTHONPATH:-}"
fi
# robonix_api auto-bootstraps codegen paths from the caller frame, but be
# explicit so a bare `python3 -m hand_ctl.main` still finds atlas_pb2.
export PYTHONPATH="$PKG/rbnx-build/codegen/proto_gen:${PYTHONPATH:-}"

exec python3 -m hand_ctl.main
