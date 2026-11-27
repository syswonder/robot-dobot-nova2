#!/usr/bin/env bash
set -euo pipefail
package="${RBNX_PACKAGE_ROOT:-$PWD}"
repo="$(cd "$package/../.." && pwd)"
export ROBONIX_PICK_CONFIG_ROOT="${ROBONIX_PICK_CONFIG_ROOT:-$repo}"
export PYTHONPATH="$repo/lib:$package/rbnx-build/codegen/proto_gen:$package/rbnx-build/codegen/robonix_mcp_types${PYTHONPATH:+:$PYTHONPATH}"
if [[ "$1" == mujoco_* ]]; then
  export MUJOCO_GL="${MUJOCO_GL:-egl}"
  exec "$package/rbnx-build/venv/bin/python" -m robonix_pick_pilot.mujoco_provider "$1" "$package"
fi
exec "$package/rbnx-build/venv/bin/python" -m robonix_pick_pilot.provider "$1" "$package"
