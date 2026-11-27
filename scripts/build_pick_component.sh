#!/usr/bin/env bash
set -euo pipefail
package="${RBNX_PACKAGE_ROOT:-$PWD}"
repo="$(cd "$package/../.." && pwd)"
python="$package/rbnx-build/venv/bin/python"
if [[ ! -x "$python" ]]; then
  uv venv --python 3.11 "$package/rbnx-build/venv"
fi
uv pip install --python "$python" -r "$repo/scripts/requirements-pick.txt" "$(rbnx path robonix-api)"
if [[ "${1:-}" == mujoco ]]; then
  uv pip install --python "$python" 'mujoco>=3.3,<4'
fi
RBNX_CODEGEN_PYTHON="$python" rbnx codegen -p "$package" --mcp
