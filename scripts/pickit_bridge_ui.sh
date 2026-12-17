#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PICKIT_REPO="$(cd "${SCRIPT_DIR}/.." && pwd)"

export PICKIT_BRIDGE_SCRIPT="${SCRIPT_DIR}/pickit_bridge.sh"
exec python3 "${PICKIT_REPO}/ui/pickit_bridge_ui.py" "$@"
