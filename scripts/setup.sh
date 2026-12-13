#!/usr/bin/env bash
# Usage: bash scripts/setup.sh
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "$(uname -s)" in
    Darwin) exec bash "$SCRIPT_DIR/setup-unix.sh" macos "$@" ;;
    Linux) exec bash "$SCRIPT_DIR/setup-unix.sh" linux "$@" ;;
    *) printf 'Unsupported OS. Use scripts\\setup-windows.ps1 on Windows.\n' >&2; exit 1 ;;
esac
