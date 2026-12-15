#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$PROJECT_DIR"

if [ "$#" -gt 1 ] || { [ "$#" -eq 1 ] && [ "$1" != "--deploy" ]; }; then
    echo "Usage: bash scripts/check_all.sh [--deploy]" >&2
    exit 2
fi

CARGO_DIR="${CARGO_HOME:-$HOME/.cargo}"
if [ -x "$CARGO_DIR/bin/cargo" ]; then
    export PATH="$CARGO_DIR/bin:$PATH"
    export BIORUST_CARGO="$CARGO_DIR/bin/cargo"
    export RUSTUP_TOOLCHAIN="1.98.1"
fi
if command -v python3 >/dev/null 2>&1; then
    export BIOBUZZ_PYTHON3="${BIOBUZZ_PYTHON3:-$(command -v python3)}"
fi

say() {
    printf '\n==> %s\n' "$*"
}

say "Checking Rust formatting"
cargo fmt --manifest-path TeamCode/rust/Cargo.toml -- --check

say "Checking shell script syntax"
bash -n scripts/deploy_to_hub.sh scripts/fetch_debug_snapshot.sh scripts/check_all.sh

say "Running all Rust tests, JVM tests, and the Android APK/native build"
./gradlew :TeamCode:cargoTest :TeamCode:testDebugUnitTest :TeamCode:assembleDebug --console=plain

say "Checking the source diff for whitespace errors"
git diff --check HEAD

say "All checks passed"
if [ "${1:-}" = "--deploy" ]; then
    bash scripts/deploy_to_hub.sh
fi
