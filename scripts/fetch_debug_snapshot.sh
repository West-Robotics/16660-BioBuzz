#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

if [ "$#" -lt 1 ] || [ "$#" -gt 2 ]; then
    echo "Usage: bash scripts/fetch_debug_snapshot.sh <10-character Debug hash> [output-directory]" >&2
    exit 2
fi

CODE="$(printf '%s' "$1" | tr '[:lower:]' '[:upper:]')"
if ! printf '%s' "$CODE" | grep -qE '^[ABCDEFGHIJKLMNOPQRSTUVWXYZ234567]{10}$'; then
    echo "Invalid Debug hash. Copy the ten base32 characters shown in BioBuzz TeleOp." >&2
    exit 2
fi
OUTPUT_DIR="${2:-$PROJECT_DIR/debug-snapshots/$CODE}"

ADB=""
SDK_DIR="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-}}"
if [ -n "$SDK_DIR" ] && [ -x "$SDK_DIR/platform-tools/adb" ]; then
    ADB="$SDK_DIR/platform-tools/adb"
elif command -v adb >/dev/null 2>&1; then
    ADB="$(command -v adb)"
else
    echo "adb not found. Set ANDROID_HOME or add platform-tools to PATH." >&2
    exit 1
fi

DEVICE_COUNT="$("$ADB" devices | grep -cE '^[^[:space:]]+[[:space:]]+device[[:space:]]*$' || true)"
if [ "$DEVICE_COUNT" -eq 0 ]; then
    echo "No Control Hub is connected. The Debug hash identifies an on-hub report; it does not contain the report." >&2
    exit 1
fi
if [ "$DEVICE_COUNT" -gt 1 ] && [ -z "${ANDROID_SERIAL:-}" ]; then
    echo "Multiple Android devices found. Set ANDROID_SERIAL to the Control Hub serial." >&2
    exit 1
fi

REMOTE_ROOT="/sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/blackbox"
MATCHES=()
for attempt in 1 2 3 4 5; do
    while IFS= read -r path; do
        [ -n "$path" ] && MATCHES+=("$path")
    done <<< "$("$ADB" shell "find '$REMOTE_ROOT' -type f -name 'debug-$CODE.json' 2>/dev/null" | tr -d '\r')"
    [ "${#MATCHES[@]}" -gt 0 ] && break
    [ "$attempt" -lt 5 ] && sleep 1
done

if [ "${#MATCHES[@]}" -eq 0 ]; then
    echo "No report named debug-$CODE.json was found on this Control Hub." >&2
    echo "Check the code, capture again with D-pad Down, and confirm the hub still has that session." >&2
    exit 1
fi
if [ "${#MATCHES[@]}" -gt 1 ]; then
    echo "More than one report matches $CODE; refusing to guess:" >&2
    printf '  %s\n' "${MATCHES[@]}" >&2
    exit 1
fi

REMOTE_REPORT="${MATCHES[0]}"
REMOTE_SESSION="${REMOTE_REPORT%/*}"
mkdir -p "$OUTPUT_DIR"
"$ADB" pull "$REMOTE_REPORT" "$OUTPUT_DIR/debug-$CODE.json"
if "$ADB" shell "test -f '$REMOTE_SESSION/state.jsonl'"; then
    "$ADB" pull "$REMOTE_SESSION/state.jsonl" "$OUTPUT_DIR/state.jsonl"
fi

echo "Debug hash: $CODE"
echo "Report:     $OUTPUT_DIR/debug-$CODE.json"
if [ -f "$OUTPUT_DIR/state.jsonl" ]; then
    echo "History:    $OUTPUT_DIR/state.jsonl"
fi
echo "The report identifies the exact build and captured state; video and observed wheel motion are still separate evidence."
