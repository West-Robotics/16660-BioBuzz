#!/usr/bin/env bash
set -euo pipefail

PLATFORM="${1:?Usage: setup-unix.sh macos|linux}"
case "$PLATFORM" in
    macos|linux) ;;
    *) printf 'Unsupported platform: %s\n' "$PLATFORM" >&2; exit 1 ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$PROJECT_DIR"

RUST_TOOLCHAIN="1.98.1"
NDK_VERSION="27.3.13750724"
WORK_DIR="$(mktemp -d "${TMPDIR:-/tmp}/biobuzz-setup.XXXXXX")"
trap 'rm -rf -- "$WORK_DIR"' EXIT
mkdir -p "$WORK_DIR/rustup" "$WORK_DIR/android"

say() { printf '\033[0;34m==>\033[0m %s\n' "$*"; }
ok() { printf '\033[0;32m  OK\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m  WARN\033[0m %s\n' "$*"; }
die() { printf '\033[0;31m  ERROR\033[0m %s\n' "$*" >&2; exit 1; }

printf '======================================================================\n'
printf ' BioBuzz Rust/Android setup (%s)\n' "$PLATFORM"
printf '======================================================================\n'

say "Checking JDK 17+..."
if [ "$PLATFORM" = "macos" ] && [ -z "${JAVA_HOME:-}" ]; then
    if [ -x /usr/libexec/java_home ]; then
        JAVA_HOME="$(/usr/libexec/java_home 2>/dev/null || true)"
    fi
    if [ -z "${JAVA_HOME:-}" ]; then
        candidates=(
            "/Applications/Android Studio.app/Contents/jbr/Contents/Home"
            "$HOME/Applications/Android Studio.app/Contents/jbr/Contents/Home"
            "/opt/homebrew/opt/openjdk@17/libexec/openjdk.jdk/Contents/Home"
            "/usr/local/opt/openjdk@17/libexec/openjdk.jdk/Contents/Home"
        )
        for candidate in "${candidates[@]}"; do
            if [ -x "$candidate/bin/java" ]; then
                JAVA_HOME="$candidate"
                break
            fi
        done
    fi
fi
if [ -n "${JAVA_HOME:-}" ]; then
    export JAVA_HOME
    export PATH="$JAVA_HOME/bin:$PATH"
fi
command -v java >/dev/null 2>&1 || die "Install JDK 17 or newer, then re-run this script."
JAVA_VERSION_RAW="$(java -version 2>&1 | sed -n '1p')"
JAVA_MAJOR="$(java -version 2>&1 | sed -nE '1s/.*version "([0-9]+).*/\1/p')"
[[ "$JAVA_MAJOR" =~ ^[0-9]+$ ]] || die "Could not parse Java version: $JAVA_VERSION_RAW"
[ "$JAVA_MAJOR" -ge 17 ] || die "JDK 17+ is required; found: $JAVA_VERSION_RAW"
ok "$JAVA_VERSION_RAW"

say "Checking the host compiler and Python 3..."
if [ "$PLATFORM" = "macos" ]; then
    xcrun --find clang >/dev/null 2>&1 || die "Install Xcode Command Line Tools with: xcode-select --install"
else
    command -v cc >/dev/null 2>&1 || die "Install a host C compiler (build-essential on Debian/Ubuntu, gcc on Fedora)."
fi
PYTHON3="$(command -v python3 2>/dev/null || true)"
[ -n "$PYTHON3" ] || die "Install Python 3 and re-run this script."
"$PYTHON3" --version >/dev/null 2>&1 || die "python3 is present but cannot run: $PYTHON3"
export BIOBUZZ_PYTHON3="$PYTHON3"
ok "$("$PYTHON3" --version 2>&1)"

say "Configuring rustup $RUST_TOOLCHAIN and Android targets..."
CARGO_DIR="${CARGO_HOME:-$HOME/.cargo}"
export PATH="$CARGO_DIR/bin:$PATH"
if ! command -v rustup >/dev/null 2>&1; then
    command -v curl >/dev/null 2>&1 || die "curl is required to install rustup."
    curl --fail --location --retry 3 --proto '=https' --tlsv1.2 \
        https://sh.rustup.rs -o "$WORK_DIR/rustup/rustup-init.sh"
    sh "$WORK_DIR/rustup/rustup-init.sh" -y --profile minimal --default-toolchain none
    hash -r
fi
RUSTUP="$(command -v rustup 2>/dev/null || true)"
[ -n "$RUSTUP" ] || die "rustup installation completed but rustup is not available."
"$RUSTUP" toolchain install "$RUST_TOOLCHAIN" --profile minimal
"$RUSTUP" target add aarch64-linux-android armv7-linux-androideabi --toolchain "$RUST_TOOLCHAIN"
"$RUSTUP" override set "$RUST_TOOLCHAIN" --path "$PROJECT_DIR"
CARGO="$CARGO_DIR/bin/cargo"
[ -x "$CARGO" ] || die "Expected the rustup Cargo shim at $CARGO."
export BIORUST_CARGO="$CARGO"
export RUSTUP_TOOLCHAIN="$RUST_TOOLCHAIN"
ok "$($CARGO --version)"
ok "Repository override: $RUST_TOOLCHAIN"

say "Locating the Android SDK..."
SDK_DIR=""
if [ -f local.properties ]; then
    SDK_DIR="$(sed -n 's/^sdk\.dir=//p' local.properties | sed -n '1p')"
    SDK_DIR="${SDK_DIR//\\:/:}"
    SDK_DIR="${SDK_DIR//\\ / }"
    SDK_DIR="${SDK_DIR//\\\\/\\}"
fi
if [ -z "$SDK_DIR" ]; then
    SDK_DIR="${ANDROID_HOME:-${ANDROID_SDK_ROOT:-}}"
fi
if [ -z "$SDK_DIR" ]; then
    if [ "$PLATFORM" = "macos" ]; then
        candidates=("$HOME/Library/Android/sdk" "/opt/homebrew/share/android-sdk" "/usr/local/share/android-sdk")
    else
        candidates=("$HOME/Android/Sdk" "$HOME/android-sdk" "/opt/android-sdk" "/usr/lib/android-sdk")
    fi
    for candidate in "${candidates[@]}"; do
        if [ -d "$candidate" ]; then
            SDK_DIR="$candidate"
            break
        fi
    done
fi
if [ -z "$SDK_DIR" ]; then
    if [ "$PLATFORM" = "macos" ]; then
        SDK_DIR="$HOME/Library/Android/sdk"
    else
        SDK_DIR="$HOME/Android/Sdk"
    fi
fi
mkdir -p "$SDK_DIR"
export ANDROID_HOME="$SDK_DIR"
export ANDROID_SDK_ROOT="$SDK_DIR"
ok "Android SDK: $SDK_DIR"

if [ -f local.properties ]; then
    ok "Keeping existing local.properties"
else
    ESCAPED_SDK="${SDK_DIR//\\/\\\\}"
    ESCAPED_SDK="${ESCAPED_SDK//:/\\:}"
    ESCAPED_SDK="${ESCAPED_SDK// /\\ }"
    printf '# Local Android SDK path; do not commit.\nsdk.dir=%s\n' "$ESCAPED_SDK" > local.properties
    ok "Created local.properties"
fi

SDKMANAGER=""
for candidate in \
    "$SDK_DIR/cmdline-tools/latest/bin/sdkmanager" \
    "$SDK_DIR/cmdline-tools/bin/sdkmanager"; do
    if [ -x "$candidate" ]; then
        SDKMANAGER="$candidate"
        break
    fi
done

if [ -z "$SDKMANAGER" ]; then
    say "Installing Android command-line tools..."
    command -v curl >/dev/null 2>&1 || die "curl is required to download Android command-line tools."
    command -v unzip >/dev/null 2>&1 || die "unzip is required to unpack Android command-line tools."
    if [ "$PLATFORM" = "macos" ]; then
        TOOLS_URL="https://dl.google.com/android/repository/commandlinetools-mac-11076708_latest.zip"
    else
        TOOLS_URL="https://dl.google.com/android/repository/commandlinetools-linux-11076708_latest.zip"
    fi
    curl --fail --location --retry 3 --proto '=https' --tlsv1.2 \
        "$TOOLS_URL" -o "$WORK_DIR/android/command-line-tools.zip"
    unzip -q "$WORK_DIR/android/command-line-tools.zip" -d "$WORK_DIR/android/unpacked"
    mkdir -p "$SDK_DIR/cmdline-tools/latest"
    cp -R "$WORK_DIR/android/unpacked/cmdline-tools/." "$SDK_DIR/cmdline-tools/latest/"
    SDKMANAGER="$SDK_DIR/cmdline-tools/latest/bin/sdkmanager"
fi
[ -x "$SDKMANAGER" ] || die "sdkmanager is not executable at $SDKMANAGER."
ok "sdkmanager: $SDKMANAGER"

say "Accepting Android SDK licenses..."
# sdkmanager misquotes JAVA_HOME containing spaces; PATH already has the verified JDK.
LICENSE_STATUS=0
set +o pipefail
yes | JAVA_HOME= "$SDKMANAGER" --sdk_root="$SDK_DIR" --licenses >/dev/null || LICENSE_STATUS="${PIPESTATUS[1]}"
set -o pipefail
[ "$LICENSE_STATUS" -eq 0 ] || die "Could not accept Android SDK licenses."

say "Installing SDK Platform 30, Platform-Tools, Build-Tools, and NDK $NDK_VERSION..."
warn "The first NDK download is several gigabytes and can take a while."
JAVA_HOME= "$SDKMANAGER" --sdk_root="$SDK_DIR" \
    platform-tools \
    'platforms;android-30' \
    'build-tools;30.0.3' \
    "ndk;$NDK_VERSION"
[ -d "$SDK_DIR/ndk/$NDK_VERSION" ] || die "NDK $NDK_VERSION was not installed correctly."
ok "NDK $NDK_VERSION installed"

if [ "$PLATFORM" = "linux" ] && [ ! -f /etc/udev/rules.d/99-ftc.rules ] && [ ! -f /etc/udev/rules.d/51-android.rules ]; then
    warn "If adb cannot access the hub, install Android udev rules and reconnect USB."
fi

say "Building the APK and running Java + Rust tests..."
chmod +x ./gradlew
./gradlew :TeamCode:assembleDebug :TeamCode:testDebugUnitTest :TeamCode:cargoTest --console=plain
APK="TeamCode/build/outputs/apk/debug/TeamCode-debug.apk"
[ -f "$APK" ] || die "Build succeeded but $APK is missing."
ok "APK: $APK"

printf '\n======================================================================\n'
printf '\033[0;32m SETUP COMPLETE\033[0m\n'
printf '======================================================================\n'
printf 'Connect the Control Hub with a USB data cable, then run:\n'
printf '  bash scripts/deploy_to_hub.sh --wait\n'
printf 'Android Studio can now open this folder without additional Cargo configuration.\n'
