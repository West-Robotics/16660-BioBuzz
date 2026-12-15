# =============================================================================
# deploy_to_hub.ps1 - build, flash, and verify the robot (Windows)
#
#   powershell -ExecutionPolicy Bypass -File scripts\deploy_to_hub.ps1
#   powershell -ExecutionPolicy Bypass -File scripts\deploy_to_hub.ps1 -Wait
#
# "Success" from adb is NOT proof of a working flash. The last step verifies.
# =============================================================================

param([switch]$Wait)

function Say  { Write-Host "==> $args" -ForegroundColor Cyan }
function Ok   { Write-Host "  OK   $args" -ForegroundColor Green }
function Warn { Write-Host "  WARN $args" -ForegroundColor Yellow }
function Die  { Write-Host "  ERROR $args" -ForegroundColor Red; exit 1 }

$ProjectDir = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
Set-Location $ProjectDir

$CargoDir = if ($env:CARGO_HOME) { $env:CARGO_HOME } else { Join-Path $env:USERPROFILE ".cargo" }
$Cargo = Join-Path $CargoDir "bin/cargo.exe"
if (Test-Path $Cargo) {
    $env:Path = (Join-Path $CargoDir "bin") + ";" + $env:Path
    $env:BIORUST_CARGO = $Cargo
    $env:RUSTUP_TOOLCHAIN = "1.98.1"
}

Write-Host "======================================================================"
Write-Host " Flash the robot (Windows)"
Write-Host "======================================================================"

# ---------------------------------------------------------- 1. locate adb
Say "Locating adb..."
$Adb = $null
$SdkDir = if ($env:ANDROID_HOME) { $env:ANDROID_HOME } else { $env:ANDROID_SDK_ROOT }
if ($SdkDir) {
    $candidate = Join-Path $SdkDir "platform-tools/adb.exe"
    if (Test-Path $candidate) { $Adb = $candidate }
}
if (-not $Adb -and (Test-Path "local.properties")) {
    $line = Select-String -Path "local.properties" -Pattern '^sdk\.dir=(.*)$' | Select-Object -First 1
    if ($line) {
        $sdk = (($line.Matches[0].Groups[1].Value -replace '\\:', ':' -replace '\\ ', ' ') -replace '\\', '/')
        $candidate = Join-Path $sdk "platform-tools/adb.exe"
        if (Test-Path $candidate) { $Adb = $candidate }
    }
}
if (-not $Adb) {
    $cmd = Get-Command adb -ErrorAction SilentlyContinue
    if ($cmd) { $Adb = $cmd.Source }
}
if (-not $Adb) { Die "adb not found. Run scripts\setup-windows.ps1 first." }
Ok "adb: $Adb"

# ------------------------------------------------------------- 2. build
Say "Building the APK..."
& "$ProjectDir\gradlew.bat" :TeamCode:assembleDebug --console=plain
if ($LASTEXITCODE -ne 0) { Die "Build failed (see errors above)." }
$Apk = Join-Path $ProjectDir "TeamCode\build\outputs\apk\debug\TeamCode-debug.apk"
if (-not (Test-Path $Apk)) { Die "Build succeeded but the APK is missing." }
Ok "APK: $Apk"
$BuildInfo = Join-Path $ProjectDir "TeamCode\build\generated\biobuzz\build-info.json"
if (Test-Path $BuildInfo) {
    $Info = Get-Content -Raw $BuildInfo | ConvertFrom-Json
    $Dirty = if ($Info.dirty) { "-dirty" } else { "" }
    Write-Host "  BioBuzz build: $($Info.version)+$($Info.commit.Substring(0, [Math]::Min(7, $Info.commit.Length)))$Dirty"
    Write-Host "  commit: $($Info.commit)"
    Write-Host "  branch: $($Info.branch)"
    Write-Host "  built:  $($Info.buildTime)"
} else {
    Warn "BioBuzz build metadata is missing: $BuildInfo"
}

# -------------------------------------------------------- 3. find device
Say "Looking for the Control Hub..."
function Find-Device {
    $out = & $Adb devices 2>$null
    return ($out | Select-String -Pattern '^\S+\s+device\s*$') -ne $null
}

if (Find-Device) {
    Ok "device connected"
} elseif ($Wait) {
    Write-Host "    Waiting for the Control Hub on USB..."
    Write-Host "    (plug in a USB-C DATA cable - a charge-only cable will NOT work)"
    for ($i = 0; $i -lt 120; $i++) {
        if (Find-Device) { Ok "device connected"; break }
        Start-Sleep -Seconds 5
    }
    if (-not (Find-Device)) { Die "No Control Hub appeared after 10 minutes. Check the cable." }
} else {
    Die "No Control Hub found on USB. Plug it in with a USB-C DATA cable, or re-run with -Wait."
}
$connectedDevices = @(& $Adb devices 2>$null | Select-String -Pattern '^\S+\s+device\s*$')
if ($connectedDevices.Count -gt 1 -and -not $env:ANDROID_SERIAL) {
    Die "Multiple Android devices found. Set ANDROID_SERIAL to the Control Hub serial and re-run."
}
& $Adb devices -l | ForEach-Object { Write-Host "    $_" }

# ---------------------------------------------------------- 4. install
Say "Installing..."
& $Adb install -r $Apk
if ($LASTEXITCODE -ne 0) {
    Die "Install failed. Try: & $Adb uninstall com.qualcomm.ftcrobotcontroller, then re-run."
}
Ok "installed"

# ---------------------------------------------------------- 5. launch
Say "Launching the Robot Controller app..."
& $Adb shell am force-stop com.qualcomm.ftcrobotcontroller 2>$null | Out-Null
Start-Sleep -Seconds 2
& $Adb shell am start -n com.qualcomm.ftcrobotcontroller/org.firstinspires.ftc.robotcontroller.internal.FtcRobotControllerActivity 2>$null | Out-Null
Start-Sleep -Seconds 10

# ---------------------------------------------------------- 6. VERIFY
Say "Verifying the app actually started..."
$AppPid = (& $Adb shell pidof com.qualcomm.ftcrobotcontroller 2>$null | Out-String).Trim()
if (-not $AppPid) {
    Write-Host ""
    Warn "The app is NOT running - something crashed on launch."
    & $Adb logcat -d -t 400 2>$null | Select-String -Pattern "FATAL EXCEPTION|AndroidRuntime" | Select-Object -Last 10 | ForEach-Object { Write-Host "    $_" }
    Write-Host ""
    Write-Host "  Common causes:"
    Write-Host "    - A hardware device in the Robot Configuration is missing or misnamed."
    Write-Host "    - The APK is older than the code (rebuild)."
    Write-Host "  The robot will still work with the PREVIOUS app if one was installed."
    exit 1
}
Ok "app running (pid $AppPid)"

Say "Saved robot configurations on the hub:"
& $Adb shell 'ls /sdcard/FIRST/*.xml' 2>$null | ForEach-Object { Write-Host "    $_" }

Write-Host ""
Write-Host "======================================================================"
Write-Host " FLASH COMPLETE AND VERIFIED"
Write-Host "======================================================================"
Write-Host "On the robot:"
Write-Host "  1. Open the Driver Station, pick 'PRE-FLIGHT CHECK' in the Test group."
Write-Host "  2. Press START. Read the report: any FAIL means do not start a match."
Write-Host "  3. Then pick 'BioBuzz TeleOp' to drive."
Write-Host ""
