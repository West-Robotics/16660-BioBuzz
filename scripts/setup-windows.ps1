# Usage: powershell -ExecutionPolicy Bypass -File scripts\setup-windows.ps1
$ErrorActionPreference = "Stop"

function Say { Write-Host "==> $args" -ForegroundColor Cyan }
function Ok { Write-Host "  OK   $args" -ForegroundColor Green }
function Warn { Write-Host "  WARN $args" -ForegroundColor Yellow }
function Die { Write-Host "  ERROR $args" -ForegroundColor Red; exit 1 }
function Check-Native($Message) { if ($LASTEXITCODE -ne 0) { Die $Message } }

$ProjectDir = Split-Path -Parent $PSScriptRoot
Set-Location $ProjectDir
$RustToolchain = "1.98.1"
$NdkVersion = "27.3.13750724"
$WorkDir = Join-Path ([IO.Path]::GetTempPath()) ("biobuzz-setup-" + [Guid]::NewGuid().ToString())
New-Item -ItemType Directory -Path $WorkDir -Force | Out-Null

try {
    Write-Host "======================================================================"
    Write-Host " BioBuzz Rust/Android setup (Windows)"
    Write-Host "======================================================================"

    Say "Checking JDK 17+..."
    if ($env:JAVA_HOME) {
        $env:Path = (Join-Path $env:JAVA_HOME "bin") + ";" + $env:Path
    }
    $java = Get-Command java -ErrorAction SilentlyContinue
    if (-not $java) { Die "Install JDK 17 or newer, then re-run this script." }
    $javaVersionRaw = (& java -version 2>&1 | Select-Object -First 1) -join ""
    if ($javaVersionRaw -match 'version "(\d+)') {
        $javaMajor = [int]$Matches[1]
    } else {
        Die "Could not parse Java version: $javaVersionRaw"
    }
    if ($javaMajor -lt 17) { Die "JDK 17+ is required; found: $javaVersionRaw" }
    Ok $javaVersionRaw

    Say "Checking Python 3 and the MSVC C++ toolchain..."
    $Python = $null
    $PythonVersion = $null
    foreach ($name in @("python3.exe", "python.exe")) {
        $candidate = Get-Command $name -ErrorAction SilentlyContinue
        if ($candidate -and $candidate.Source -notmatch '\\WindowsApps\\') {
            $version = & $candidate.Source --version 2>&1
            if ($LASTEXITCODE -eq 0 -and "$version" -match '^Python 3\.') {
                $Python = $candidate.Source
                $PythonVersion = "$version"
                break
            }
        }
    }
    if (-not $Python) {
        Die 'Install Python 3 and open a new terminal. For example: winget install --id Python.Python.3.13 --scope user'
    }
    $env:BIOBUZZ_PYTHON3 = $Python
    Ok $PythonVersion

    $VsWhere = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio/Installer/vswhere.exe"
    $VcTools = $null
    if (Test-Path $VsWhere) {
        $VcTools = & $VsWhere -latest -products "*" -requires "Microsoft.VisualStudio.Component.VC.Tools.x86.x64" -property installationPath 2>$null | Select-Object -First 1
    }
    if (-not $VcTools) {
        Die 'Visual Studio C++ Build Tools are required. Install the Desktop development with C++ workload, or run: winget install --id Microsoft.VisualStudio.2022.BuildTools --override "--add Microsoft.VisualStudio.Workload.VCTools --includeRecommended --passive --norestart"'
    }
    Ok "MSVC C++ Build Tools: $VcTools"

    Say "Configuring rustup $RustToolchain and Android targets..."
    $CargoDir = if ($env:CARGO_HOME) { $env:CARGO_HOME } else { Join-Path $env:USERPROFILE ".cargo" }
    $CargoBin = Join-Path $CargoDir "bin"
    $env:Path = $CargoBin + ";" + $env:Path
    $rustupCommand = Get-Command rustup -ErrorAction SilentlyContinue
    $Rustup = if ($rustupCommand) { $rustupCommand.Source } else { $null }
    if (-not $Rustup) {
        $rustupUrl = if ($env:PROCESSOR_ARCHITECTURE -eq "ARM64") {
            "https://win.rustup.rs/aarch64"
        } else {
            "https://win.rustup.rs/x86_64"
        }
        $rustupInstaller = Join-Path $WorkDir "rustup-init.exe"
        Invoke-WebRequest -UseBasicParsing -Uri $rustupUrl -OutFile $rustupInstaller
        $installer = Start-Process -FilePath $rustupInstaller -Wait -PassThru -ArgumentList @(
            "-y", "--profile", "minimal", "--default-toolchain", "none"
        )
        if ($installer.ExitCode -ne 0) { Die "rustup-init failed with exit code $($installer.ExitCode)." }
        $Rustup = Join-Path $CargoBin "rustup.exe"
    }
    if (-not (Test-Path $Rustup)) { Die "rustup installation completed but rustup.exe is unavailable." }
    & $Rustup toolchain install $RustToolchain --profile minimal
    Check-Native "Could not install Rust $RustToolchain."
    & $Rustup target add aarch64-linux-android armv7-linux-androideabi --toolchain $RustToolchain
    Check-Native "Could not install the Android Rust targets."
    & $Rustup override set $RustToolchain --path $ProjectDir
    Check-Native "Could not set the repository Rust toolchain."
    $Cargo = Join-Path $CargoBin "cargo.exe"
    if (-not (Test-Path $Cargo)) { Die "Expected the rustup Cargo shim at $Cargo." }
    $env:BIORUST_CARGO = $Cargo
    $env:RUSTUP_TOOLCHAIN = $RustToolchain
    Ok (& $Cargo --version)
    Ok "Repository override: $RustToolchain"

    Say "Locating the Android SDK..."
    $SdkDir = $null
    if (Test-Path "local.properties") {
        $line = Select-String -Path "local.properties" -Pattern '^sdk\.dir=(.*)$' | Select-Object -First 1
        if ($line) {
            $SdkDir = ($line.Matches[0].Groups[1].Value -replace '\\:', ':' -replace '\\ ', ' ')
        }
    }
    if (-not $SdkDir) { $SdkDir = $env:ANDROID_HOME }
    if (-not $SdkDir) { $SdkDir = $env:ANDROID_SDK_ROOT }
    if (-not $SdkDir) {
        foreach ($candidate in @("$env:LOCALAPPDATA\Android\Sdk", "C:\Android\Sdk")) {
            if (Test-Path $candidate) { $SdkDir = $candidate; break }
        }
    }
    if (-not $SdkDir) { $SdkDir = "$env:LOCALAPPDATA\Android\Sdk" }
    New-Item -ItemType Directory -Path $SdkDir -Force | Out-Null
    $env:ANDROID_HOME = $SdkDir
    $env:ANDROID_SDK_ROOT = $SdkDir
    Ok "Android SDK: $SdkDir"

    if (Test-Path "local.properties") {
        Ok "Keeping existing local.properties"
    } else {
        $propertySdk = ($SdkDir -replace '\\', '/') -replace ':', '\:'
        $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
        $lines = [string[]]@("# Local Android SDK path; do not commit.", "sdk.dir=$propertySdk")
        [IO.File]::WriteAllLines((Join-Path $ProjectDir "local.properties"), $lines, $utf8NoBom)
        Ok "Created local.properties"
    }

    $SdkManager = $null
    foreach ($candidate in @(
        (Join-Path $SdkDir "cmdline-tools/latest/bin/sdkmanager.bat"),
        (Join-Path $SdkDir "cmdline-tools/bin/sdkmanager.bat")
    )) {
        if (Test-Path $candidate) { $SdkManager = $candidate; break }
    }
    if (-not $SdkManager) {
        Say "Installing Android command-line tools..."
        $toolsUrl = "https://dl.google.com/android/repository/commandlinetools-win-11076708_latest.zip"
        $toolsZip = Join-Path $WorkDir "command-line-tools.zip"
        $toolsUnpacked = Join-Path $WorkDir "unpacked"
        Invoke-WebRequest -UseBasicParsing -Uri $toolsUrl -OutFile $toolsZip
        Expand-Archive -Path $toolsZip -DestinationPath $toolsUnpacked
        $latestTools = Join-Path $SdkDir "cmdline-tools/latest"
        New-Item -ItemType Directory -Path $latestTools -Force | Out-Null
        Copy-Item -Path (Join-Path $toolsUnpacked "cmdline-tools/*") -Destination $latestTools -Recurse -Force
        $SdkManager = Join-Path $latestTools "bin/sdkmanager.bat"
    }
    if (-not (Test-Path $SdkManager)) { Die "sdkmanager.bat is unavailable at $SdkManager." }
    Ok "sdkmanager: $SdkManager"

    Say "Accepting Android SDK licenses..."
    1..100 | ForEach-Object { "y" } | & $SdkManager "--sdk_root=$SdkDir" --licenses | Out-Null
    Check-Native "Could not accept Android SDK licenses."

    Say "Installing SDK Platform 30, Platform-Tools, Build-Tools, and NDK $NdkVersion..."
    Warn "The first NDK download is several gigabytes and can take a while."
    & $SdkManager "--sdk_root=$SdkDir" "platform-tools" "platforms;android-30" "build-tools;30.0.3" "ndk;$NdkVersion"
    Check-Native "Could not install the required Android SDK packages."
    if (-not (Test-Path (Join-Path $SdkDir "ndk/$NdkVersion"))) { Die "NDK $NdkVersion was not installed correctly." }
    Ok "NDK $NdkVersion installed"

    Say "Building the APK and running Java + Rust tests..."
    & "$ProjectDir\gradlew.bat" :TeamCode:assembleDebug :TeamCode:testDebugUnitTest :TeamCode:cargoTest --console=plain
    Check-Native "Build or tests failed. Review the first error above."
    $Apk = Join-Path $ProjectDir "TeamCode/build/outputs/apk/debug/TeamCode-debug.apk"
    if (-not (Test-Path $Apk)) { Die "Build succeeded but the APK is missing." }
    Ok "APK: $Apk"

    Write-Host ""
    Write-Host "======================================================================"
    Write-Host " SETUP COMPLETE" -ForegroundColor Green
    Write-Host "======================================================================"
    Write-Host "Connect the Control Hub with a USB data cable, then run:"
    Write-Host "  powershell -ExecutionPolicy Bypass -File scripts\deploy_to_hub.ps1 -Wait"
    Write-Host "Android Studio can now open this folder without additional Cargo configuration."
} finally {
    Remove-Item -LiteralPath $WorkDir -Recurse -Force -ErrorAction SilentlyContinue
}
