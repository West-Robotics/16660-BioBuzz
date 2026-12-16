# FTC Team 16660 BioBuzz — Complete Operations Manual

> **WHO THIS IS FOR**
> This manual is written so that someone who has **never seen this codebase**
> can set the robot up, flash it, run it, and fix it when it breaks — without
> calling the lead developer.
>
> **Start here:** Chapter 0 is a 10-minute path to a working robot. Every other
> chapter is reference detail you look up when something is wrong.
>
> **Chapter index:**
> 0. [Start Here — First 10 Minutes](#chapter-0)
> 1. [Match Day Runbook](#chapter-1)
> 2. [Computer Setup from a Fresh Clone](#chapter-2)
> 3. [Flashing the Robot](#chapter-3)
> 4. [Pre-Flight Check — Is the Robot Ready?](#chapter-4)
> 5. [Hardware Configuration & Wiring](#chapter-5)
> 6. [Drivetrain: Directions, Odometry, Tuning](#chapter-6)
> 7. [The IMU, the Dead Wheels, and What Breaks Gracefully](#chapter-7)
> 8. [Shooter & Flywheel](#chapter-8)
> 9. [Vision](#chapter-9)
> 10. [Autonomous](#chapter-10)
> 11. [TeleOp](#chapter-11)
> 12. [Troubleshooting — Every Symptom](#chapter-12)
> 13. [Advanced: Extending the Codebase](#chapter-13)
> 14. [Appendix: All Constants](#chapter-14)
> 15. [Glossary](#chapter-15)

---

# Chapter 0: Start Here — First 10 Minutes

## 0.1 The situation and the plan

The robot may be untested. The plan is to **make the robot work without you**
by:

1. Getting the code onto the robot (Chapter 3).
2. Proving every subsystem with the **PRE-FLIGHT CHECK** OpMode (Chapter 4).
3. Fixing only what the pre-flight check flags as broken (Chapter 12).

Do NOT start by tuning. Tuning is the LAST step, and it is optional.

## 0.2 The three commands that matter

| Goal | Command |
|------|---------|
| Set up the project on a new computer | `bash scripts/setup.sh` (Windows: `powershell -ExecutionPolicy Bypass -File scripts\setup-windows.ps1`) |
| Flash the robot | `bash scripts/deploy_to_hub.sh` (Windows: `powershell -ExecutionPolicy Bypass -File scripts\deploy_to_hub.ps1`) |
| Check the robot is ready | Run the **PRE-FLIGHT CHECK** OpMode on the Driver Station |

## 0.3 If the robot has never had this code: do this, in order

**Step 1 — Plug in the robot and flash it (5 min)**

```
Plug the Control Hub into the laptop with a USB-C DATA cable.
bash scripts/deploy_to_hub.sh
```

The script prints **FLASH COMPLETE AND VERIFIED** when it is done. If it
prints anything else, go to Chapter 3.

**Step 2 — Run the pre-flight check (2 min)**

On the Driver Station:
1. Press **INIT** (the OpMode list appears).
2. Scroll to the **Test** group.
3. Select **PRE-FLIGHT CHECK**.
4. Press **START**.

The robot prints a report of PASS / WARN / FAIL for every subsystem, and a
final line that says **READY** or **NOT READY**.

**Step 3 — Fix only the FAILs (varies)**

Each FAIL names the problem. Go to **Chapter 12 (Troubleshooting)** and look
up the exact symptom. The FAIL lines tell you which chapter.

**Step 4 — Prove the robot drives (2 min)**

Run **Drive Direction Check** (Test group):
- Press **A** → the robot should drive forward 50 cm.
- Hold **X** → the pose should read about x = +19.7 inches.

If it drives sideways or spins, go to **Chapter 6.2**.

**Step 5 — Prove the shooter works (2 min)**

Run **Flywheel Direction Test** (Test group):
- Hold **X** → both flywheels spin.
- They must **counter-rotate** (one clockwise, one counter-clockwise).

**Step 6 — Drive it**

Run **BioBuzz TeleOp**. The left stick drives, the right stick turns.

## 0.4 What "READY" means, and what to do when it is not READY

The pre-flight check separates problems into two classes:

| Class | Meaning | What to do |
|-------|---------|------------|
| **FAIL** | Something is broken. The robot cannot do that thing. | Fix it before the match (Chapter 12) |
| **WARN** | Something is missing, but the robot still works without it. | Usually fine to compete |

**A missing camera is a WARN, not a FAIL.** The robot drives and shoots without
cameras; it just cannot aim at a hive. Missing dead wheels is also a WARN — the
robot falls back to drive-motor odometry.

**A missing IMU is a WARN.** The robot still drives; its heading just comes
from the wheel encoders instead of the IMU, so it drifts more.

So a robot with no cameras and no dead wheels can still compete in teleop.
That is the point of the graceful-degradation design.

## 0.5 If everything is broken and you do not know why

Run these three in order and read the output:

```bash
# 1. Does the code even build?
./gradlew :TeamCode:assembleDebug

# 2. Is the robot connected and can we talk to it?
bash scripts/deploy_to_hub.sh

# 3. What does the robot think about itself?
#    (run PRE-FLIGHT CHECK on the Driver Station)
```

Then read Chapter 12. It is organized by symptom, so find your symptom and
follow it.

---

# Chapter 1: Match Day Runbook

Print this page. Follow it top to bottom.

## 1.1 Before you leave for the venue

- [ ] Laptop charged. Bring the **USB-C data cable** (not a charge-only cable).
- [ ] Laptop has the project: `bash scripts/setup.sh` (or Windows script).
- [ ] Robot battery charged, and a **spare battery** packed.
- [ ] Know how to get the robot onto the field (wheelie cart, not carrying it).

## 1.2 At the venue, before the robot leaves your hands

1. **Flash it.** `bash scripts/deploy_to_hub.sh`
   - You must see `FLASH COMPLETE AND VERIFIED`.
   - If it says the app is NOT running, go to Chapter 3.4.
2. **Pre-flight.** Run **PRE-FLIGHT CHECK** → press START.
   - You must see `*** READY ***` or only WARNs you accept.
   - Any FAIL: fix now (Chapter 12) or note it and check whether it affects
     the mode you are running.
3. **Drive test.** Run **Drive Direction Check**, press **A**. It must drive
   straight forward 50 cm.
4. **Shooter test.** Run **Flywheel Direction Test**, hold **X**. Both wheels
   spin and counter-rotate.
5. **Vision test** (only if the robot will run autonomous): run
   **Neural Net Test** and confirm the expected HSV targets appear.
6. **Autonomous test** (only if running auto): run **Simple 50cm Out-Back**.
   It must drive forward 50 cm and return.

## 1.3 Between matches

1. Put the robot on the charger.
2. **Do not change code** unless something is broken. A code change at a
   competition is a risk with no upside.
3. If you changed a constant, note it — write it down.

## 1.4 If the robot stops working between matches

1. Run **PRE-FLIGHT CHECK** again. What changed? (battery low, a cable
   knocked loose, someone unplugged a motor)
2. Fix that one thing.
3. Re-run pre-flight.
4. If it passes pre-flight but still misbehaves, go to Chapter 12.

## 1.5 The two OpModes you will actually use

| Situation | OpMode |
|-----------|--------|
| Driver-controlled match | **BioBuzz TeleOp** (TeleOp group) |
| Autonomous match | **BioBuzz Autonomous** (Auto group) |

Everything else is a test or diagnostic.

## 1.6 Buttons you will use in a match

| Button | In TeleOp | Meaning |
|--------|-----------|---------|
| Left stick | Drive | Push forward to drive forward, right to strafe right |
| Right stick X | Turn | Right to turn right |
| **A / Cross** | Intake toggle | Start/stop picking up balls |
| **X / Square** (hold) | Reverse intake | Eject a ball; release to restore the intake toggle |
| **RB / R1** | Loader cycle | Fire one ball with the existing stroke/retract cycle |
| **RT / R2** | Flywheel speed | Analog 0–3000 RPM; release to stop |
| **LB / L1** (hold) | Ball capture assist | In assisted mode, adds forward/strafe guidance toward the nearest ball |
| **Y** | Drive scheme | Starts in direct raw-stick driving; press to toggle assisted driving |
| **D-pad ↑** | Camera preview | Resume/pause full preview; pause for maximum FPS |
| **D-pad ←/→** | (during INIT) | Red / Blue alliance |

---

# Chapter 2: Computer Setup from a Fresh Clone

## 2.1 What the setup scripts install

Install **JDK 17 or newer**, **Python 3**, and a **host C/C++ toolchain** first.
macOS uses Xcode Command Line Tools, Linux uses its normal C compiler package, and
Windows requires Visual Studio Build Tools with **Desktop development with C++**.
The scripts check these prerequisites before downloading anything, then handle the
remaining project-specific setup that Android Studio does not configure for this
branch:

| Component | Version | Purpose |
|-----------|---------|---------|
| Rust through **rustup** | 1.98.1 | Compiles the robot logic; do not substitute a Homebrew/system `rustc` |
| Rust Android targets | `aarch64-linux-android`, `armv7-linux-androideabi` | Produces both FTC-compatible native libraries |
| Android SDK | Platform 30, Build-Tools 30.0.3, Platform-Tools | Builds the app and provides `adb` |
| Android NDK | **27.3.13750724** | Links the native libraries with 16 KB page alignment |

The first run downloads several gigabytes, mostly the NDK, and then builds the APK
and runs both Java and Rust tests. Keep several gigabytes of additional disk space
available for Gradle and Rust build outputs. Later runs reuse installed components.

macOS and Linux use the same `bash scripts/setup.sh` command; it detects the OS
automatically. The old `setup-mac.sh` and `setup-linux.sh` commands remain as aliases.

The scripts create `local.properties` when it is missing and preserve an existing
one. They also set a repository-scoped rustup override, so terminal builds and
Android Studio use the same toolchain without changing your global Rust default.

## 2.2 macOS

```bash
git clone --branch worktree-rust-rewrite https://github.com/West-Robotics/16660-BioBuzz.git
cd 16660-BioBuzz
bash scripts/setup.sh
```

If Java is missing, install a JDK with `brew install openjdk@17` or use the JDK
bundled with Android Studio; setup discovers both Homebrew's versioned JDK and
Android Studio's bundled JDK automatically. Use `xcode-select --install` for the
host compiler and `brew install python@3.13` if Python 3 is missing. Gradle checks
both standard and Homebrew Python locations, including when Android Studio is
launched from Finder or Dock. If Android SDK command-line tools are absent, the
script downloads them into `~/Library/Android/sdk` automatically.

## 2.3 Windows

```powershell
git clone --branch worktree-rust-rewrite https://github.com/West-Robotics/16660-BioBuzz.git
cd 16660-BioBuzz
powershell -ExecutionPolicy Bypass -File scripts\setup-windows.ps1
```

If Java is missing, `winget install EclipseAdoptium.Temurin.17.JDK` installs a
suitable JDK. If Python 3 is missing, run
`winget install --id Python.Python.3.13 --scope user`. A fresh Windows machine
also needs the MSVC compiler for host-side Rust tests and build scripts; install
Visual Studio Build Tools with **Desktop development with C++**, or run:

```powershell
winget install --id Microsoft.VisualStudio.2022.BuildTools --override "--add Microsoft.VisualStudio.Workload.VCTools --includeRecommended --passive --norestart"
```

Open a new terminal after installing these prerequisites. The setup script downloads
Android command-line tools when necessary, escapes the SDK path correctly in
`local.properties`, and writes that file without a UTF-8 BOM.

The `-ExecutionPolicy Bypass` option applies only to this script invocation; it
does not permanently change the computer's PowerShell policy.

## 2.4 Linux

```bash
git clone --branch worktree-rust-rewrite https://github.com/West-Robotics/16660-BioBuzz.git
cd 16660-BioBuzz
bash scripts/setup.sh
```

On Debian/Ubuntu, run
`sudo apt install openjdk-17-jdk build-essential python3 curl unzip`. On Fedora,
run `sudo dnf install java-17-openjdk-devel gcc python3 curl unzip`. These provide
Java, the host C compiler, Python 3, and the download tools.

If `adb devices` shows the hub but cannot access it, add USB permission rules:

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="18d1", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/99-ftc.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Reconnect the hub after installing the rules.

## 2.5 Verifying or repeating a build

On macOS/Linux, run every host-side check with one command:

```bash
bash scripts/check_all.sh
```

This checks Rust formatting and shell syntax, runs all Rust and JVM tests,
builds both Android Rust targets and the APK, and checks the source diff. The
underlying build/test command, also usable on Windows, is:

```bash
./gradlew :TeamCode:assembleDebug :TeamCode:testDebugUnitTest :TeamCode:cargoTest
```

To run all checks and deploy only after they pass:

```bash
bash scripts/check_all.sh --deploy
```

The setup is complete only when Gradle prints `BUILD SUCCESSFUL` and
`TeamCode/build/outputs/apk/debug/TeamCode-debug.apk` exists. To install it, run
`bash scripts/deploy_to_hub.sh --wait` on macOS/Linux or the equivalent PowerShell
deployment command on Windows.

## 2.6 Common setup problems

| Error message | Cause | Fix |
|---------------|-------|-----|
| `SDK location not found` | `local.properties` is missing or its `sdk.dir` points to the wrong SDK | Run the setup script; if it preserves an incorrect existing path, correct `sdk.dir` |
| `NDK not found` or an NDK version mismatch | NDK 27.3 is absent | Run the setup script, which installs `ndk;27.3.13750724` |
| `Cargo was not found` | rustup is not installed or Android Studio cannot see it | Run the setup script; Gradle also checks `CARGO_HOME` and `~/.cargo/bin/cargo` directly |
| `Rust 1.98.1 is unavailable` | The pinned rustup toolchain is missing | Run the setup script; do not substitute a system/Homebrew toolchain |
| `Python 3 was not found` | The Rust Android plugin cannot find its linker-wrapper interpreter | Install Python 3 as described for your OS, restart Android Studio, and re-run setup |
| `linker 'cc' not found`, missing `clang`, or an MSVC linker error | Host Rust tests and build scripts need a native compiler | Install Xcode CLT, `build-essential`/`gcc`, or Visual Studio's Desktop development with C++ workload |
| `found crate std compiled by an incompatible version` | A Homebrew/system `rustc` was mixed with rustup targets | Use the setup/deploy scripts, which select the rustup shim explicitly |
| `unsupported target` or missing Android Rust standard library | Android targets are absent | `rustup target add aarch64-linux-android armv7-linux-androideabi --toolchain 1.98.1` |
| `Unsupported class file major version` | Java is too old | Install JDK 17+ and set `JAVA_HOME` |
| `Could not resolve all artifacts` | Network or proxy problem | Check the connection and retry |
| `Permission denied` on `gradlew` | Clone lost the executable bit | `chmod +x gradlew` |
| `adb: command not found` | Platform-Tools is not on your shell PATH | Setup/deploy use the SDK's `adb` directly; manual use is `$ANDROID_HOME/platform-tools/adb` |
| Multiple devices during deployment | More than one authorized Android device is connected | Set `ANDROID_SERIAL` to the hub serial shown by `adb devices` |

---

# Chapter 3: Flashing the Robot

## 3.1 What "flashing" means

The robot runs an Android app. "Flashing" means building that app as an APK
and installing it on the Control Hub over USB. There is no separate
firmware-flashing step for your code.

## 3.2 The normal way

```bash
bash scripts/deploy_to_hub.sh
```

Windows:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\deploy_to_hub.ps1
```

If the robot is not plugged in yet, use `--wait` (or `-Wait`) and it will wait
for it.

What the script does, and what each step means:

| Step | What it does | If it fails |
|------|--------------|-------------|
| 1 | Finds `adb` from `local.properties` | Run the setup script |
| 2 | Builds the APK | Read the first `e:` error |
| 3 | Waits for the Control Hub | Check the cable (see 3.3) |
| 4 | `adb install -r` | See 3.4 |
| 5 | Launches the Robot Controller app | See 3.4 |
| 6 | **Verifies the app is running and did not crash** | See 3.4 |

**Step 6 is the one that matters.** `adb install` printing "Success" only means
the file was copied. If the app crashes the instant it starts, the robot is
running the OLD code (or nothing) and you will not know. The script checks the
process ID and scans logcat for crashes.

### Using the Android Studio Run button

The repository includes a shared **Control Hub** run configuration in
`.run/Control Hub.run.xml`. After opening or re-syncing the project:

1. Select **Control Hub** in the run-configuration dropdown.
2. Select the connected Control Hub in the device dropdown.
3. Click **Run**.

Android Studio builds the Rust libraries and Java adapters, installs the debug APK,
launches the Robot Controller activity, and opens Logcat. No deployment script is
needed during normal edit-run iterations. If **Control Hub** is not visible, use
**File > Sync Project with Gradle Files**; the fixed Gradle root name `BioBuzz`
keeps the configuration valid regardless of the checkout folder name.

The deployment scripts remain useful for first-time setup and for their explicit
post-launch process/crash checks.

## 3.3 The cable (the #1 cause of "it won't connect")

- Use a **USB-C DATA** cable. Many cheap USB-C cables are **charge only** and
  carry no data. This looks exactly like a working cable.
- Plug directly into the Control Hub, not through a powered hub.
- Try another USB port, and another cable.
- On the robot, the Control Hub has two USB-C ports; either works.

Check what the computer sees:

```bash
adb devices -l
```

A connected Control Hub looks like:

```
List of devices attached
034318a27b8fe61c   device usb:17825792X product:ch_v1_box model:Control_Hub_v1_0
```

If the list is empty, it is a cable, port, or power problem — not software.

## 3.4 When the flash "succeeds" but the robot does not work

The script prints "The app is NOT running. Something crashed on launch." and
dumps the crash. Get more detail:

```bash
adb logcat -d -t 400 | grep -iE "FATAL EXCEPTION|AndroidRuntime"
```

Common causes of a crash on launch:

| Crash text | Cause | Fix |
|-----------|-------|-----|
| `HardwareMap.get() throws` / "device not found" | The Robot Configuration is missing a device the code expects | Chapter 12.1 |
| `ClassNotFoundException` / `NoSuchMethodError` | A stale APK, or a partial library mismatch | Re-flash; if it persists, `adb uninstall com.qualcomm.ftcrobotcontroller` then flash again |
| `NullPointerException` in a vision class | A camera is configured but broken | Chapter 9 |

## 3.5 Flashing by hand (if the script is unavailable)

```bash
# 1. Build
./gradlew :TeamCode:assembleDebug

# 2. Find adb (it is usually NOT on your PATH)
export PATH="$HOME/Library/Android/sdk/platform-tools:$PATH"   # macOS
# Windows PowerShell:
#   $env:PATH += ";$env:LOCALAPPDATA\Android\Sdk\platform-tools"

# 3. Check the connection
adb devices -l

# 4. Install
adb install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk

# 5. Launch
adb shell am force-stop com.qualcomm.ftcrobotcontroller
adb shell am start -n \
  com.qualcomm.ftcrobotcontroller/org.firstinspires.ftc.robotcontroller.internal.FtcRobotControllerActivity

# 6. VERIFY
adb shell pidof com.qualcomm.ftcrobotcontroller      # must print a number
adb logcat -d -t 400 | grep -iE "FATAL EXCEPTION|AndroidRuntime"
```

The package is `com.qualcomm.ftcrobotcontroller`. It is NOT
`org.firstinspires.ftc.teamcode` — that is the library package inside the app
and is not installable.

## 3.6 Reading the robot's saved configuration

The Control Hub stores its robot configurations as XML. You can read them
without taking the robot apart:

```bash
adb shell 'ls /sdcard/FIRST/*.xml'
adb shell 'cat /sdcard/FIRST/<name>.xml'
```

This is the authoritative list of what is plugged in and on which port. Use it
when the pre-flight check says a device is missing — it tells you the name the
config uses, which may differ from the name in the code (Chapter 12.1).

---

# Chapter 4: Pre-Flight Check — Is the Robot Ready?

## 4.1 What it does

**PRE-FLIGHT CHECK** (Test group) inspects every subsystem without driving the
robot and prints a PASS / WARN / FAIL report.

It checks:
1. **Drive motors** — all four present, encoders reading, polarity table printed
2. **IMU** — present, initializes, yaw zeroed
3. **Flywheels** — both spin up to a test speed and report RPM
4. **Intake and loader** — configured, loader homes
5. **Cameras** — present or not
6. **Battery** — voltage under load

It does **not** drive the robot. It is safe to run with the robot on the
stand, wheels off the ground, or on the field.

## 4.2 Running it

1. Driver Station → **INIT** → scroll to the **Test** group.
2. Select **PRE-FLIGHT CHECK**.
3. Put the robot on a **stand** (wheels off the ground) for the flywheel test.
4. Press **START**.
5. Read the report.

## 4.3 Reading the report

```
===== PRE-FLIGHT REPORT =====
PASS Drive motors: all 4 present, encoders reading (0 0 0 0)
PASS Drive polarity: FL FWD FR REV BL FWD BR REV  (mirror check: FL/BL same, FR/BR same)
PASS IMU: initialized, yaw zeroed (now 0.0 deg)
PASS Flywheels: both spin (L=603 R=601 RPM)
WARN Cameras: missing FRONT — driving and shooting still work, aiming does not
WARN Dead wheels: not configured — using drive-motor odometry
PASS Battery: 12.8 V
================================
FAIL=0  WARN=2
*** READY ***
```

| Line | Meaning |
|------|---------|
| `FAIL n` | n things are broken |
| `WARN n` | n things are missing but survivable |
| `*** READY ***` | No FAILs. The robot can compete. |
| `*** NOT READY ***` | At least one FAIL. Read the FAIL lines. |

## 4.4 What each FAIL means

| FAIL | What broke | Where to fix it |
|------|-----------|-----------------|
| `Drive motors: NONE ... configured` | No drive motors in the Robot Configuration | Chapter 12.1 |
| `Drive motors: missing: ...` | Some drive motors are missing | Chapter 12.1 |
| `Drive motors: no encoder reading from: ...` | A drive encoder is dead or unplugged | Chapter 12.2 |
| `IMU: drive construction failed` | The IMU is breaking the whole drive | Chapter 7.2 |
| `Flywheels: did not reach N RPM` | A flywheel is not spinning (or is loaded) | Chapter 8.4 |
| `Flywheels: error` | Flywheel configuration problem | Chapter 8.4 |
| `Battery: X V — below Y V` | Battery too flat | Chapter 12.11 |

## 4.5 What each WARN means

| WARN | Consequence | OK to compete? |
|------|-------------|----------------|
| `Cameras: missing ...` | No aiming, no ball detection, no autonomous | Teleop: yes. Autonomous: no |
| `Dead wheels: not configured` | Odometry uses drive wheels; it slips | Yes, but odometry is less accurate |
| `IMU: not configured` | Heading from encoders only; drifts | Yes, but field-centric and auto-aim suffer |
| `IMU: present but FAILED to initialize` | Same as above | Yes; check the cable if you want the IMU |
| `Loader: not configured` | Cannot feed balls into the flywheel | Only if you do not need to shoot |
| `Intake: not configured` | Cannot collect balls | Only if you do not need to collect |
| `Battery: could not read the voltage sensor` | Unknown battery state | Check the battery by hand |

## 4.6 If the pre-flight check itself crashes

That means something in the Robot Configuration is actively broken (not just
missing). Get the crash:

```bash
adb logcat -d -t 400 | grep -iE "FATAL EXCEPTION|AndroidRuntime"
```

Then Chapter 12.1.

---

# Chapter 5: Hardware Configuration & Wiring

## 5.1 The Robot Configuration (on the Driver Station)

The robot's hardware lives in a **Robot Configuration** file on the Control
Hub, edited from the Driver Station: **Program & Manage → Robot Controller →
Configure Robot**. This is separate from the code — the code asks for devices
**by name**.

| Device | Name in the config | Where | Notes |
|--------|-------------------|-------|-------|
| Drive motors | `frontleft`, `frontright`, `backleft`, `backright` | Control Hub 0–3 | 4× goBILDA 5203-2402-0019, 312 RPM; Macaroni's `frontLeft`, `frontRight`, `backLeft`, `backRight` aliases also work |
| Flywheels | `flywheelleft`, `flywheelright` | Expansion Hub 1–2 | 6000 RPM |
| Intake | `intake` | Expansion Hub 0 | 5202 series |
| Loader | `loader` (servo) | Control Hub servo port 0 | Continuous rotation |
| IMU | `imu` | Built into the Control Hub | Never unplug this |
| Cameras | `Webcam High`, `Webcam Ground` | USB | UP + FRONT |
| Odometry pods | `backleftodo`, `backrightodo`, `frontodo` | Expansion Hub | **Optional** — see Chapter 7 |

**Verified port map on the competition bot** (read from the hub over adb):

| Hub | Port | Device |
|-----|------|--------|
| Control Hub | 0 | `backright` |
| Control Hub | 1 | `backleft` |
| Control Hub | 2 | `frontright` |
| Control Hub | 3 | `frontleft` |
| Control Hub | servo 0 | `loader` |
| Control Hub | IMU | `imu` |
| Expansion Hub 2 | 0 | `intake` |
| Expansion Hub 2 | 1 | `flywheelleft` |
| Expansion Hub 2 | 2 | `flywheelright` |

**If a name in the config does not match the name in the code, the device is
simply not found.** The code never crashes for a missing device — it reports it
and continues. See Chapter 12.1.

## 5.2 The files that matter

If you change anything, it will be in one of these:

| File | Owns | Change it when |
|------|------|----------------|
| `TeamCode/rust/src/driveconfig.rs` | Manual mixing + Rust localization/diagnostic polarity | Drive commands or localization polarity change |
| `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/nativeapi/NativeRobot.java` | Physical motor direction, device names/aliases and hardware I/O | A wheel spins the wrong way or hardware setup changes |
| `TeamCode/rust/src/drivetrain_spec.rs` | Physical measurements (wheel size, RPM, geometry) | You measured something new |
| `TeamCode/rust/src/globals.rs` | Everything else (HSV, timeouts, gains, flywheel direction) | Game-day tweaks |
| `TeamCode/rust/src/pre_flight_check.rs` | The pre-flight report | You add a subsystem to check |

## 5.3 Motor direction — Java output + Rust localization

**Physical motor direction is applied where Java opens each motor in
`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/nativeapi/NativeRobot.java`:**

```java
frontLeft = driveMotor(hardwareMap, FRONT_LEFT, "frontLeft", false);
backLeft = driveMotor(hardwareMap, BACK_LEFT, "backLeft", true);
backRight = driveMotor(hardwareMap, BACK_RIGHT, "backRight", false);
frontRight = driveMotor(hardwareMap, FRONT_RIGHT, "frontRight", true);
```

The last argument is `true` for `REVERSE` and `false` for `FORWARD`.

**Rust localization and diagnostics use matching flags in
`TeamCode/rust/src/driveconfig.rs`:**

```rust
pub const FL_REVERSED: bool = false;  // frontleft / frontLeft
pub const FR_REVERSED: bool = true;   // frontright / frontRight
pub const BL_REVERSED: bool = true;   // backleft / backLeft
pub const BR_REVERSED: bool = false;  // backright / backRight
```

These directions match the hardware-tested Macaroni `DrivetrainFreshies`:
FL `FORWARD`, FR `REVERSE`, BL `REVERSE`, and BR `FORWARD`. Its mixer also uses
left Y for forward/back, left X for strafe, and right X for rotation.

### Verify the physical drivetrain

Many mecanum drivetrains mirror the two sides, but motor mounting and wiring
can require a different configuration. On this robot the rear pair is swapped
relative to the front pair. Do not infer direction from motor position alone.

After any direction change, lift the drive wheels off the ground and run
**Wheel Direction Test**. D-pad UP must drive straight forward; then verify
left-stick strafe and right-stick rotation separately.

### Manual TeleOp I/O

Normal **BioBuzz TeleOp** uses dead-wheel localization when all three dead
wheels are configured and does not read the four redundant drive-motor
encoders. If a dead wheel is missing, drive encoders remain available as the
localization fallback. Diagnostics, SelfPlay, and autonomous keep their sensor
behavior.

The Java adapter configures motor mode and direction once. Like Macaroni's
`motorSetup`, it writes power only when the requested output differs from the
last written value by more than `0.0005`; flywheel mode and zero-power behavior
are also changed only when necessary.

### Build identity and debug snapshots

**BioBuzz TeleOp** displays two diagnostic lines during INIT and operation:

- **Build**: BioBuzz semantic version, short Git commit, and `-dirty` when the
  APK was built with uncommitted source changes.
- **Debug hash**: the ten-character identifier of the most recently captured
  report, or a capture prompt before the first report.

The deployment scripts print the same build identity plus the full commit,
branch, and UTC build time. The BioBuzz identity is separate from the FTC SDK
application version; it does not replace the SDK `versionName` or `versionCode`.
Always record the displayed build when comparing robot behavior. A dirty build
cannot be tied to one commit without the corresponding uncommitted diff.

Press **D-pad DOWN** once during BioBuzz TeleOp INIT or operation to capture a
report. Only the rising edge captures; holding the button does not continuously
write files. The new **Debug hash** remains visible until another capture or an
app restart. Capture includes:

- Exact build metadata and the configured drivetrain directions.
- Raw controller, hardware-presence, sensor, localization, vision, and adapter
  error records from that tick.
- Configured device names, manufacturers, connection/port information, and a
  one-time full drive-encoder sample. Normal TeleOp still skips redundant drive
  encoder reads when all three dead wheels are present.
- Actual drive/intake/flywheel/loader outputs.
- Recent Java/native/apply/vision/telemetry/overall loop timing: last, average,
  p95, and maximum over a bounded 256-loop window.
- The associated asynchronous black-box session and `state.jsonl` history.

Reports are written by the existing background black-box writer as:

```text
/sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/blackbox/
    <session>/debug-<10-character-code>.json
```

With the Control Hub connected, retrieve the report and state history using:

```bash
bash scripts/fetch_debug_snapshot.sh ABCDEFGHIJ
```

Replace `ABCDEFGHIJ` with the displayed code. Files are saved under
`debug-snapshots/<code>/`, which is Git-ignored. The script also works with a
custom output directory as its second argument.

**The ten-character code identifies the report; it does not contain or compress
all diagnostic data.** The report must still be retrieved from the same Control
Hub. Camera frames are not pulled by default, and video plus a description of
observed wheel motion remain separate evidence.

### How to fix a wrong wheel

1. Update the matching direction in **both** `NativeRobot.java` (physical motor
   output) and `driveconfig.rs` (localization/diagnostic expectations).
2. `bash scripts/deploy_to_hub.sh`
3. Run **Wheel Direction Test** and confirm D-pad UP drives straight.

**Never rewire the hub to fix a direction.** Matching code edits are safer than
rewiring, which can introduce a second problem.

## 5.4 Flywheel spin direction

In `globals.kt`:

```kotlin
const val FLYWHEEL_LEFT_REVERSED = false
const val FLYWHEEL_RIGHT_REVERSED = true
```

Full swap procedure: **Chapter 8.3**.

## 5.5 Dead wheel (odometry pod) names

In `globals.kt`:

```kotlin
const val DEAD_WHEEL_PAR0_NAME = "backleftodo"
const val DEAD_WHEEL_PAR1_NAME = "backrightodo"
const val DEAD_WHEEL_PERP_NAME = "frontodo"
```

**These pods are optional.** If they are not in the Robot Configuration, the
robot automatically falls back to drive-motor odometry. See Chapter 7.

## 5.6 IMU orientation

The Control Hub is mounted on the **left side, pointing inward**:

| Property | Value |
|----------|-------|
| Logo faces | **RIGHT** |
| USB ports face | **UP** |

These live in `roadrunner/MecanumDrive.kt` (`Params`) and are live-tunable via
FTC Dashboard. **Wrong values = heading drift** — the robot turns the wrong way
when told to go straight, and field-centric driving behaves oddly.

If the hub is remounted, change these two values and re-flash.

---

# Chapter 6: Drivetrain — Directions, Odometry, Tuning

## 6.1 The drive hardware

| Property | Value | Where it comes from |
|----------|-------|--------------------|
| Motor | goBILDA 5203-2402-0019 | Spec sheet |
| Free speed | 312 RPM | Spec sheet |
| Gearbox | 19.2:1 | Spec sheet |
| Encoder | 28 counts/rev (motor shaft) | Spec sheet |
| Wheel diameter | 10.4 cm | **Measured** |
| Track width | 42 cm (left↔right wheel centers) | **Measured** |
| Wheelbase | 32 cm (front↔rear axle) | **Measured** |

**537.6 counts per wheel revolution** = 28 × 19.2. Everything else is derived
from that in `drivetrainspec.kt`. You never edit a derived constant.

## 6.2 Direction check — do this before anything else

Run **Wheel Direction Test** (Test group):

| Hold | Expect |
|------|--------|
| A | Only front-left spins |
| B | Only front-right spins |
| X | Only back-left spins |
| Y | Only back-right spins |
| D-pad UP | **The robot drives straight forward** |

The telemetry also shows each wheel's `dir=` (its polarity flag) and `enc=`
(its encoder position).

### If D-pad UP makes the robot STRAFE

One or two wheels are the wrong way. Look at the polarity printed on screen
and compare with the physical mounting: **FL/BL must be the same, FR/BR must
be the same, and the two pairs must be opposite.**

Fix: flip the wrong flag in `driveconfig.kt`, re-flash, re-test.

### If D-pad UP makes the robot SPIN IN PLACE

All four are wrong in the same direction, or two are flipped. Same fix.

### If the WRONG wheel moves

The hub config name does not match the code. Check the config over adb
(Chapter 3.6) and fix the name in `globals.kt`.

## 6.3 Odometry — where the robot thinks it is

The robot tracks its own position so it can drive to a target and so
autonomous can aim.

| Configuration | How position is computed | Quality |
|--------------|------------------------|---------|
| 3 dead wheels configured | Wheel odometry + IMU heading | **Good** — no slip |
| Dead wheels missing | Drive-wheel odometry + IMU heading | Fair — slips under acceleration |

**If dead wheels are missing, the robot still works.** This is deliberate. See
Chapter 7.

### Checking the odometry

Run **Drive Direction Check** (Test group):
- Press **A** → drives forward 50 cm.
- Hold **X** → the pose should read **x ≈ +19.7 inches**, **y ≈ 0**.

| What you see | Meaning |
|--------------|---------|
| x = +19.7, y = 0 | Perfect |
| x = +19.7, y = 5 | The robot drifted sideways — mecanum slip, or a wheel is binding |
| x = -19.7 | The robot drove backward (check Chapter 6.2) |
| x = 0 | The pose is not updating — the localizer is broken |

## 6.4 Road Runner tuning (optional — the robot drives without it)

The robot's trajectory controller has settings that **already have working
defaults derived from the hardware**. You do not need to tune them to make the
robot drive. Tune only to make it drive *better*.

Open FTC Dashboard at `http://<rc-ip>:8080` → **Config** →
`MecanumDrive$Params`.

| Setting | Default | Meaning |
|---------|---------|---------|
| `kS` | 0.6 | Static friction, in **volts** |
| `kV` | derived | Velocity feedforward, **volts per tick/sec** |
| `kA` | 0.0 | Acceleration feedforward |
| `maxWheelVel` | 50.0 | Max wheel speed, in/s |
| `axialGain` / `lateralGain` | 2.0 | in/s per inch of position error |
| `headingGain` | 2.0 | rad/s per radian of heading error |
| `axialVelGain` / `lateralVelGain` | 0.5 | in/s per in/s of velocity error |
| `headingVelGain` | 0.5 | rad/s per rad/s of heading error |

**The rule:** if the robot **undershoots** (does not reach the target), raise
`kV` slightly. If it **overshoots or oscillates**, lower it. If it converges
slowly without oscillating, raise the position gains a little.

**Do not set `kS`, `kV` or the gains to zero.** A zero feedforward means
Road Runner commands **no motor power at all** and every trajectory move
silently does nothing while the code looks fine. That is the single most
expensive mistake in this codebase, and it is why the defaults are derived
rather than zero.

## 6.5 How the mixing works

`DriveConfig.mix()` is the ONE mixing matrix, used by both the teleop and the
autonomous:

```
FL = forward + strafe + turn
FR = forward - strafe - turn
BL = forward - strafe + turn
BR = forward + strafe - turn
```

Scaled by `1 / (|forward| + |strafe| + |turn|)` so no wheel is ever asked for
more than full power.

Sign convention: **forward = +**, **strafe right = +**, **turn right
(clockwise) = +**.

---

# Chapter 7: The IMU, the Dead Wheels, and What Breaks Gracefully

## 7.1 The design rule

**Nothing optional may take the robot down.** The robot is expected to work
with cameras missing, dead wheels missing, the IMU missing or broken, the
loader missing, or the intake missing. Each of those is a **WARN** in the
pre-flight check, not a crash.

| Missing | What the robot does instead |
|---------|---------------------------|
| Cameras | Drives and shoots without aiming. No ball detection. |
| Dead wheels | Uses drive-motor odometry (more slip, still works) |
| IMU | Heading from wheel encoders only (drifts more) |
| One flywheel | Spins one wheel; cannot launch straight |
| Loader | Cannot feed balls into the flywheel |
| Intake | Cannot collect balls |

## 7.2 The IMU is safe now — here is why that mattered

Road Runner's `LazyHardwareMapImu.get()` calls `imu.initialize()`, which
**throws** if the IMU is present in the config but unhealthy (loose cable,
wrong orientation, hub still booting). The localizers call `get()` from their
constructor, so a lazy IMU meant **a bad IMU could crash every OpMode** —
including the bench tests you would use to diagnose it.

The IMU is now initialized eagerly inside a `try/catch`:

- If it initializes, its **yaw is zeroed**, so heading reads 0 for the robot's
  current orientation.
- If it fails or its orientation data cannot be read, the robot falls back to
  encoder-only heading and the pre-flight check reports a WARN with the reason.

### Why zeroing the yaw matters

The IMU's yaw is an arbitrary angle left over from whenever the hub was
powered on. Without a zero:

- Field-centric driving would be off by that unknown angle.
- An autonomous turn-to-heading would be off by that unknown angle.

Zeroing at the start of every OpMode makes heading meaningful and repeatable.

### If the IMU reports a WARN

1. Check the Control Hub is seated and powered.
2. Run **PRE-FLIGHT CHECK** — it prints the IMU error message.
3. The robot still drives. Only field-centric and auto-aim suffer.

## 7.3 The IMU as a backup for the dead wheels

The dead wheels measure position; the IMU measures heading. They are
independent, so:

- **Dead wheels present, IMU broken:** position is still good (the pods do not
  slip), but heading drifts. The robot drives straight-ish but turns
  accumulate error.
- **Dead wheels missing, IMU working:** heading is perfect, position slides.
  This is the common case and it is fine.

That independence is why both are optional: whichever one is present carries
the other.

## 7.4 If the robot's heading is wrong

Run **Drive Direction Check**, hold **X**, and rotate the robot 90°
counter-clockwise by hand.

| Reading | Meaning | Fix |
|---------|---------|-----|
| Heading goes **+90°** | IMU orientation is right | Nothing |
| Heading goes **−90°** | IMU orientation is wrong | Chapter 5.6 — swap logo/USB directions |
| Heading does not change | IMU is not being read | Chapter 12.3 |

---

# Chapter 8: Shooter & Flywheel

## 8.1 The shooter hardware

| Property | Value |
|----------|-------|
| Motors | 2× goBILDA 5203-2402-0001, 6000 RPM |
| Configuration | One wheel each side of the ball, **counter-rotating** |
| Feed | `loader` servo meters one ball at a time |
| Launch | Ball squeezed between the wheels and thrown forward |

## 8.2 Checking the flywheels

Run **Flywheel Direction Test** (Test group). Put the robot on a **stand** —
the wheels spin fast.

| Hold | Expect |
|------|--------|
| A | Only the LEFT wheel spins |
| B | Only the RIGHT wheel spins |
| X | BOTH spin — and they **counter-rotate** |
| Y | Everything stops |
| D-pad UP | Select 6000 RPM for the test |
| D-pad DOWN | Select the safer 2000 RPM default |

Telemetry shows commanded RPM, measured RPM, and current for each side. If stall
protection trips, both motors stop; clear the mechanism, then press **Back** to reset.

| Symptom | Cause | Fix |
|---------|-------|-----|
| Both wheels spin the same way | One direction flag is wrong | Chapter 8.3 |
| Measured RPM is negative for one side | That side's direction flag is flipped | Chapter 8.3 |
| A wheel does not reach the commanded RPM | Wheel is jammed, or the battery is low | Chapter 12.11 |
| Neither flywheel is configured | Wiring/config problem | Chapter 12.1 |

## 8.3 How to swap the flywheel spin direction

Two constants in `globals.kt`:

```kotlin
const val FLYWHEEL_LEFT_REVERSED = false
const val FLYWHEEL_RIGHT_REVERSED = true
```

| Symptom | Fix |
|---------|-----|
| **The ball comes out the BACK** (toward the robot) | Flip **BOTH** constants |
| **Only one wheel spins the wrong way** | Flip only that wheel's constant |
| **Wheels counter-rotate but the ball squirts sideways** | The two motors are **swapped left-for-right** in the hub config — swap the names there, or swap which constant drives which motor |
| **Measured RPM is negative for a wheel that looks normal** | That wheel's flag is flipped |

Procedure:

1. Edit `globals.kt`.
2. `bash scripts/deploy_to_hub.sh`
3. Run **Flywheel Direction Test** again. Confirm the wheels still counter-rotate
   and the measured RPMs are positive.

## 8.4 Why the shooter RPM is not always full speed

A full-power shot from 100 cm sails straight past the hive. The code picks
the RPM from the measured calibration curve if there is one, and otherwise
estimates it from projectile physics:

```
A ball squeezed between two flywheels leaves at roughly the flywheel's
surface speed. At a 45° launch, range d = v²/g, so:

    v     = sqrt(d * g)
    omega = v / (r * efficiency)
    RPM   = omega * 60 / (2π)
```

Constants in `globals.kt`:

| Constant | Default | Meaning |
|----------|---------|---------|
| `SHOOTER_FLYWHEEL_RADIUS_CM` | 3.8 | **Measure** the radius of ONE flywheel |
| `SHOOTER_TRANSFER_EFFICIENCY` | 0.55 | Fraction of surface speed the ball gets |
| `FLYWHEEL_MIN_FIRING_RPM` | 1000 | Never command less than this when firing |

Estimated RPM by distance with the defaults:

| Distance | 80 cm | 100 cm | 150 cm | 200 cm | 250 cm |
|----------|-------|--------|--------|--------|--------|
| RPM | 1279 | 1430 | 1752 | 2023 | 2262 |

The estimate is deliberately a little HIGH, so the robot **undershoots** rather
than overshoots — undershooting still scores at close range, overshooting sails
past.

### Measuring the real curve (10 minutes, once)

1. Run **Flywheel Calibration** (Test group).
2. **A** toggles the flywheel spin; **X** fires ONE ball.
3. **D-pad ↑/↓** picks the RPM step; **D-pad ←/→** fine-tunes ±25.
4. Film each shot side-on, with two tape marks a known distance apart in frame.
5. Analyze:
   ```bash
   cd tools && pip install -r requirements.txt
   python3 flywheel_analyzer.py --video shot_6000rpm_200cm.mp4 --rpm 6000 --distance-cm 200
   ```
   Click **1** = launch point, **2** and **3** = the tape marks, **c** confirms.
6. Paste the measured distances into `globals.kt`:
   ```kotlin
   var SHOOTER_CALIBRATION_DISTANCE_CM = doubleArrayOf(
       320.0,   // measured at 6000 RPM
       270.0,   // 5000 RPM
       225.0,   // 4000 RPM
       185.0,   // 3000 RPM
       150.0,   // 2000 RPM
       120.0,   // 1000 RPM
   )
   ```

Once two or more real points exist, `ShooterModel.isCalibrated()` is true and
the robot uses the measured curve.

## 8.5 The loader

The `loader` servo meters exactly one ball per stroke.

| Constant | Default | Meaning |
|----------|---------|---------|
| `LOADER_HOME_POSITION` | 0.0 | Gate closed |
| `LOADER_STROKE_END_POSITION` | 1.0 | One ball enters the flywheel |
| `LOADER_STROKE_MS` | 800 | Forward stroke duration |
| `LOADER_RETRACT_MS` | 600 | Return-to-home duration |

If balls jam in the loader, these two durations are the first things to
adjust (Chapter 12.9).

## 8.6 The shot confirmation

The robot knows a ball was fired because the flywheel RPM **dips** when the
ball passes through. Constants:

| Constant | Default | Meaning |
|----------|---------|---------|
| `SHOT_DIP_THRESHOLD_RPM` | 250 | Dip below baseline that counts as a shot |
| `SHOT_DETECT_WINDOW_MS` | 900 | How long after a stroke we watch |
| `SHOT_RECOVERY_TIMEOUT_MS` | 2500 | Wait for the wheels to recover |

If shots are not registering, lower `SHOT_DIP_THRESHOLD_RPM`. If false shots
are registering, raise it.

## 8.7 Flywheel stall protection

Each flywheel watches its encoder RPM and motor current. After the spin-up grace
period, a wheel reading no more than 150 RPM while drawing stall current for
750 ms stops **both** motors. Ordinary ball-load dips reset the timer. A missing
current reading falls back to RPM-only detection; a missing motor is never
treated as stalled.

| Constant | Default | Purpose |
|----------|---------|---------|
| `FLYWHEEL_SPINUP_SEC` | 2.0 s | Grace after a new RPM target |
| `FLYWHEEL_STALL_MAX_RPM` | 150 | Maximum speed considered stalled |
| `FLYWHEEL_STALL_CURRENT_A` | 3.5 A | Loaded-current threshold; validate on the real robot |
| `FLYWHEEL_STALL_SUSTAIN_MS` | 750 ms | Required continuous stall duration |

A stall is latched: priming, firing, or `stop()` does not clear it. Remove the
obstruction, then press **Back** in TeleOp, SelfPlay, Flywheel Direction Test,
or Flywheel Calibration. Autonomous aborts firing instead of resetting itself.
Use the current telemetry and Black Box fields to check the threshold against
normal spin-up and shooting loads before competition.

---

# Chapter 9: Vision

## 9.1 What vision is for

| Function | Needs |
|----------|-------|
| Find the hive (AprilTag) | UP camera + calibrated focal length |
| Find balls and flowers | FRONT camera + tuned HSV ranges |
| Correct the robot's pose | Both cameras + calibrated extrinsics |
| Aim assist (RB in teleop) | Both cameras |
| Autonomous collect and align | Both cameras |

**Missing cameras is a WARN, not a FAIL.** The robot drives and shoots without
them; it just cannot aim or find balls.

## 9.2 The two camera jobs

| Camera | Config name | Mount | Looks at |
|--------|-------------|-------|----------|
| UP | `Webcam High` | Upright/normal, facing forward | AprilTags on the hive and forward structures |
| FRONT | `Webcam Ground` | Upside down, tilted 25° from vertical toward the front | Balls and flowers on the floor |

If only one camera is present, the code runs with that one. If both are
missing, the vision stack is not built at all and the teleop says
`MANUAL ONLY`.

## 9.3 Calibrating the cameras (required for world-model accuracy)

Logitech specifies **720p/30 fps and a 55° diagonal FOV** for the C270. It does
not publish exact horizontal intrinsics. The code derives the nominal 640×480
focal length (about **768.39 px**) from that diagonal specification and scales
it by image width for the other camera. This assumes the specification refers
to the full 4:3 sensor; cropping, lens variation, and focus can change the real
value. The specification is a good default, not a centimeter-accuracy guarantee.

To check the actual focal length:

1. Print an AprilTag that is **NOT** a BioBuzz hive tag (IDs 30–45 are hive
   tags; use ID 1 from the 36h11 family).
2. Measure the **black square** width in mm — not the white border.
3. Tape it flat, dead-center in front of one camera, facing it squarely.
4. Measure the lens-to-tag distance.
5. Run **Camera Calibration (C270)** (Test group).
   - **D-pad ↑/↓** = distance (+1 cm; hold **X** for 10 cm)
   - **D-pad ←/→** = tag width (+1 mm; hold **X** for 10 mm)
   - Hold **A** → averages 30 frames and shows a stable focal length
6. Write the value into `vision/VisionConfig.kt`:
   ```kotlin
   // UP_CAMERA.intrinsics
   focalLengthPx = C270_FOCAL_LENGTH_PIXELS * 800.0 / 640.0,

   // FRONT_CAMERA.intrinsics
   focalLengthPx = C270_FOCAL_LENGTH_PIXELS,
   ```

Sanity checks on the calibration screen: "dist with cfg" should match your tape
measure. The nominal horizontal FOV at 640×480 is about 45.2° from the official
55° diagonal specification; the measured value can differ with the camera crop.

### Floor projection and the near blind boundary

The down camera does **not** use apparent ball width as its range. It projects
the detected pixel ray onto the floor using the camera mount. Measure these on
the physical robot:

1. Lens height above the floor and lens forward/left offset from robot center.
   Write them to `FRONT_CAMERA.extrinsics.positionXcm/Ycm/Zcm`.
2. Optical-axis tilt **from vertical**, not from horizontal. The down mount is
   25° and physically upside down, so `FRONT_CAMERA.extrinsics.rollDeg = 180`.
   Verify tilt with an angle gauge and set `GROUND_CAM_TILT_FROM_VERTICAL_DEG`.
   The high camera is upright and forward-facing: pitch and roll are zero.
3. Run **Camera Calibration (C270)**. Put tape marks or marked sticks at known
   robot-center distances (for example 30, 60, and 100 cm), then place a real
   ball on each mark. The `FLOOR` rows show modeled distance, bearing, and
   uncertainty. Repeat with balls left and right of center.
4. If every range has the same scale error, recheck focal length. A constant
   offset indicates mount position/height error; error that changes strongly
   with range indicates tilt error. The displayed **near blind edge** is the
   modeled last visible centerline distance at the nearer horizontal image edge
   (bottom for an upright camera, top for the upside-down down camera).

Do not enable blind-pickup guidance in a match until these measured targets
agree at several distances. Edge-clipped detections deliberately receive high
uncertainty and cannot be treated as precise terminal measurements.

## 9.4 Tuning the ball colors

Run the desktop calibrator with a game piece under the camera in competition lighting:

```bash
python3 tools/hsv_calibrator.py --camera 0
```

Adjust until the overlay box hugs the piece tightly with no noise, then copy the
paste-ready values into the `globals.kt` HSV constants.

### Current HSV defaults

```kotlin
POLLEN_HSV_RANGE          = intArrayOf(14, 35, 100, 255, 100, 255)
NECTAR_BLUE_HSV_RANGE     = intArrayOf(100, 140, 100, 255, 100, 255)
NECTAR_RED_HSV_RANGE      = intArrayOf(0, 12, 100, 255, 100, 255)
NECTAR_RED_WRAP_HSV_RANGE = intArrayOf(168, 180, 100, 255, 100, 255)
FLOWER_GREEN_HSV_RANGE    = intArrayOf(45, 80, 50, 255, 50, 255)
ROBOT_DARK_HSV_RANGE      = intArrayOf(0, 180, 0, 120, 0, 90)
```


## 9.5 Validating vision before autonomous

Run **Visual Localization Test** (Test group). It runs 6 checks:

1. **Stationary** — features stable
2. **Rotation** — heading tracks
3. **Translation** — position tracks
4. **Obstruction** — recovers when the view is blocked
5. **One camera blocked** — handles a single camera loss
6. **Both blocked** — goes quiet instead of lying

**All 6 must pass** before enabling pose fusion
(`FUSION_ENABLED_DEFAULT = false` by default — it stays off until you do).

## 9.6 Vision settings you can live-tune

FTC Dashboard → Config → `VisionTuning`:

| Parameter | Default | When to adjust |
|-----------|---------|----------------|
| `MAX_FEATURES` | 60 | More features = better tracking, slower |
| `DETECTION_QUALITY` | 0.05 | Lower = more features, more noise |
| `DETECTION_MIN_DISTANCE_PX` | 15.0 | Prevent feature clustering |
| `LK_WINDOW_SIZE` | 21 | Larger = more robust, slower |
| `LK_PYRAMID_LEVELS` | 3 | Pyramid levels |
| `LK_MAX_ERROR_PX` | 4.0 | Track rejection threshold |
| `LK_MIN_TRACKS` | 25 | Reacquire below this |
| `LK_REACQUIRE_INTERVAL_FRAMES` | 15 | Periodic re-detection |
| `RANSAC_ITERATIONS` | 40 | More = robust, slower |
| `RANSAC_INLIER_THRESHOLD_PX` | 3.0 | Pixel tolerance for an inlier |
| `RANSAC_MIN_INLIERS` | 12 | Minimum for a valid transform |
| `FUSION_ENABLED_DEFAULT` | false | Master gate for pose fusion |
| `FUSION_MIN_CONFIDENCE` | 0.35 | Below this, vision never moves the pose |
| `FUSION_MAX_GAIN` | 0.20 | Max correction per update |
| `FUSION_MAX_STEP_IN` | 0.30 | Max translational correction (inches) |
| `FUSION_MAX_STEP_DEG` | 2.0 | Max heading correction (degrees) |
| `FUSION_RESEED_MS` | 2500 | Re-seed the visual pose after loss |
| `GUIDANCE_K_FORWARD` | 0.10 | Vision guidance P gain (forward) |
| `GUIDANCE_K_STRAFE` | 0.10 | Vision guidance P gain (strafe) |
| `GUIDANCE_K_TURN` | 0.02 | Vision guidance P gain (turn) |
| `GUIDANCE_POS_TOLERANCE_IN` | 0.75 | Settle tolerance (inches) |
| `GUIDANCE_HEADING_TOLERANCE_DEG` | 3.0 | Settle tolerance (degrees) |
| `GUIDANCE_SETTLE_FRAMES` | 5 | Frames in tolerance to finish |
| `GUIDANCE_TIMEOUT_MS` | 4000 | Max guidance time |
| `GUIDANCE_CONFIDENCE_FLOOR` | 0.45 | Refuse to move below this confidence |

## 9.7 Camera performance and the 20 FPS target

Match vision keeps full camera resolution, HSV bounds/contours, AprilTag detail,
neural model accuracy, and JPEG quality. Performance comes from eliminating
duplicate work and CPU contention:

- Both camera portals explicitly use **MJPEG transport**. EasyOpenCV otherwise
  defaults to uncompressed **YUY2** and can warn that the camera is limited to
  20 FPS even though its MJPEG mode supports more. Resolution and detector
  settings are unchanged; this removes a USB-bandwidth bottleneck, not vision detail.
- Camera previews are paused by default in match OpModes. In **BioBuzz TeleOp**,
  **D-pad Up** resumes/pauses the complete preview, including feature overlays,
  exact blob contours, and tag outlines. Diagnostic OpModes keep previews enabled.
  If the SDK cannot allocate distinct preview IDs, previews report `UNAVAILABLE`
  and camera processing continues without them.
- Optical flow, RANSAC, and landmark mapping are off until visual guidance or
  pose correction actually requests them. Guidance restores the previous state
  when it finishes. **Visual Localization Test** still runs the complete pipeline.
- AprilTag detection uses one native thread and runs only during hive
  alignment/scoring, not throughout collection. Detection detail is unchanged.
- The FRONT camera uses one HSV conversion for all colors. Contour mode, area
  thresholds, and `minAreaRect` geometry are unchanged; native contours are
  explicitly released after each immutable snapshot.
- TFLite uses a bounded worker with two reusable buffers and one inference
  thread. The camera never waits for inference; model input and decoding are
  unchanged. If inference cannot keep up, excess frames drop instead of stalling
  the camera, just as the old blocking path effectively dropped them.
- State-log writes and JPEG encoding use low-priority background writers.
  World-model logs are actually limited to `BLACKBOX_STATE_LOG_HZ`; JPEG capture
  remains at the configured rate and quality on both cameras.
- TeleOp keeps every telemetry field but formats/transmits it at 10 Hz instead
  of rebuilding the dashboard every motor-control iteration.

### Control Hub CPU profiling

**BioBuzz TeleOp** and **Neural Net Test** sample Linux procfs once per second,
showing total Robot Controller CPU, the hottest named threads, and Java/native
heap use. The same data is written to Black Box `cpu` records. Percentages are
multi-core, so over 100% is valid. **Neural Net Test** also breaks HSV time into
conversion and the three most expensive color/robot contour passes.

Collect at least 30 seconds during normal driving, then capture and shooting
assists. Use those records to choose the next optimization. Do not remove
OpenCV or TFLite merely because they are libraries: their hot operations are
native and already optimized. Custom code is justified where it removes actual
duplicate work, as with the shared HSV processor, not where it reimplements the
same native algorithms with extra JNI overhead.

### Formatting crash diagnostics

All production format calls use `SafeFormat.kt`. Valid output is unchanged. An
illegal conversion now returns the original format, arguments, and exception in
readable text instead of killing the OpMode, and emits a `format_error` Black
Box event with the same diagnostic data. If this appears in telemetry or a log,
use the displayed format string to locate the underlying bad conversion.

Telemetry values use `addText`, which forces the `Object` overload and displays
Strings literally. This prevents a percent-formatted result from being parsed a
second time by `TelemetryImpl`. Intentional `caption, format, args...` calls use
`addFormatted`, preserving the SDK's native formatting API. The source audit
rejects direct `addData` calls outside that wrapper. `TelemetryCompositionTest`
reproduces the original exception in the real `TelemetryImpl` and proves that
`addText` composes the same percent-formatted value without throwing.

`FormatStringAuditTest` also scans every production `.fmt`, `safeFormat`, and
`String.format` literal and validates it with Java's actual `Formatter`, failing
with the exact file, line, and conversion before code reaches the robot.

**UP CAM fps** and **FRONT CAM fps** in telemetry report the complete portal
rate, not a localization-only rate. **Neural Net Test** also reports HSV
processing milliseconds, neural-worker inference time, and dropped worker frames.
Run it on the Control Hub and verify **both cameras stay at or above 20 FPS**
with preview off, then check **BioBuzz TeleOp** during capture and shooting
assists. Desktop JVM tests cannot measure USB camera throughput or Control Hub
CPU contention, so a desktop build alone is not proof of the hardware FPS target.

## 9.8 Predictive ball world model

`WorldModel` keeps field-relative ball, flower, and opponent tracks after they
leave the image. Each ball has position, velocity, observation count, and a
position uncertainty (`sigmaCm`), all included in Black Box records.

- Fresh HSV and neural detections correct the track; capture timestamps use the
  matching recent robot pose so camera latency does not shift the field point.
- Hidden balls use an exact rolling-deceleration rollout. Position uncertainty
  grows during occlusion and shrinks when a compatible fresh sighting arrives.
- A predicted opponent sweep through a hidden ball marks it **contested**. The
  planner will not chase it until fresh vision revalidates it.
- Ordinary pursuit stops after `DEAD_RECKON_MAX_AGE_SEC` (3 s), when contour
  quality is insufficient, or when uncertainty exceeds `CHASE_MAX_SIGMA_CM`.
- Within `TERMINAL_HANDOFF_CM`, a lost target enters a slower blind approach.
  It is limited to `TERMINAL_BLIND_TIMEOUT_MS` (1.4 s) and the stricter
  `TERMINAL_MAX_SIGMA_CM`. Contested, expired, or over-uncertain targets stop
  drive motion rather than being chased indefinitely.
- Pickup is confirmed by intake current or a bounded contact dwell. Blind mode
  never assumes that disappearing from the camera alone means pickup succeeded.
- Without a usable robot pose, TeleOp does not invent field motion: capture
  assist uses live detections only.

### Automatic rolling-deceleration calibration

Rolling resistance is not a C270 specification and cannot be computed exactly
from ball geometry alone: it depends on the ball, carpet/field tiles, dust, and
contact. The robot can measure it for you using the relation
`v² = v0² - 2*a*distance`:

1. Keep the robot completely still and run **Camera Calibration (C270)**.
2. Press **B**, then roll ONE ball straight through the down camera's view for
   at least 30 cm without hitting the intake, walls, or another robot.
3. Press **B** again before the ball stops or leaves view. The fit uses every
   tracked segment; no timer, phone, or manual acceleration calculation is needed.
4. Read `ROLLING FIT`: deceleration, R² fit quality, path length, and samples.
   Reject collisions or curved paths and repeat. A good fit has R² near 1.
5. Repeat in the opposite direction. `ROLLING MEDIAN` combines the valid runs;
   copy that value into `BALL_ROLLING_DECELERATION_CM_PER_SEC2`. **Y** clears runs.

The default 55 cm/s² is only a starting estimate. This is rolling/contact
estimation, not a full rigid-body simulation; unexpected collisions are
represented by growing uncertainty and invalidation.

---

# Chapter 10: Autonomous

## 10.1 Before you run autonomous

Autonomous is the most fragile mode. Run this checklist **every time**:

- [ ] **Simple 50cm Out-Back** works (it is the simplest autonomous there is)
- [ ] **PRE-FLIGHT CHECK** shows no FAILs
- [ ] **Visual Localization Test** passes all 6
- [ ] **Flywheel Calibration** spins up cleanly
- [ ] Alliance is correct: **D-pad ← = RED**, **D-pad → = BLUE**, during INIT
- [ ] The robot starts where you expect it (the IMU yaw is zeroed at start,
      so heading 0 = the way the robot is facing when the OpMode starts)

## 10.2 How autonomous works

30 seconds, budgeted by a `PhaseClock`:

```
COLLECT → (FLOWER) → POLISH → ALIGN → FIRE → PARK
```

| Phase | What it does | Timeout |
|-------|--------------|---------|
| COLLECT | Intake on, pursue fresh or acceptably certain predicted balls, use a bounded slow blind approach, confirm pickup | 9 s |
| FLOWER | Optionally pull a ball from a flower | 6 s |
| POLISH | One vision-guidance nudge to clean up pose drift (first cycle only) | — |
| ALIGN | Turn and drive until the hive is in the shooting window | 8 s |
| FIRE | Spin up, meter balls one at a time, confirm each shot | reserve 6 s |
| PARK | Back off 12 inches along the robot's heading | reserve 3 s |

The reserves mean the robot always parks, even if it ran out of time early.

## 10.3 The shooting window

The robot only fires when the hive is:

- between `SHOOT_MIN_RANGE_CM` (60) and the curve's reach (140 until measured)
- within `SHOOT_MAX_BEARING_DEG` (10) of straight ahead

If the hive is outside that window, the robot **drives closer** instead of
shooting. That is intended.

## 10.4 If autonomous does nothing at all

| Symptom | Cause | Fix |
|---------|-------|-----|
| Robot parks immediately, says "AUTONOMOUS HARDWARE NOT DETECTED" | Something in the required list is missing | Pre-flight check names it. Chapter 12.1 |
| Robot drives but never aims | Cameras missing or not seeing the hive | Chapter 9 |
| Robot aims but never shoots | Shooter not reaching speed, or the loader is missing | Chapter 8 |
| Robot shoots but the count is zero | The RPM dip is not being detected | Lower `SHOT_DIP_THRESHOLD_RPM` (Chapter 8.6) |
| Robot drives the wrong way | Motor polarity | Chapter 6.2 |

## 10.5 Tuning autonomous without a robot

Every autonomous timeout is a constant in `globals.kt`, so you can change the
behaviour of the robot from your laptop:

| Constant | Default | Effect |
|----------|---------|--------|
| `AUTONOMY_PERIOD_SEC` | 30.0 | Total autonomous length |
| `AUTONOMOUS_COLLECT_TIMEOUT_MS` | 9000 | How long it hunts for a ball |
| `FLOWER_PULL_TIMEOUT_MS` | 6000 | Flower attempt length |
| `MIN_CYCLE_REMAINING_SEC` | 14.0 | Minimum time to start another cycle |
| `AUTONOMY_PARK_RESERVE_SEC` | 3.0 | Time always kept for parking |
| `AUTONOMY_FIRE_RESERVE_SEC` | 6.0 | Time always kept for shooting |

**Make the robot more conservative at a competition**: raise
`MIN_CYCLE_REMAINING_SEC` so it stops starting cycles it cannot finish.

---

# Chapter 11: TeleOp

## 11.1 Controls

| Input | Action |
|-------|--------|
| Left stick Y | Forward / back |
| Left stick X | Strafe left / right |
| Right stick X | Turn |
| **Y** | Toggle direct raw-stick ↔ assisted driving (raw-stick is the default) |
| **Left stick button** | Toggle field-centric driving in assisted mode |
| **Right stick button** | Toggle pose hold in assisted mode |
| **A / Cross** | Toggle forward intake |
| **X / Square** (hold) | Reverse intake; release to restore the forward-intake toggle |
| **RB / R1** | Run one loader stroke/retract cycle (rising edge; does not require flywheel AT SPEED) |
| **RT / R2** (hold) | Analog flywheel speed, 0–3000 RPM; release to stop |
| **LB / L1** (hold, assisted mode) | Ball capture assist — pursue the nearest acceptably certain live/predicted ball; live-only without pose |
| **D-pad ↑** | Resume/pause full camera preview; pause for maximum FPS |
| **D-pad ←/→** (during INIT) | Select RED / BLUE alliance |

## 11.2 Direct and assisted driving

**Direct raw-stick driving is the default.** The left stick always controls
forward/back and strafe, and right-stick X always controls rotation. Automatic
field-centric, capture, anchor, dodge, pin-escape, and pose-hold corrections
cannot modify these commands. The tilt safety stop remains active.

Press **Y** to opt into assisted driving. In that mode:

| Mode | What it does |
|------|--------------|
| **Robot-centric** (default) | Sticks move the robot relative to itself |
| **Field-centric** (L-stick button) | Push forward = drive away from you, always |
| **Pose hold** (R-stick button) | When the sticks are centred, the robot holds its spot |

## 11.3 The Y-button drive scheme

Both schemes use exactly the mixing and polarity from
`TeamCode/rust/src/driveconfig.rs` — the same hardware-tested scheme as Macaroni's `DrivetrainFreshies`. Press Y again
to return to direct raw-stick driving if the assists feel sluggish or fight you.

## 11.4 Assists

| Assist | Behaviour | Needs |
|--------|-----------|-------|
| **LB / L1** ball capture | Adds forward/strafe guidance toward the nearest ball and approaches an 18 cm standoff; the driver retains turn control | FRONT camera; pose enables predicted world tracks |

There is **no persistent hive target lock, automatic shoot-align or automatic
TeleOp firing**. The UP camera's `HIVE ZONE`, distance and bearing telemetry are
information for the driver. RT/R2 controls flywheel RPM and RB/R1 runs the
loader independently. SelfPlay and autonomous have separate distance-based RPM
and automatic shooting logic.

With no cameras the assists are simply absent — the robot still drives.

## 11.5 If the robot drives but feels wrong

| Symptom | Likely cause | Fix |
|---------|-------------|-----|
| Robot strafes when pushing forward | Motor polarity | Chapter 6.2 |
| Turning the wrong way | The turn sign, or an IMU orientation problem | Chapter 6.2, then 7.4 |
| Field-centric drifts | IMU heading is wrong | Chapter 7.4 |
| Robot creeps when the sticks are centred | Pose hold is on and the pose is drifting | Toggle pose hold off (**R**-stick button) |
| Robot drifts sideways when driving | Mecanum slip, or a binding wheel | Chapter 12.2 |
| Assists do nothing | Cameras missing or not seeing anything | Chapter 9 |
| Robot cuts power suddenly | Tilt guard tripped (only if `TILT_GUARD_ENABLED = true`) | Chapter 12.10 |
| Robot shakes / oscillates | Too much pose hold, or bad odometry | Turn pose hold off; check odometry (6.3) |

## 11.6 Teleop tuning constants

| Constant | Default | Adjust if |
|----------|---------|-----------|
| `TELEOP_FIELD_CENTRIC_DEFAULT` | false | You want field-centric every match |
| `TELEOP_POSE_HOLD_DEFAULT` | true | You want the robot to hold position by default |
| `TELEOP_INPUT_DEADZONE` | 0.08 | The sticks drift at centre |
| `TELEOP_HOLD_POSITION_KP` | 0.06 | Pose hold is too weak / too strong |
| `TELEOP_HOLD_HEADING_KP` | 0.02 | Heading hold too weak / too strong |
| `TELEOP_HOLD_MAX_POWER` | 0.25 | Pose hold fights the driver |

---

# Chapter 12: Troubleshooting — Every Symptom

**Find your symptom. Follow that section. Do not skip ahead to tuning.**

## 12.1 "A device is missing" / "AUTONOMOUS HARDWARE NOT DETECTED"

**Symptom:** the pre-flight check reports a missing device; an OpMode says
`HardwareMap.get() throws`; a subsystem does nothing.

**Cause:** the Robot Configuration on the Control Hub does not contain a device
with the name the code asks for.

**Fix:**

1. Read the config from the robot:
   ```bash
   adb shell 'ls /sdcard/FIRST/*.xml'
   adb shell 'cat /sdcard/FIRST/<name>.xml'
   ```
2. Compare those names with the code's names (`globals.kt`):
   - `DrivetrainFrontLeft` = `"frontleft"` etc.
   - `FlywheelLeftMotor` = `"flywheelleft"`, `FlywheelRightMotor` = `"flywheelright"`
   - `IntakeMotor` = `"intake"`
   - `LoaderServoName` = `"loader"`
   - `RR_IMU_NAME` = `"imu"`
   - `UP_CAM_NAME` = `"Webcam High"`, `GROUND_CAM_NAME` = `"Webcam Ground"`
   - `DEAD_WHEEL_PAR0_NAME` = `"backleftodo"` etc.
3. If the names differ, either rename the device in the Driver Station
   (**Program & Manage → Robot Controller → Configure Robot**) or change the
   constant in `globals.kt` to match.
4. Re-flash and re-run the pre-flight check.

**Which devices are actually required?**

| Required for | Devices |
|--------------|---------|
| Driving at all | The 4 drive motors |
| Autonomous | Drive motors + cameras + IMU + 2 flywheels + intake + loader |
| Teleop | Drive motors (everything else is optional) |

## 12.2 "A wheel spins but the encoder does not move"

**Symptom:** the wheel spins, but its encoder number is frozen.

**Cause:** the encoder wire is loose, or the encoder is dead.

**Effect:** that wheel's closed-loop control does not work. Position moves and
velocity control on that wheel will not behave.

**Fix:**

1. Reseat the motor's encoder connector at the hub. Push it in firmly.
2. Try a different hub port for that motor.
3. If it is still frozen, the encoder is dead — the robot can still drive with
   raw power (that is exactly why **Wheel Direction Test** uses raw power),
   but position control will not work on that wheel.

## 12.3 "The IMU is broken" / "heading is wrong"

**Symptom:** pre-flight check says the IMU failed to initialize, or heading
does not respond.

**Fix:**

1. The robot still drives (encoder heading). It is a WARN, not a FAIL.
2. Check the Control Hub is seated and powered.
3. Check the IMU orientation (Chapter 5.6): logo RIGHT, USB UP. Wrong values
   do not crash the IMU — they just make heading wrong.
4. Run **Drive Direction Check**, hold **X**, rotate the robot 90° CCW by
   hand. Heading must read about +90°.

## 12.4 "The flywheel does not spin up"

**Symptom:** pre-flight check says the flywheel did not reach its RPM.

| Cause | Check |
|-------|-------|
| Motor not configured | Pre-flight check reports it missing (12.1) |
| Battery too flat | Pre-flight check battery line (12.11) |
| Wheel jammed | Turn the flywheel by hand — it should spin freely |
| Direction flag is wrong | Run **Flywheel Direction Test** (8.2) |

## 12.5 "The robot drives but the pose is wrong"

Run **Drive Direction Check** (Chapter 6.3) and read the table there.

| Reading | Cause | Fix |
|---------|-------|-----|
| x correct, y drifts | Mecanum slip, or a wheel binding | Check wheel tightness; dead wheels would fix it |
| x and y both wrong | Wrong polarity, or the localizer is confused | Chapter 6.2 |
| Pose does not change at all | Localizer not running | Check the IMU (12.3); check the dead wheel names |

## 12.6 "The robot drives BACKWARD when I push forward"

Motor polarity. Chapter 6.2. Note that flipping **all four** flags reverses
the robot; flipping one or two makes it strafe or spin.

## 12.7 "The build fails"

```bash
./gradlew :TeamCode:assembleDebug
```

The **first** `e:` line is the real error. Common ones:

| First `e:` line | Meaning | Fix |
|-----------------|---------|-----|
| `Unresolved reference 'X'` | A symbol does not exist | Check the spelling; it may live on another branch |
| `SDK location not found` | `local.properties` missing | Run the setup script (Chapter 2) |
| `Unsupported class file major version` | Java too old | JDK 17+ |
| `Could not resolve all artifacts` | Network/proxy | Check the network and retry |

Then also run the tests: `./gradlew :TeamCode:test`.

## 12.8 "The app installs but does not start"

Chapter 3.4. Get the crash:

```bash
adb logcat -d -t 400 | grep -iE "FATAL EXCEPTION|AndroidRuntime"
```

## 12.9 "Balls jam in the loader"

| Constant | Default | Adjust if |
|----------|---------|-----------|
| `LOADER_STROKE_MS` | 800 | The ball does not fully enter → raise |
| `LOADER_RETRACT_MS` | 600 | The next ball does not seat → raise |
| `LOADER_STROKE_END_POSITION` | 1.0 | The ball is pushed too far/short → tune |
| `LOADER_HOME_POSITION` | 0.0 | The gate does not close → tune |

## 12.10 "The robot cuts out its power"

**Symptom:** drive power drops to zero unexpectedly.

**Cause:** if `TILT_GUARD_ENABLED = true`, tilting more than `TILT_GUARD_DEG`
(28°) cuts drive power. The automatic cutoff is **disabled by default** because
it false-tripped too often; tilt-angle telemetry remains available.

**Fix:** put the robot flat. If you re-enable the cutoff and it trips on flat
ground, validate the IMU orientation first (Chapter 5.6). Re-enable only after
repeated level-ground and controlled-tilt tests behave correctly.

## 12.11 "The battery is low / the robot is slow"

Pre-flight check prints the battery voltage. Under load it must stay above
`BATTERY_MIN_VOLTS` (12.0 V).

| Symptom | Fix |
|---------|-----|
| Voltage below 12 V | Change the battery |
| Voltage collapses when the flywheel spins | The battery is old or the connector is loose |
| Everything slow at 13 V | The flywheels draw a lot — expected |

## 12.12 "Nothing happens when I press START"

| Cause | Check |
|-------|-------|
| The OpMode is not selected | Driver Station → INIT → select it → START |
| It is waiting in INIT | The code prints a banner during INIT; that is normal |
| The robot is on the wrong mode | Check the DS mode selector is on the robot |

## 12.13 "Vision sees nothing"

| Check | How |
|-------|-----|
| The right camera is doing the job | Ball detection uses the **FRONT** camera |
| Focal length is calibrated | Chapter 9.3 |
| HSV ranges are tuned for the lighting | Chapter 9.4 |
| The camera is actually plugged in | Try a different USB port |

## 12.14 "The robot is not on the Driver Station opmode list"

The APK is old or failed to install. Re-flash (Chapter 3) and confirm
`FLASH COMPLETE AND VERIFIED`.

## 12.15 The full OpMode catalog

Every OpMode on the Driver Station, what it is for, and when to use it.

### Test group — diagnostics (use these to fix things)

| OpMode | What it does | Use it when |
|--------|--------------|-------------|
| **PRE-FLIGHT CHECK** | Checks every subsystem, verifies manual encoder movement, holds PASS/WARN/FAIL on screen | **Before every match.** Start here |
| **Wheel Direction Test** | Spins one drive wheel at a time | The robot drives the wrong way (6.2) |
| **Flywheel Direction Test** | Spins one flywheel at a time | The ball shoots backward or sideways (8.2) |
| **Drive Direction Check** | Drives 50 cm, shows the pose | The robot's position estimate is wrong (6.3) |
| **Flywheel Calibration** | Steps the flywheel through RPMs and fires one ball per step | You are measuring the shooter curve (8.4) |
| **Visual Localization Test** | 6 vision checks (stationary, rotation, translation, ...) | Before enabling autonomous vision (9.5) |
| **Camera Calibration (C270)** | Measures the camera focal length | Distances or aiming are wrong (9.3) |
| **Neural Net Test** | Shows the neural detector and P(hit) table | Diagnostic only — classical CV is what the robot uses |

### The two competition OpModes

| OpMode | Group | Use it for |
|--------|-------|------------|
| **BioBuzz TeleOp** | TeleOp | Driver-controlled match |
| **BioBuzz Autonomous** | Auto | Autonomous match |

### Diagnostic OpMode

| OpMode | Group | Use it for |
|--------|-------|------------|
| **BioBuzz SelfPlay TeleOp** | TeleOp | Watching what the AI *would* do while a human drives. Diagnostic only — it does not drive the robot |

### Auto group

| OpMode | Group | Use it for |
|--------|-------|------------|
| **Simple 50cm Out-Back** | Auto | The simplest possible autonomous check — drive 50 cm and return. **Run this before trusting the real autonomous** |
| **BioBuzz Autonomous** | Auto | The real autonomous |

## 12.16 "Everything is broken and I have no idea"

Do these in order and read every output:

```bash
bash scripts/deploy_to_hub.sh     # does it build, install, and run?
```
Then on the robot: **PRE-FLIGHT CHECK**. Then use the FAIL lines to pick the
section above.

If the build fails, fix that first — nothing else can be diagnosed until the
code runs.

---

# Chapter 13: Advanced — Extending the Codebase

## 13.1 Repository layout

```
16660-BioBuzz/
├── build.gradle / build.common.gradle / build.dependencies.gradle
├── settings.gradle                     # Stable BioBuzz root; includes :FtcRobotController, :TeamCode
├── .run/Control Hub.run.xml            # Android Studio build + install + launch configuration
├── local.properties                    # YOUR SDK path — gitignored, generated by setup scripts
├── scripts/                            # Setup + deployment for macOS, Linux, Windows
│   ├── setup.sh                        # Universal macOS/Linux setup
│   ├── setup-unix.sh                   # Shared Unix implementation
│   ├── setup-mac.sh / setup-linux.sh   # Backward-compatible aliases
│   ├── setup-windows.ps1
│   ├── deploy_to_hub.sh
│   └── deploy_to_hub.ps1
├── docs/LEGALITY-REVIEW.md             # Black Box rules analysis
├── tools/                              # Python desktop tools (HSV, flywheel, blackbox)
└── TeamCode/
    ├── build.gradle                    # Android module; applies the Rust build integration
    ├── rust.gradle                     # Cargo/rustc/Python discovery and Android Cargo tasks
    ├── rust/
    │   ├── Cargo.toml / Cargo.lock     # Rust package, host rlib + Android cdylib
    │   └── src/
    │       ├── lib.rs                  # Rust module root
    │       ├── android.rs              # JNI exports used by BioBuzzNative.java
    │       ├── engine.rs               # Versioned engine interface and per-OpMode handles
    │       ├── batch.rs                # Native input/output record encoding
    │       ├── runtime.rs              # OpMode factory, sensor ingestion, subsystem composition
    │       ├── diagnostic_runtime.rs   # Small diagnostic OpMode dispatch
    │       ├── globals.rs              # Hardware names and shared tunables
    │       ├── driveconfig.rs          # Macaroni motor polarity and direct mecanum mixing
    │       ├── drivetrain_spec.rs      # Physical measurements → derived constants
    │       ├── motors.rs               # Intake, flywheels, loader, shot detection
    │       ├── hardware.rs             # Hardware reports, intake jam and tilt guards
    │       ├── autonomy.rs             # Phase clock, shooter and world models
    │       ├── opmodes/
    │       │   ├── teleop.rs           # Main TeleOp and self-play behavior
    │       │   ├── autonomous.rs       # Main autonomous behavior
    │       │   ├── reenter_starting_area.rs
    │       │   ├── drive_direction_tests.rs
    │       │   └── test_opmodes.rs     # Vision, calibration and other diagnostics
    │       ├── roadrunner/             # Localization, kinematics and trajectory motion
    │       ├── vision/                 # Camera geometry, AprilTags, tracking and fusion
    │       └── ...                     # Pure Rust models, filters, telemetry and support
    └── src/
        ├── main/java/org/firstinspires/ftc/teamcode/
        │   ├── changelog.md
        │   └── nativeapi/
        │       ├── opsmodes/           # Thin @TeleOp/@Autonomous Java registrations
        │       ├── RustLinearOpMode.java # FTC lifecycle and native update loop
        │       ├── BioBuzzNative.java  # Java side of the JNI interface
        │       ├── NativeRobot.java    # FTC hardware/gamepad sampling and actuator writes
        │       ├── NativeVision.java   # Camera lifecycle and frame transport
        │       ├── NativeBatch.java    # Java side of native record encoding
        │       └── NativeAprilTags.java / NativeNeural.java
        └── test/                       # Java adapter JVM tests
```

Rust unit tests live beside their modules under `#[cfg(test)]`. The previous
Kotlin implementation had the OpModes, mechanisms, configuration and Road
Runner code together under `TeamCode/src/main/java`; on this branch, robot
behavior is Rust and Java is limited to FTC/Android integration.

One control-loop pass is:

```
Java OpMode shell → NativeRobot + NativeVision input → BioBuzzNative (JNI)
→ android.rs / engine.rs → runtime.rs → Rust OpMode and subsystems
→ native output batch → NativeRobot actuator writes + Driver Station telemetry
```

## 13.2 Design principles

| Principle | How it shows up |
|-----------|-----------------|
| **Shared configuration** | Measurements in `drivetrain_spec.rs`; manual mixing and Rust-side polarity in `driveconfig.rs`; physical motor direction in `NativeRobot.java`; shared tunables in `globals.rs` |
| **Pure logic separated** | Rust models, OpModes, Road Runner and vision code have no Android imports → host-unit-testable |
| **Thin platform boundary** | Java handles FTC discovery/lifecycle and Android hardware/camera APIs; robot behavior stays in Rust |
| **Explicit engine ownership** | Each running OpMode gets its own native engine handle and destroys it on exit |
| **Fail-safe hardware output** | Stop requests, native-update failures and malformed output zero the actuators; individual device errors are reported through telemetry |
| **Never ship a zero gain** | RR feedforward and gains are derived, not zero |
| **One manual mix matrix** | Manual TeleOp calls `driveconfig::mix()` directly; Road Runner still owns localization and autonomous trajectory motion |

## 13.3 Adding a new OpMode

Add its behavior in `TeamCode/rust/src/opmodes/`, export the module from
`opmodes/mod.rs`, and add its mode and constructor to `create_op_mode()` in
`runtime.rs`. A production-mode factory arm looks like:

```rust
"My OpMode" => Mode::MyOpMode(MyOpMode::new()),
```

Then add a thin Java registration in `nativeapi/opsmodes/MyOpMode.java`:

```java
package org.firstinspires.ftc.teamcode.nativeapi.opsmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.nativeapi.RustLinearOpMode;

@TeleOp(name = "My OpMode", group = "Test")
public class MyOpMode extends RustLinearOpMode {
    public MyOpMode() {
        super("My OpMode");
    }
}
```

The annotation name, `super(...)` name and Rust factory name must match exactly.
If the OpMode uses cameras, also add its name to `usesVision()` in
`RustLinearOpMode.java`. The shared Java loop handles initialization, start/stop,
native updates, telemetry and final motor shutdown; do not duplicate that loop.

## 13.4 Adding a new hardware device

1. Add its config name and tunables to `TeamCode/rust/src/globals.rs`:
   ```rust
   pub const MY_NEW_MOTOR: &str = "my_motor";
   ```
2. In `NativeRobot.java`, locate and configure the device, sample its sensors
   into `batch()`, decode its native command, write it in `applyOutput()`, and
   include it in `zeroOutputs()`.
3. Extend `HardwareProbeReport` in `hardware.rs` and its batch decoding in
   `runtime.rs` if runtime or pre-flight needs its availability.
4. Put mechanism behavior in `motors.rs` or a focused Rust module. Keep Android
   classes out of Rust and pass data through the native batch instead.
5. Add the device to the Robot Configuration on the robot. Use `tryGet` and
   preserve missing-hardware degradation rather than constructing blindly.

## 13.5 Writing tests

Run the complete host-side suite and APK build on macOS/Linux:

```bash
bash scripts/check_all.sh
```

Or run individual test groups:

```bash
./gradlew :TeamCode:cargoTest
./gradlew :TeamCode:testDebugUnitTest
cargo test --manifest-path TeamCode/rust/Cargo.toml driveconfig
```

Most robot tests are pure Rust and run on the development computer without a
Control Hub. Java adapter JVM tests live under `TeamCode/src/test/`.

The tests in `driveconfig.rs` are the ones to read first for drivetrain work:
they assert the hardware-tested Macaroni mixing matrix and this robot's configured polarity. The
TeleOp tests in `runtime.rs` also check conversion into the Java adapter's
FL/BL/BR/FR motor order.

## 13.6 Making a change safely

1. Note what you are changing and why.
2. Change ONE thing.
3. `./gradlew :TeamCode:assembleDebug :TeamCode:testDebugUnitTest :TeamCode:cargoTest`
4. `bash scripts/deploy_to_hub.sh`
5. Run **PRE-FLIGHT CHECK**.
6. Run **Wheel Direction Test** if you touched `driveconfig.rs` or drive motor setup.
7. Write a summary in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/changelog.md`.

---

# Chapter 14: Appendix — All Constants

## 14.1 Hardware names (`globals.kt`)

```kotlin
DrivetrainFrontLeft   = "frontleft"
DrivetrainFrontRight  = "frontright"
DrivetrainBackLeft    = "backleft"
DrivetrainBackRight   = "backright"
FlywheelLeftMotor     = "flywheelleft"
FlywheelRightMotor    = "flywheelright"
IntakeMotor           = "intake"
LoaderServoName       = "loader"
RR_IMU_NAME           = "imu"
UP_CAM_NAME           = "Webcam High"
GROUND_CAM_NAME       = "Webcam Ground"
DEAD_WHEEL_PAR0_NAME  = "backleftodo"
DEAD_WHEEL_PAR1_NAME  = "backrightodo"
DEAD_WHEEL_PERP_NAME  = "frontodo"
```

## 14.2 Drive polarity (`driveconfig.kt`)

```kotlin
FL_REVERSED = false
FR_REVERSED = true
BL_REVERSED = false
BR_REVERSED = true
```

Flywheel polarity (`globals.kt`):

```kotlin
FLYWHEEL_LEFT_REVERSED  = false
FLYWHEEL_RIGHT_REVERSED = true
```

## 14.3 Physical measurements (`drivetrainspec.kt`)

```kotlin
DRIVE_WHEEL_DIAMETER_CM = 10.4
DRIVE_MOTOR_CPR         = 28.0
DRIVE_GEAR_RATIO        = 19.2
DRIVE_MOTOR_MAX_RPM     = 312.0
TRACK_WIDTH_CM          = 42.0
WHEELBASE_CM            = 32.0
MECANUM_LATERAL_SLIP    = 1.0

DEAD_WHEEL_DIAMETER_CM     = 3.8
DEAD_WHEEL_TICKS_PER_REV   = 4096.0
PAR0_X_CM = -16.0; PAR0_Y_CM =  8.5; PAR0_REVERSED = false
PAR1_X_CM = -16.0; PAR1_Y_CM = -8.5; PAR1_REVERSED = false
PERP_X_CM =  -1.0; PERP_Y_CM = 21.0; PERP_REVERSED = false
```

## 14.4 Motor specs and gains (`globals.kt`)

```kotlin
DRIVE_MOTOR_MAX_RPM      = 312.0     // from DrivetrainSpec
FLYWHEEL_MOTOR_MAX_RPM   = 6000.0     // calibration/diagnostic ceiling
FLYWHEEL_OPERATING_MAX_RPM = 3000.0   // TeleOp, SelfPlay and autonomous cap
FLYWHEEL_MOTOR_ENCODER_CPR = 28.0
FLYWHEEL_PRIME_RPM       = 2000.0
FLYWHEEL_SPEED_TOLERANCE_RPM = 150.0
FLYWHEEL_FEED_TIME_MS    = 1200.0
FLYWHEEL_MIN_FIRING_RPM  = 1000.0
INTAKE_MOTOR_MAX_RPM     = 2500.0
INTAKE_MOTOR_ENCODER_CPR = 28.0
```

## 14.5 Road Runner defaults (`roadrunner/MecanumDrive.kt`)

```kotlin
logoFacingDirection = RIGHT
usbFacingDirection  = UP

inPerTick       = DrivetrainSpec.rrInPerTick        // derived
lateralInPerTick = DrivetrainSpec.rrLateralInPerTick  // derived
trackWidthTicks = DrivetrainSpec.rrTrackWidthTicks   // derived

kS = DrivetrainSpec.RR_KS   // 0.6 volts
kV = DrivetrainSpec.rrKV    // derived from free speed
kA = DrivetrainSpec.RR_KA   // 0.0

maxWheelVel    = 50.0
minProfileAccel = -30.0
maxProfileAccel = 50.0
maxAngVel      = Math.PI
maxAngAccel    = Math.PI

axialGain   = 2.0
lateralGain = 2.0
headingGain = 2.0
axialVelGain   = 0.5
lateralVelGain = 0.5
headingVelGain = 0.5
```

## 14.6 Shooter (`globals.kt`)

```kotlin
SHOOTER_CALIBRATION_RPM = doubleArrayOf(6000.0, 5000.0, 4000.0, 3000.0, 2000.0, 1000.0)
SHOOTER_CALIBRATION_DISTANCE_CM = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)  // fill in!
SHOOTER_FLYWHEEL_RADIUS_CM = 3.8
SHOOTER_TRANSFER_EFFICIENCY = 0.55
SHOT_DIP_THRESHOLD_RPM = 250.0
SHOT_DETECT_WINDOW_MS = 900.0
SHOT_RECOVERY_TIMEOUT_MS = 2500.0

LOADER_HOME_POSITION = 0.0
LOADER_STROKE_END_POSITION = 1.0
LOADER_STROKE_MS = 800.0
LOADER_RETRACT_MS = 600.0
```

## 14.7 Shooting window (`hivescoring.kt`)

```kotlin
SHOOT_MIN_RANGE_CM   = 60.0
SHOOT_MAX_RANGE_CM   = 140.0   // fallback until the curve is measured
SHOOT_MAX_BEARING_DEG = 10.0
RANGE_CENTER_CM = (SHOOT_MIN_RANGE_CM + SHOOT_MAX_RANGE_CM) / 2.0
RANGE_GAIN = 0.004
BEARING_GAIN = 0.02
ASSIST_MAX_POWER = 0.30
CAPTURE_APPROACH_CM = 18.0
CAPTURE_RANGE_GAIN = 0.02
CAPTURE_BEARING_GAIN = 0.02
ALIGN_TIMEOUT_MS = 8000.0
```

## 14.8 Autonomous timing (`globals.kt`)

```kotlin
AUTONOMY_PERIOD_SEC = 30.0
AUTONOMY_PARK_RESERVE_SEC = 3.0
AUTONOMY_FIRE_RESERVE_SEC = 6.0
MIN_CYCLE_REMAINING_SEC = 14.0
AUTONOMOUS_COLLECT_TIMEOUT_MS = 9000.0
FLOWER_PULL_TIMEOUT_MS = 6000.0
FLOWER_APPROACH_CM = 25.0
FLOWER_SETTLE_AFTER_PULL_MS = 600L
MAX_BALLS_HELD = 4
```

## 14.9 Collection, dodge, recovery (`globals.kt`)

```kotlin
CAPTURE_TURN_GAIN = 0.008
CAPTURE_TURN_MAX_POWER = 0.20
TARGET_SWITCH_CONFIRM_LOOPS = 3
AVOID_ROBOT_BEARING_DEG = 15.0
PICKUP_CURRENT_BUMP_A = 1.5
PICKUP_BUMP_MIN_MS = 60.0
PICKUP_BUMP_MAX_MS = 450.0
PICKUP_CONFIRM_CM = 25.0
PICKUP_SETTLE_MS = 400.0
SEARCH_SWEEP_TURN_POWER = 0.12
BLOCKED_GIVEUP_MS = 1500.0
INTAKE_JAM_CURRENT_A = 3.5
INTAKE_JAM_SUSTAIN_MS = 300.0
INTAKE_COUGH_MS = 450.0
INTAKE_MAX_COUGHS_PER_JAM = 3
TILT_GUARD_ENABLED = false  // automatic cutoff disabled; tilt telemetry remains
TILT_GUARD_DEG = 28.0       // threshold only if the cutoff is re-enabled
```

## 14.10 World model (`globals.kt`)

```kotlin
WM_TRACK_MATCH_CM = 40.0
WM_VISIBLE_FRESH_SEC = 0.3
DEAD_RECKON_MAX_AGE_SEC = 3.0
CHASE_MIN_CONTOUR_AREA_PX = 350.0
CHASE_MAX_SIGMA_CM = 35.0
WM_MEASUREMENT_SIGMA_CM = 5.0
WM_CLIPPED_MEASUREMENT_SIGMA_CM = 20.0
BALL_ROLLING_DECELERATION_CM_PER_SEC2 = 55.0  // MEASURE
WM_OPPONENT_CONTACT_RADIUS_CM = 45.0
WM_CONTEST_LOOKAHEAD_SEC = 1.2
TERMINAL_HANDOFF_CM = 55.0
TERMINAL_BLIND_TIMEOUT_MS = 1400.0
TERMINAL_MAX_SIGMA_CM = 22.0
TERMINAL_BLIND_MAX_POWER = 0.18
WM_CONFIDENCE_TAU_SEC = 10.0
WM_BALL_MAX_AGE_SEC = 45.0
WM_ROBOT_MAX_AGE_SEC = 6.0
LAST_SLOT_PREFER_HIGHEST_VALUE = true
```

## 14.11 Teleop (`globals.kt`)

```kotlin
TELEOP_FIELD_CENTRIC_DEFAULT = false
TELEOP_POSE_HOLD_DEFAULT = true
TELEOP_INPUT_DEADZONE = 0.08
TELEOP_HOLD_POSITION_KP = 0.06
TELEOP_HOLD_HEADING_KP = 0.02
TELEOP_HOLD_MAX_POWER = 0.25
```

## 14.12 Vision (`vision/VisionConfig.kt`)

```kotlin
C270_DIAGONAL_FOV_DEGREES = 55.0  // official Logitech specification
C270_FOCAL_LENGTH_PIXELS = 768.39 // nominal at 640x480; derived by CameraOptics
C270_HORIZONTAL_FOV_DEGREES = 45.22 // nominal 4:3 value; derived by CameraOptics
CAMERA_WIDTH_PIXELS = 800
CAMERA_HEIGHT_PIXELS = 448
GROUND_CAM_WIDTH = 640
GROUND_CAM_HEIGHT = 480
GROUND_CAM_TILT_FROM_VERTICAL_DEG = 25.0  // MEASURE
POLLEN_PHYSICAL_WIDTH_MM = 71.12
NECTAR_PHYSICAL_WIDTH_MM = 91.44
APRILTAG_PHYSICAL_WIDTH_MM = 82.55
FLOWER_PHYSICAL_WIDTH_MM = 101.5
ROBOT_PHYSICAL_WIDTH_MM = 450.0
```

`VisionTuning` — see the table in Chapter 9.6.

## 14.13 Quick reference card

| Task | OpMode | File to edit |
|------|--------|--------------|
| Verify motor directions | Wheel Direction Test | `driveconfig.kt` |
| Verify odometry | Drive Direction Check | `driveconfig.kt` |
| Verify flywheel direction | Flywheel Direction Test | `globals.kt` |
| Prove the robot is ready | **PRE-FLIGHT CHECK** | — |
| Tune HSV ranges | `tools/hsv_calibrator.py` | `globals.kt` |
| Calibrate camera focal length + floor projection | Camera Calibration (C270) | `vision/VisionConfig.kt`, `globals.kt` |
| Measure rolling deceleration automatically | Camera Calibration (C270), B to start/stop | `globals.kt` |
| Calibrate the shooter | Flywheel Calibration | `globals.kt` |
| Tune RR drive | (FTC Dashboard) | `roadrunner/MecanumDrive.kt` |
| Simplest autonomous check | Simple 50cm Out-Back | — |
| Run the match | BioBuzz TeleOp / BioBuzz Autonomous | — |
| Flash the robot | — | `scripts/deploy_to_hub.sh` |

---

# Chapter 15: Glossary

| Term | Meaning |
|------|---------|
| **ADB** | The Android Debug Bridge — the command-line tool that talks to the Control Hub over USB |
| **APK** | The Android app package the robot runs. Built by Gradle, installed with adb |
| **Control Hub / Driver Hub** | The REV hub that runs the robot's code |
| **Dead wheels** | Unpowered wheels that only have encoders; they measure travel without slip |
| **Encoder** | A sensor that counts motor rotation |
| **Feedforward** | An open-loop estimate of the motor power needed for a given speed |
| **FL / FR / BL / BR** | Front-left, front-right, back-left, back-right wheels |
| **FPS** | Frames per second |
| **FSM** | Finite state machine |
| **gRPC / @Config** | The FTC Dashboard mechanism for live-tunable settings |
| **HSV** | Hue/saturation/value — the color space the ball detector uses |
| **IMU** | Inertial Measurement Unit — the hub's internal compass/gyro |
| **kV / kS** | Road Runner's velocity and static-friction feedforward, in volts |
| **Localizer** | The class that turns encoder readings into a robot position |
| **Mecanum** | The wheel arrangement that lets the robot strafe |
| **Odometry** | Estimating the robot's position from wheel encoders |
| **OpMode** | A robot program the Driver Station can start |
| **Pinpoint / pose** | Where the robot thinks it is on the field |
| **Road Runner (RR)** | The trajectory-following and localization library |
| **RPM** | Revolutions per minute |
| **TeleOp** | Driver-controlled mode |
| **Autonomous** | Robot-controlled mode |
| **WARN / FAIL** | Pre-flight check verdicts: missing-but-survivable / broken |
| **X configuration** | The mecanum wheel layout where the wheels sit in an X |

---

*BioBuzz 2026–27 season. This manual covers the `main` branch.*
