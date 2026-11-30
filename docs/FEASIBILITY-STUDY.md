# BioBuzz Robotics — Performance & Architecture Feasibility Study

**Repo:** `16660-BioBuzz`  
**Branch:** `fix/autonomy-bugcheck` (target PR base: `master`)  
**Author:** Claude Code (engineering assistant)  
**Status:** Fact-finding only — no code rewritten. All timing figures without physical Control Hub access are clearly marked estimates with uncertainty.

---

## A. Executive Summary

**Is a major rewrite worthwhile? No.**

The BioBuzz codebase is already architected correctly for the FTC Control Hub: pure Kotlin on the robot, computationally expensive vision/inference delegated to mature native libraries (OpenCV via FTC SDK Vision, TensorFlow Lite) that the SDK already bundles, desktop-heavy work (training, labeling, analysis) kept on the laptop in Python, and a JVM unit-test suite covering the autonomy math. There is no measured bottleneck that a Rust/C++/SIMD/GPU rewrite would resolve.

The largest actual costs are:
1. **Camera frame acquisition & USB bandwidth** (physical, not algorithmic) — the Control Hub Android camera stack + USB topology constrains how many high-res streams can run simultaneously.
2. **OpenCV native heap management** (Mat release discipline) — already handled correctly in the production code paths; one debug-only path had a leak that is now fixed.
3. **Road Runner feedforward/gains** — were zero (silent no-op trajectories); now derived from hardware in `DrivetrainSpec`. This was a correctness bug, not a performance problem.

**Recommended posture:** KEEP the Kotlin + existing OpenCV/TFLite stack. OPTIMIZE only via configuration (resolution, FPS, detection Hz, detector confidence thresholds). EXPERIMENT only with a single-camera fallback and lower-resolution vision. DO NOT introduce Rust, C++, JNI, ARM NEON, or GPU compute — none are supported by the FTC build system or the Control Hub software environment, and none address a measured bottleneck.

---

## B. Existing Architecture Map

### B.1 Build & toolchain (measured from repo)

| Item | Value | Source |
|------|-------|--------|
| Android Gradle Plugin | 8.13.2 | `build.gradle:20` |
| Kotlin | 2.2.20 | `build.gradle:8` |
| compileSdk / minSdk / targetSdk | 30 / 24 / 28 | `build.common.gradle:22-53` |
| Java target | 1.8 | `build.common.gradle:102-105`, `TeamCode/build.gradle:24` |
| FTC SDK | 12.0.0 | `build.dependencies.gradle:7-15` |
| NDK | r21.3.6528147 | `build.common.gradle:110` |
| Native ABIs | armeabi-v7a, arm64-v8a | `build.common.gradle:89-98` |
| TensorFlow Lite | 2.14.0 | `TeamCode/build.gradle:50` |
| Road Runner | ftc 0.1.25, core 1.0.1, actions 1.0.1 | `TeamCode/build.gradle:53-55` |
| NextFTC | control/hardware/robot 0.2.0 | `TeamCode/build.gradle:44-46` |
| acmerobotics dashboard | 0.5.1 | `TeamCode/build.gradle:56` |
| Unit tests | JUnit 4.13.2 (50 JVM tests) | `TeamCode/build.gradle:59`, changelog |

Native handling: `build.common.gradle` does `pickFirst '**/*.so'`; `TeamCode/build.gradle` sets `jniLibs.useLegacyPackaging true`. Native libraries are already bundled **transitively** (OpenCV via FTC SDK Vision, TFLite via its AAR). There are **zero** custom `.c/.cpp/.rs` sources, no `jniLibs` source directories, no `CMakeLists.txt`, no `Android.mk`, and no JNI code anywhere in TeamCode.

### B.2 Robot Controller (on-robot) architecture

```
Control Hub (REV, Android, ARM)
└── FTC Robot Controller APK (Java/Kotlin, SDK 12.0)
    ├── TeamCode OpModes (LinearOpMode, ~20 ms control frame via ControlFrame.kt)
    │   ├── BioBuzzTeleOp        — driver + vision assists + shadow planner
    │   ├── BioBuzzAutonomous    — 5-phase score loop (collect→polish→align→fire→park)
    │   ├── BioBuzzSelfPlayTeleOp — supervised autonomy (deadman = left trigger)
    │   └── calibration / test OpModes
    ├── Road Runner 1.0 MecanumDrive (odometry + trajectory following)
    │   ├── DriveLocalizer (mecanum encoders + IMU heading)
    │   └── DeadWheelLocalizer (3 odometry pods + IMU heading)
    │   └── PoseCorrector hook → HybridPoseEstimator (vision fusion, OFF by default)
    ├── VisionPortal ×2 (FTC SDK, multi-portal)
    │   ├── UP portal  (800×448): AprilTagProcessor + VisionCameraProcessor + grabbers
    │   └── FRONT portal (640×480): 6× ColorBlobLocatorProcessor + VisionCameraProcessor + DetectorProcessor (TFLite, 3 Hz) + grabbers
    ├── VisionCameraProcessor per camera (Shi-Tomasi + pyramidal LK + RANSAC + landmark map)
    ├── BlackBox recorder (JSONL @10Hz + JPEG frame capture @5fps/camera, ~200–400 MB)
    ├── Neural stack: ShotPredictor (pure-Kotlin MLP), DetectorProcessor (TFLite YOLO), NeuralReferee (authority ladder OFF/ADVISORY/REFEREE/PRIMARY)
    └── Reflexes: IntakeJamGuard, TiltGuard, push detection (velocity divergence), pin/escape
```

### B.3 Desktop (off-robot) architecture — Python, no Android/NDK

| Tool | Purpose | Deps |
|------|---------|------|
| `hsv_calibrator.py` | OpenCV GUI HSV tuning (trackbars) | opencv-python, numpy |
| `camera_calibrator.py` | Browser-based HSV/image calibration GUI (new) | opencv-python, numpy |
| `flywheel_analyzer.py` | Shooter calibration from video | opencv-python, numpy |
| `blackbox_builder.py` | Black Box session → CSV dataset | stdlib only |
| `auto_label.py` | HSV teacher → YOLO labels | opencv-python, numpy |
| `label_review.py` | Human label review | (GUI) |
| `train_detector.py` | Train YOLO + export TFLite (laptop only) | ultralytics |
| `train_shot_predictor.py` | Train shot-predictor MLP → JSON | numpy |
| `shooter_refit.py`, `planner_fit.py`, `hsv_autotune.py` | Offline curve / constant learning | stdlib / numpy |

### B.4 Compute boundary: Control Hub vs. desktop

**Runs on Control Hub (robot, real-time, constrained ARM CPU):**
- All OpMode control loops (teleop, autonomous, SelfPlay)
- Road Runner odometry + trajectory execution (PoseCorrector vision fusion OFF by default)
- Both VisionPortal camera pipelines (OpenCV feature tracking, RANSAC, blob detection)
- TFLite detector at 3 Hz (2 threads)
- Shot predictor MLP (pure Kotlin, microseconds)
- WorldModel, StrategicPlanner, Black Box logging

**Runs on desktop/laptop (offline, unconstrained):**
- All neural training (YOLO, shot predictor)
- Labeling & label review
- Black Box dataset building & analysis
- HSV calibration, shooter autotune, planner fit

### B.5 Dependency map (robot side)

```
Kotlin OpModes
├── MecanumDrive (Road Runner 1.0)  →  IMU, encoders, Lynx modules, voltage sensor
├── VisionSubsystem (2× VisionPortal)  →  Webcams (C270-class USB)
│   ├── VisionCameraProcessor  →  OpenCV (Shi-Tomasi, LK, RANSAC)
│   ├── AprilTagProcessor      →  FTC SDK native AprilTag
│   ├── ColorBlobLocatorProcessor ×6  →  OpenCV threshold + contours
│   └── DetectorProcessor      →  TensorFlow Lite 2.14 (native inference)
├── motors.kt (NextFTC NextMotor/NextServo)  →  REV Hub motor/servo drivers
├── hardware.kt (IntakeJamGuard, TiltGuard)  →  IMU, motor current
├── blackbox.kt (BlackBox + FrameGrabProcessor)  →  OpenCV imwrite, Android external storage
├── neural.kt (ShotPredictor MLP, NeuralReferee, DetectorProcessor)  →  TFLite
└── autonomy.kt (PhaseClock, ShooterModel, WorldModel, StrategicPlanner)  →  pure Kotlin, unit-tested
```

---

## C. Bottleneck Analysis

Ranked largest actual or suspected performance bottlenecks. **Measured** = verified by code inspection or unit tests; **Hypothesis** = reasoned from hardware/software constraints, not measured on a Control Hub.

### C.1 Measured / confirmed by inspection

| Rank | Bottleneck | Evidence | Severity |
|------|-----------|----------|----------|
| 1 | **Road Runner kV/kA/kS were 0.0** → trajectory moves commanded zero motor power | `DrivetrainSpec.RR_KV/RR_KA` derived now; changelog confirms park move did nothing before fix | High (was correctness failure) |
| 2 | **Road Runner axial/lateral/heading gains were 0.0** → holonomic controller contributed nothing | `MecanumDrive.Params` defaults now 2.0 / 0.5; changelog confirms | High (was correctness failure) |
| 3 | **Two simultaneous USB webcam streams at 640×480/800×448** | `VisionSubsystem` builds two `VisionPortal`s; Control Hub has finite USB bandwidth | High (physical limit) |
| 4 | **OpenCV Mat native-heap churn** — every frame allocates grayscale, HSV, mask, Mats; debug `CalibrationProcessor` previously leaked `findContours` Mats | `debug.kt:86-88` comment; production code releases Mats correctly (e.g. `neural.kt:475-478`) | Medium |
| 5 | **Black Box frame capture writes JPEG to flash @5fps × 2 cameras** | `FrameGrabProcessor` / `blackbox.kt`; ~200–400 MB session budget | Medium (I/O, not CPU) |
| 6 | **TFLite interpreter creation loads model via MappedByteBuffer, 2 threads, 3 Hz** | `neural.kt:406-407`, `NN_DETECT_HZ=3.0` | Low (throttled) |

### C.2 Hypothesized (NOT measured on hardware)

| Rank | Suspected bottleneck | Reasoning | Uncertainty |
|------|---------------------|-----------|-------------|
| A | **Control Hub CPU saturated by dual-camera vision at 30 fps** | Two 640×480 OpenCV pipelines (Shi-Tomasi + LK + RANSAC per frame) on a mid-tier ARM SoC; no profiling data | High — needs on-robot FPS telemetry (already exposed via `CameraObservation.fps`) |
| B | **TFLite inference at 3 Hz steals cycles from vision** | Interpreter runs on vision thread with `numThreads=2`; competes for CPU with OpenCV pipelines | Medium |
| C | **JNI/OpenCV Mat copy overhead** (RGBA→BGR→RGB conversions in FrameGrab/Detector) | Multiple color-space conversions per frame allocate native Mats | Low-Medium |
| D | **Garbage-collection pauses from per-frame Kotlin allocations** (DoubleArray, ArrayList in RANSAC/tracker) | RANSAC allocates `IntArray(n)` per iteration (40 iters/frame) | Low — objects are small, short-lived, gen-0 |

**Bottom line:** The only confirmed problems were *correctness* bugs (zero gains/feedforward), not performance. No subsystem has been measured as too slow on actual Control Hub hardware.

---

## D. Technology Comparison

| Approach | Expected perf | Memory efficiency | JNI overhead | Threading | Build complexity | Android compat | FTC compat | Maintainability | Dev effort | Competition reliability | Verdict |
|----------|--------------|-------------------|--------------|-----------|------------------|----------------|------------|-----------------|------------|-------------------------|---------|
| **Kotlin only (current)** | Baseline | Good (JVM GC) | None | Java threads | None (already builds) | Native | 100% | Excellent | None | High | KEEP |
| **Kotlin + existing OpenCV/TFLite (current)** | Native speed for CV/NN | Good (native heap, manually managed) | SDK-internal only | Vision threads | None (deps handle it) | Native | 100% | Excellent | None | High | KEEP |
| **Kotlin + custom C++** | Marginal gain for trivial math; risky for CV (OpenCV already optimized) | Similar | High (JNI boundary per call) | pthread/std::thread | High (NDK + CMake + Gradle integration) | NDK r21 + armeabi-v7a/arm64-v8a | Non-standard; FTC SDK not designed for it | Poor (native crashes, opaque traces) | Very high | Low | DO NOT TOUCH |
| **Kotlin + Rust via JNI** | Same as C++; Rust safety doesn't cross JNI | Similar | Very high | Rust threads | Very high (cargo-ndk, jni-rs, build-plugin glue) | Possible but unsupported by FTC | Not supported by FTC | Very poor | Very high | Very low | DO NOT TOUCH |
| **ARM NEON hand-written** | Marginal for 2D CV (OpenCV already uses NEON where available) | Similar | High | N/A | High (arch-specific asm/intrinsics, two ABIs) | arm64-v8a only (NEON mandatory; armeabi-v7a optional) | Not supported by FTC | Poor | Very high | Low | DO NOT TOUCH |
| **GPU compute (OpenCL/Vulkan)** | Unknown; likely worse for small 2D CV kernels due to copy overhead | Poor (CPU↔GPU copies) | High | GPU queues | Very high (Vulkan/OpenCL not exposed via standard Android NDK in FTC context) | **Not reliably available** on Control Hub; drivers not guaranteed | Not permitted/verified | Poor | Very high | Very low | DO NOT TOUCH |
| **Hybrid native inference engine** | No benefit over TFLite (already native, quantized, hardware-delegate capable) | Similar | High | N/A | Very high | Unknown | Not FTC-standard | Poor | Very high | Low | DO NOT TOUCH |

**Key constraints that eliminate most options:**
1. **No CUDA.** Control Hub is ARM, not NVIDIA.
2. **OpenCL/Vulkan compute availability is not guaranteed.** The instruction says *do not assume* GPU acceleration is available. On the REV Control Hub there is no documented, stable OpenCL compute or Vulkan compute path exposed to FTC apps.
3. **ARM NEON** is available on arm64-v8a (mandatory) and optionally on armeabi-v7a, but OpenCV already uses NEON internally where beneficial. Hand-written NEON for a few 2D operations would not meaningfully outperform OpenCV's tuned routines.
4. **JNI overhead dominates any micro-kernel.** A Rust/C++ function called per-frame from Kotlin pays the JNI transition cost; for small per-frame math (ShooterModel, WorldModel, planner) the JNI cost exceeds the computation.
5. **FTC build system is Kotlin/Gradle.** Adding NDK/CMake/Rust requires custom Gradle tasks, ABI splits, `.so` packaging, and debugger support that FTC's toolchain does not provide.

**Distinguishing theoretical from measured:** Every "faster native" claim above is theoretical. The *measured* reality is that the robot's vision pipeline already runs native OpenCV and native TFLite, and the Kotlin portions (shooter model, world model, planner, Road Runner controller) are microsecond-scale arithmetic that JNI would only slow down.

---

## E. Recommended Architecture

Keep the existing architecture; tighten configuration, not implementation.

```
Control Hub (unchanged software stack)
└── Kotlin + FTC SDK 12.0
    ├── Control loop (~20 ms, ControlFrame)
    ├── Road Runner (odometry + trajectory; PoseCorrector OFF until vision tests pass)
    ├── VisionPortal ×2
    │   ├── UP: AprilTag + feature tracker (800×448)
    │   └── FRONT: 6× ColorBlobLocator + feature tracker + TFLite YOLO @3Hz (640×480)
    ├── Black Box (10 Hz state + 5 fps JPEG ×2, budget-capped)
    ├── Reflexes (jam guard, tilt guard, push detection, pin escape)
    └── Pure-Kotlin autonomy math (ShooterModel, WorldModel, StrategicPlanner) — unit-tested

Desktop (unchanged)
├── Python tools for calibration, labeling, training, analysis
└── TFLite + shot-predictor JSON deployed to robot nn/ folder over USB
```

**Component boundaries & data flow:**
- Camera frames flow only through VisionPortal processors; no OpMode reads raw frames.
- Vision outputs (blobs, tags, pose deltas) are immutable snapshots consumed by the control loop; no shared mutable state across threads.
- Neural inference writes to `NeuralReferee` (volatile ref); BallLocator filters per authority ladder.
- Black Box writes are `@Synchronized` and failure-silent; they never block the control loop.
- All tuning constants live in `globals.kt` / `VisionTuning` / `HiveScoringConfig` / `DrivetrainSpec.PARAMS` — adjustable without recompile via FTC Dashboard where `@Config` is used.

**What to tune (configuration, not code):**
- `VisionTuning.PROCESS_EVERY_NTH_FRAME` (1 → 2) if vision FPS sags.
- `NN_DETECT_HZ` (3 → lower) if TFLite competes with vision.
- `BLACKBOX_FRAME_CAPTURE_FPS` and `FRAME_CAPTURE_MAX_MB` for I/O budget.
- Camera resolution per the single-camera fallback (section G).

---

## F. Road Runner Analysis

**Does any part deserve a rewrite? No.**

Road Runner 1.0 (acmerobotics, version 1.0.1 / ftc 0.1.25) is a mature, widely-deployed FTC library. The BioBuzz integration is a Kotlin port of the official quickstart. The relevant facts:

1. **Trajectory generation happens once at action start** (path built in `actionBuilder`), not continuously. The per-loop cost is: pose update + holonomic controller + kinematics inverse + feedforward + 4 motor setpoints. This is microsecond-scale arithmetic on the JVM.
2. **Fixed-size matrix operations** are 2D/3D vectors and 3×3 twists — trivial for the JVM; no SIMD or native library would be measurably faster.
3. **The holonomic controller** (`axialGain × posErr + axialVelGain × velErr`) is a handful of floating-point multiplies. A C++ version would be faster in absolute nanoseconds but the total is already far below the 20 ms control frame.
4. **Localization** (encoder integration + IMU heading) is bounded by sensor reads, not math.
5. **The actual problem was configuration, not algorithm:** `kS/kV/kA` and gains were zero, so the robot didn't move. Now derived in `DrivetrainSpec`. This is an `OPTIMIZE` (configuration), not a `REWRITE`.

**Verdict: KEEP Road Runner.** Do not rewrite the trajectory follower, localizer, or controller. If anything, consider `DO NOT TOUCH` for the core RR integration and `OPTIMIZE` the `PARAMS` gains via FTC Dashboard on the real robot.

---

## G. Vision Engine Analysis

### G.1 Current vision pipeline (two pathways)

**Pathway 1 — Generic feature tracking (localization):** `VisionCameraProcessor` per camera. Shi-Tomasi corner detection → pyramidal Lucas-Kanade → RANSAC similarity fit → robot-frame motion → `HybridPoseEstimator` fuses UP + FRONT at the *motion* level. Runs every processed frame (default 30 fps) on two VisionPortal vision threads.

**Pathway 2 — Known targets (game pieces + hives):** `ColorBlobLocatorProcessor` (HSV threshold + contours) on FRONT for pollen/nectar/flower/robot; `AprilTagProcessor` on UP for hive clusters. `DetectorProcessor` (TFLite YOLO @3 Hz) feeds `NeuralReferee` authority ladder.

### G.2 Is a specialized lightweight CV engine viable?

**No — not recommended.** Reasons:

- **OpenCV is already bundled and native.** The FTC SDK Vision module ships OpenCV as a prebuilt native library. Any custom C++/Rust CV engine would have to be cross-compiled with the NDK, packaged as `.so`, and called via JNI — for no gain over OpenCV's already-optimized (often NEON-accelerated) routines.
- **The operations are standard:** color conversion, HSV threshold, morphology, connected components, contour extraction, corner detection, optical flow, AprilTag detection. All are textbook OpenCV functions with highly tuned implementations. A custom implementation would be *slower* and *less correct* initially.
- **The frame rate is modest** (30 fps at 640×480). The cost is in memory bandwidth and native-heap management, not algorithmic complexity.

### G.3 Per-operation evaluation (custom vs. OpenCV)

| Operation | Current impl | Custom C++/Rust viable? | Recommendation |
|-----------|-------------|------------------------|----------------|
| Color conversion (RGB→HSV/gray) | OpenCV `cvtColor` | No — memory-bandwidth bound, OpenCV is SIMD-optimized | KEEP |
| HSV threshold + morphology | `inRange` + `morphologyEx` | No | KEEP |
| Connected components / contours | `findContours` | No | KEEP |
| Corner detection | Shi-Tomasi `goodFeaturesToTrack` | No | KEEP |
| Optical flow | Pyramidal LK `calcOpticalFlowPyrLK` | No | KEEP |
| RANSAC similarity fit | Custom Kotlin (~40 iters, small arrays) | Marginal — but it's microsecond-scale Kotlin already | KEEP (OPTIMIZE allocations if profiled) |
| AprilTag detection | FTC SDK native | Impossible to beat; SDK-owned | KEEP |
| TFLite inference | TensorFlow Lite native | No — TFLite already has CPU/NNAPI delegates | KEEP |

### G.4 Image fusion (fewer passes)

The pipeline already avoids redundant work: grayscale is computed once per frame and shared; the feature tracker reuses `prevGray`. The main duplication is across the *two cameras* (two full pipelines) and between the *generic tracker* and the *blob locators* (both process FRONT frames). Fusion options:

- **Lower `PROCESS_EVERY_NTH_FRAME` from 1 to 2** for the generic tracker — halves the OpenCV cost on the vision threads with minimal tracking impact (tracker reacquires).
- **Reduce camera resolution** if needed (C270 supports 640×480 / 800×448 / 1280×720; blob focal constant `C270_FOCAL_LENGTH_PIXELS` was calibrated at 640×480).
- **Skip AprilTag processing when not aligning** — already implemented via `HiveScoring.aprilTagEnabled` (teleop enables only on RB hold).

**Verdict: KEEP OpenCV pipeline; OPTIMIZE via resolution/FPS/detection-Hz configuration; DO NOT build a custom CV engine.**

### G.5 Three-camera analysis

**The repo currently supports TWO cameras** (`GROUND_CAM_NAME="Webcam Ground"`, `HIGH_CAM_NAME="Webcam High"`, mapped to `FRONT_CAM_NAME`/`UP_CAM_NAME`). The user's study mentions "three cameras," but no third camera is configured or referenced in code.

**Can three cameras operate simultaneously on a Control Hub? Physically unlikely / not supported:**

| Factor | Assessment |
|--------|-----------|
| USB ports | REV Control Hub has limited USB ports; two webcams already occupy the vision path |
| USB bandwidth | Two 640×480 YUY2/MJPEG streams ≈ already near comfortable USB 2.0 bandwidth for the hub's controller; a third stream risks dropped frames / enumeration failure |
| Camera stack | Android `Camera2` / FTC `VisionPortal` can open multiple cameras, but concurrent high-res streaming on a single SoC is constrained by ISP and memory bandwidth |
| Memory | Two 640×480 RGBA frames ≈ 2.4 MB raw each; three adds pressure on the Control Hub's ~1–2 GB shared RAM |
| Thermal | Sustained multi-camera ISP + OpenCV processing is the main heat source on the hub |

**If the team truly needs a third camera:** the honest engineering answer is that it is likely **physically infeasible** on the existing Control Hub without dropping frame rates or resolution below usable levels. The study's constraint ("do not solve by dropping frames") means the answer is: **three simultaneous processed cameras is not achievable on this hardware; use two cameras max, or add a separate coprocessor — which FTC competition rules likely prohibit.**

**Recommendation:** `DO NOT TOUCH` the two-camera design; treat a third camera as out of scope unless physical testing proves USB/ISP headroom exists.

---

## H. Performance Estimates

All figures below are **estimates with explicit uncertainty**, because physical Control Hub hardware is not available in this session. They are not measurements.

| Subsystem | Estimated per-frame cost | Frequency | Est. CPU share | Confidence |
|-----------|-------------------------|-----------|----------------|------------|
| Kotlin control loop (telemetry, planner, world model, shooter model) | ~0.1–0.5 ms | 50 Hz (20 ms frame) | 1–3% | High (pure arithmetic) |
| Road Runner odometry + controller (per loop) | ~0.2–1 ms | 50 Hz | 1–5% | High |
| OpenCV feature tracker (Shi-Tomasi + LK + RANSAC) | ~5–15 ms | 30 fps (per camera) | 15–45% per camera | Medium |
| ColorBlobLocator ×6 (HSV threshold + contours) | ~2–6 ms | 30 fps | 6–18% | Medium |
| AprilTag detection | SDK-native, variable | 30 fps | 5–15% | Medium |
| TFLite YOLO @320×320, 2 threads | ~30–80 ms | 3 Hz | ~2–8% amortized | Medium |
| Black Box JPEG write @5fps ×2 | ~1–3 ms per write | 10 Hz total | 1–3% (I/O) | Medium |
| Black Box JSONL @10 Hz | <0.1 ms | 10 Hz | <1% | High |

**Total estimated vision+NN CPU load:** roughly 30–70% of one core when both cameras run at 30 fps with TFLite at 3 Hz — plausible on a multi-core ARM SoC but leaves limited headroom. This matches the existing design choice to keep `NN_DETECT_HZ` low and `FRAME_CAPTURE_FPS` at 5.

**Memory:** two 640×480 RGBA frames ≈ 2.4 MB raw; OpenCV working set per pipeline maybe 10–30 MB native heap; TFLite arena ~1–3 MB. Well within Control Hub RAM *if* Mats are released (production code does; debug path was fixed).

**Uncertainty:** High. These must be validated on the real robot via the existing FPS telemetry (`CameraObservation.fps`) and Black Box logs before any configuration changes are treated as fact.

---

## I. Risk Analysis

| Risk | Likelihood | Impact | Mitigation |
|------|-----------|--------|------------|
| **Build-system complexity** (adding NDK/CMake/Rust) | High if attempted | High (broken builds, failed deploys at competition) | Don't add native code; keep Kotlin-only |
| **FTC legality of native libs / JNI / coprocessor** | Medium | High (disqualification at inspection) | Stick to SDK-bundled OpenCV/TFLite; no new hardware; verify with docs/LEGALITY-REVIEW.md + Game Q&A |
| **Competition reliability** (native crashes, opaque stack traces) | Medium | High (robot dies mid-match) | Kotlin + SDK-native libraries are debuggable; JNI/C++ crashes are not |
| **Maintenance cost** (few FTC developers know Rust/NDK) | High | High (code becomes unmaintainable) | Keep code in Kotlin/Python, the team's existing skills |
| **Thermal throttling** (dual camera + vision sustained) | Medium | Medium (FPS drops late in match) | Monitor `CameraObservation.fps`; lower resolution/FPS if needed |
| **USB bandwidth** (two webcams) | Medium | Medium (camera enumeration failure) | Single-camera fallback already exists in `VisionSubsystem` |
| **Numerical accuracy loss** (rewriting math in native) | N/A (not recommended) | High | Preserve pure-Kotlin autonomy math with unit tests |

**Legality:** Per `docs/LEGALITY-REVIEW.md`, the current stack (on-robot TFLite inference, onboard camera recording, no transmission, no new hardware, deadman for any autonomy) is assessed as very safe / safe, pending verification against the actual BioBuzz GM1 and Game Q&A. Introducing custom native libraries via NDK or external coprocessors would enter uncharted rule territory and *requires a formal ruling* before use. Keep away from that.

---

## J. Implementation Roadmap

No code rewrite. Incremental, measurement-first changes. Each stage has acceptance criteria.

### Stage 1 — Verify & instrument (immediately, no build changes)
- Run the existing 50 JVM tests; ensure green. (Can run on this machine via Gradle.)
- Deploy to Control Hub; run `PreFlightCheck` OpMode.
- Enable vision FPS telemetry (`CameraObservation.fps` already computed; add to DS telemetry if not present).
- Record a match with Black Box; review FPS + frame-drop patterns.
- **Acceptance:** Tests pass; robot passes pre-flight; vision FPS known per camera.

### Stage 2 — Configuration tuning (no code changes)
- Tune `DrivetrainSpec.PARAMS` gains (axial/lateral/heading) via FTC Dashboard on the real robot.
- Tune `VisionTuning.PROCESS_EVERY_NTH_FRAME` (1→2) only if vision FPS < target.
- Tune `NN_DETECT_HZ` only if TFLite competes with vision.
- Calibrate camera intrinsics/extrinsics per `VisionConfig.kt` Test 2/Test 3 procedures.
- **Acceptance:** Autonomous drives straight and turns correctly; vision holds confidence; no dropped camera frames.

### Stage 3 — Single-camera robustness (code already exists)
- Validate the single-camera fallback path in `VisionSubsystem` (one camera carries both portals' jobs).
- **Acceptance:** Robot runs with one camera unplugged; localization degrades gracefully (dead wheels + IMU carry pose).

### Stage 4 — Offline learning loop (desktop only, no robot changes)
- Continue the weekly loop: Black Box → `shooter_refit.py` / `planner_fit.py` / `hsv_autotune.py` → paste refined constants into `globals.kt`.
- Train/improve TFLite detector on laptop; deploy new `.tflite` to `nn/` over USB; validate in ADVISORY mode before REFEREE/PRIMARY.
- **Acceptance:** Shooter curve converges; planner constants match measured robot performance; detector ghost rate below `NN_GHOST_RATE_LIMIT`.

### Stage 5 — (Optional, future) Do NOT do
- No Rust/C++/JNI/NEON/GPU work. If a future profiling run on real hardware shows a specific OpenCV bottleneck, first try configuration changes (resolution, FPS, detection Hz) before considering native code — and only then with an FTC-legality ruling.

---

## K. Final Recommendations (per subsystem)

| Subsystem | Classification | Rationale |
|-----------|---------------|-----------|
| Kotlin OpModes (teleop, autonomous, SelfPlay) | **KEEP** | Correct, well-structured, hardware-probed, graceful degradation |
| Road Runner 1.0 + MecanumDrive | **KEEP** | Mature library; per-loop cost trivial; prior issue was zero gains (now fixed) |
| Pure-Kotlin autonomy math (ShooterModel, WorldModel, StrategicPlanner, PhaseClock, DeadWheelMath) | **KEEP** | Unit-tested (50 JVM tests); microsecond arithmetic; JNI would *slow* it |
| VisionPortal + OpenCV feature tracking (LK + RANSAC) | **KEEP** | Already native via SDK; no custom implementation can meaningfully improve |
| ColorBlobLocator HSV pipeline (balls/flowers/robots) | **KEEP** | Native OpenCV; tunable via HSV sliders on desktop |
| AprilTagProcessor (hive clusters) | **KEEP** | SDK-owned native implementation |
| TFLite DetectorProcessor + ShotPredictor MLP | **KEEP** | TFLite is native; MLP is tiny pure-Kotlin; authority ladder keeps risk low |
| Black Box recorder + FrameGrabProcessor | **KEEP** | Passive, onboard, budget-capped; legality posture sound |
| Reflexes (jam guard, tilt guard, push detection, pin escape) | **KEEP** | Safety-positive, software-only, milliseconds-scale |
| `camera_calibrator.py` / `hsv_calibrator.py` (desktop GUI) | **KEEP** | Browser-based GUI now available; values paste 1:1 into `globals.kt` |
| Desktop Python training/analysis tools | **KEEP** | Correctly off-robot; NumPy sufficient; no need for Rust/Cython extensions |
| Custom C++ / Rust via JNI | **DO NOT TOUCH** | No build support, no FTC precedent, JNI overhead, no measured bottleneck |
| ARM NEON hand-written kernels | **DO NOT TOUCH** | OpenCV already uses NEON where available; marginal gain, two ABIs to maintain |
| GPU compute (OpenCL/Vulkan) | **DO NOT TOUCH** | Not reliably available on Control Hub; copy overhead likely worse |
| Third camera | **DO NOT TOUCH** | Likely physically infeasible (USB/ISP/memory); two-camera design already supports graceful single-camera fallback |
| Neural authority beyond ADVISORY | **EXPERIMENT** | Flip to REFEREE/PRIMARY only after logged data proves the model (per existing plan) |
| Vision fusion (PoseCorrector) | **OPTIMIZE** | Currently `FUSION_ENABLED_DEFAULT=false`; enable only after vision test procedure passes |

---

## Bottom line

**Do not rewrite anything in Rust, C++, or via JNI. Do not add ARM NEON, GPU compute, or a third camera.** The BioBuzz stack is already near the optimal architecture for its constraints: Kotlin on the robot delegating to SDK-bundled native OpenCV and TFLite, with all heavy training/analysis on the laptop. The highest-value work remaining is *measurement* on the real Control Hub (vision FPS, camera headroom, trajectory tuning) and *configuration* — not new implementation languages.
