# BioBuzz Robotics — Second-Stage Computational Performance Redesign Investigation

**Repo:** `16660-BioBuzz`  
**Branch:** `fix/autonomy-bugcheck`  
**Objective:** Discover the maximum computational performance realistically achievable on the FTC Control Hub through algorithmic redesign, specialized software, hardware acceleration, and architectural changes.  
**Constraint:** No source code modified during this investigation.  
**Status:** Research and analysis only — findings are projections unless explicitly marked measured.

---

## 0. Methodology & Evidence Boundaries

This investigation is based on:

1. **Complete source-code inspection** of all Kotlin files in `TeamCode/src/main/java` and `TeamCode/src/test/java` (vision pipeline, Road Runner port, autonomy math, neural stack, Black Box, reflexes, OpModes).
2. **Build-system inspection** (`build.gradle`, `build.common.gradle`, `build.dependencies.gradle`, `gradle.properties`): AGP 8.13.2, Kotlin 2.2.20, FTC SDK 12.0.0, NDK r21, ABIs armeabi-v7a + arm64-v8a, Java 1.8, TFLite 2.14.0, Road Runner 1.0.1 / ftc 0.1.25, NextFTC 0.2.0.
3. **README hardware references:** Control Hub has **two USB-C ports** (either works for cameras), USB ports face UP, built-in IMU, cameras attach via USB, C270-class webcam (640×480 / 800×448 / 1280×720 modes), goBILDA 5203-2402-0019 312 RPM drive motors.
4. **No physical Control Hub is available in this session**, and web research (REV specs, ARM NEON docs, OpenCV Android docs, AprilTag docs) failed (404/403/DNS). Therefore **all hardware-specific numbers (CPU clock, RAM, USB controller topology, NEON availability per ABI, GPU compute drivers) are estimates with explicit uncertainty**, not measurements. They must be verified by device inspection before any architectural decision.

**Confidence levels used throughout:**
- `MEASURED` — verified by reading source code or build config.
- `ESTIMATE` — reasoned from known constraints, unverified on hardware.
- `PROJECTION` — theoretical, requires prototyping to validate.

---

## 1. Two Performance Objectives

### Objective A — Optimize the existing robot

Improve the current implementation without introducing unnecessary complexity. Preserve Kotlin + FTC SDK + OpenCV + TFLite + Road Runner. Opportunities:

| Area | Current state | Optimization opportunity | Confidence |
|------|--------------|-------------------------|------------|
| Vision frame rate | `PROCESS_EVERY_NTH_FRAME = 1` (every frame, both cameras) | Raise to 2 if vision FPS sags; halves OpenCV cost per camera | ESTIMATE |
| Camera resolution | UP 800×448, FRONT 640×480 | Lower FRONT to match blob focal calibration if needed; reduce pixel count quadratically | ESTIMATE |
| TFLite detector Hz | `NN_DETECT_HZ = 3.0`, 2 threads | Lower to 2 Hz or raise to 4-5 Hz based on CPU headroom | ESTIMATE |
| Black Box frame capture | 5 fps × 2 cameras, ~200–400 MB | Reduce FPS or resolution of saved JPEGs | ESTIMATE |
| Road Runner gains | Now derived (non-zero) | Tune axial/lateral/heading gains via FTC Dashboard on real robot | MEASURED (gains exist) |
| OpenCV Mat churn | Per-frame allocations (gray, HSV, mask, resize) | Reuse buffers where the SDK allows; verify release discipline | MEASURED (some release, some not) |
| Kalman-ish smoothing | WorldModel EMA (alpha 0.4) | Already minimal; no change needed | MEASURED |

**Objective A ceiling:** Modest — likely 1.2–2× vision headroom, primarily from configuration, not algorithmic change. The existing stack is already near-optimal for its design point.

### Objective B — Aggressive redesign

Build specialized high-performance robotics software specifically for this robot. Consider substantial architectural changes:

- Custom native vision library (C++ via Android NDK, or Rust via JNI)
- ARM NEON SIMD kernels for color conversion, thresholding, morphology
- Zero-copy image processing (direct camera buffer access, bypassing Mat copies)
- Custom lightweight CV algorithms specialized for ball/flower/robot detection (not general-purpose OpenCV)
- Custom fixed-size mathematics engine (stack allocation, fused operations, SIMD)
- Alternative trajectory follower (lighter than Road Runner 1.0)
- Multithreaded vision pipeline with pinned threads and CPU affinity
- GPU inference for neural networks (if drivers available)
- Three-camera support as a first-class requirement

**Objective B ceiling:** Potentially 3–10× compute headroom on vision and math, but at high development/maintenance cost and with FTC legality risk. This is the focus of the remainder of this investigation.

---

## 2. Custom Computer Vision Engine Investigation

### 2.1 Current vision workloads (cataloged from source)

| Operation | Where | Frequency | Input size | Current impl |
|-----------|-------|-----------|------------|--------------|
| Color conversion RGB→HSV | `CalibrationProcessor.processFrame`, `DetectorProcessor.processFrame` | per frame | 640×480 / 800×448 | OpenCV `cvtColor` |
| HSV threshold + morphology | `ColorBlobLocatorProcessor` (6 instances), `CalibrationProcessor` | per frame | 640×480 / 800×448 | OpenCV `inRange` + `morphologyEx` 5×5 |
| Connected components / contours | `ColorBlobLocatorProcessor`, `CalibrationProcessor` | per frame | thresholded mask | OpenCV `findContours` |
| Bounding box + area | `BallLocator.visibleTargets` | per blob | contour | OpenCV `boundingRect`, `contourArea` |
| Corner detection (Shi-Tomasi) | `VisionCameraProcessor` via `ShiTomasiDetector` | per processed frame | 640×480 grayscale | OpenCV `goodFeaturesToTrack` |
| Pyramidal LK optical flow | `OpticalFlowTracker.processFrame` | per processed frame | 21×21 window, 3 pyramid levels | OpenCV `calcOpticalFlowPyrLK` |
| RANSAC similarity fit | `StaticSceneEstimator.estimate` | per processed frame | ~60 correspondences | Custom Kotlin (40 iterations) |
| Similarity transform refit | `StaticSceneEstimator.refit` | per successful RANSAC | consensus set | Custom Kotlin (Procrustes) |
| Pixel→robot ray + triangulation | `LandmarkTracker.pixelToRobotRay`, `triangulate` | per landmark per frame | 3×3 matrices | Custom Kotlin |
| AprilTag detection | `AprilTagProcessor` (SDK native) | per frame | 800×448 / 640×480 | FTC SDK native (AprilTag library) |
| TFLite YOLO decode + NMS | `DetectorProcessor.decode` | 3 Hz | 320×320 input | Custom Kotlin (greedy NMS) |
| Frame RGBA→BGR conversion | `FrameGrabProcessor`, `DetectorProcessor` | per captured/inferenced frame | 640×480 / 800×448 | OpenCV `cvtColor` |

### 2.2 Comparison of approaches

| Approach | Expected speedup | Memory | JNI overhead | Threading | Build complexity | FTC legality | Maintainability | Verdict |
|----------|-----------------|--------|--------------|-----------|------------------|--------------|-----------------|---------|
| Existing OpenCV (current) | Baseline (native via SDK) | Good | SDK-internal | Vision threads | None | 100% (bundled) | Excellent | KEEP baseline |
| Optimized OpenCV config | 1.2–2× (resolution/FPS) | Same | None | Same | None | 100% | Excellent | OPTIMIZE |
| Custom C++ vision engine (NDK) | 2–5× (NEON, zero-copy, fused kernels) | Good (native heap) | High (per-frame JNI boundary) | pthread/std::thread | High (CMake + NDK + Gradle) | Needs ruling | Poor | SPECIALIZE |
| Custom Rust vision engine | 2–5× (same as C++, memory safety) | Good | Very high (JNI + FFI) | Rust threads | Very high (cargo-ndk + jni-rs + Gradle glue) | Needs ruling | Very poor | SPECIALIZE |
| Rust + C++ hybrid | 2–5× | Good | Very high | Mixed | Very high | Needs ruling | Very poor | EXPERIMENT |
| ARM NEON hand kernels | 1.5–3× on color/threshold/morphology | Same | High | SIMD lanes | High (two ABIs, intrinsics) | Needs ruling | Poor | SPECIALIZE (targeted) |
| Fused image-processing kernels | 1.5–3× (eliminate intermediate Mats) | Better | High | N/A | High | Needs ruling | Poor | SPECIALIZE |
| Hardware-accelerated inference (GPU/NPU delegate) | 2–5× on TFLite | Varies | Medium | GPU queues | High (driver-dependent) | Uncertain | Poor | EXPERIMENT |

**Key finding:** The per-frame cost is dominated by memory bandwidth (color conversion, thresholding, Mat allocation/release) and OpenCV's general-purpose overhead, not algorithmic complexity. A custom engine specialized to our *actual* workloads (ball/flower/robot HSV blobs + feature tracking) could eliminate:
- RGBA→BGR→RGB→HSV multiple conversions (reduce to one)
- Intermediate Mat allocations per frame (reuse a fixed buffer pool)
- findContours full general-purpose contour hierarchy (we only need external bounding boxes of colored blobs)
- RANSAC in Kotlin (move to native, 40 iterations × O(n) inlier tests)

### 2.3 Custom algorithm opportunities (specialized to our cameras/objects)

| Algorithm | Current general approach | Specialized opportunity | Expected gain |
|-----------|------------------------|------------------------|---------------|
| Color thresholding | OpenCV `inRange` on full HSV | Fixed-point SIMD threshold on YUY2/MJPEG camera bytes directly, skip full HSV conversion | 2–4× |
| Connected components | `findContours` (full hierarchy) | Two-pass union-find or run-length encoding on thresholded mask; only external blobs > minArea | 1.5–3× |
| Contour processing | `boundingRect` + `contourArea` per contour | Integrated during component labeling; skip separate contour pass | 1.5× |
| Corner detection | Shi-Tomasi (eigenvalues per pixel) | FAST-9 or AST corner detector (fewer ops per pixel) | 2–3× |
| Optical flow | Pyramidal LK (general) | Sparse LK only on tracked points; reduce pyramid levels from 3 to 2 | 1.5–2× |
| RANSAC | Custom Kotlin, 40 iters | Native C++, fixed 2-point model, early termination on consensus | 3–5× |
| Pixel→ray + triangulation | Custom Kotlin per landmark | Batch matrix ops, fixed 3×3, precomputed intrinsics | 2–3× |
| YOLO decode + NMS | Custom Kotlin greedy NMS | Native NMS, fixed 12-detection cap (already capped) | 1.5–2× |

### 2.4 Prototype proposals

**Proposal 1: Native blob-detector kernel (C++ via NDK)**
- Input: YUY2 or MJPEG camera frame (avoid RGBA conversion)
- Operation: SIMD threshold → run-length component labeling → bounding boxes → area filter
- Output: `List<BallTarget>` via JNI (small struct array, one JNI call per frame)
- Target: Replace 6× `ColorBlobLocatorProcessor` on FRONT camera

**Proposal 2: Native feature tracker (C++ via NDK)**
- Input: grayscale frame
- Operation: FAST-9 detection → pyramidal LK (2 levels) → RANSAC similarity → robot-frame motion
- Output: `CameraObservation` snapshot via JNI
- Target: Replace `VisionCameraProcessor` + `OpticalFlowTracker` + `StaticSceneEstimator`

**Proposal 3: Zero-copy frame pipeline**
- Use Android `ImageReader` / `Camera2` direct buffer access instead of FTC `VisionPortal` Mat copies
- Process camera YUV bytes in place with NEON
- Target: Eliminate RGBA→BGR→RGB conversion chains entirely

**Benchmark methodology (to be run on physical Control Hub):**
1. Baseline: measure `CameraObservation.fps` + end-to-end frame latency with current OpenCV pipeline at 640×480, 30 fps, both cameras.
2. Variant: same with `PROCESS_EVERY_NTH_FRAME = 2`.
3. Variant: native blob kernel (Proposal 1) at 640×480, 30 fps — measure fps, CPU %, native heap, JNI call time.
4. Variant: zero-copy YUV path — measure bytes copied per frame, end-to-end latency.
5. Success criterion: ≥2× vision throughput with ≤5% detection accuracy regression (ball/hive detection rate on recorded Black Box frames).

---

## 3. Specialized Robotics Mathematics Engine Investigation

### 3.1 Catalog of every math workload in the repository

| Module | Operations | Frequency | Data size | Precision | Current impl |
|--------|-----------|-----------|-----------|-----------|--------------|
| `DeadWheelMath.positionDelta` | cos/sin per wheel (3), 2×2 least squares (sxx/sxy/syy), determinant | per loop (~50 Hz) | 3 wheels | Double | Kotlin |
| `DeadWheelMath.velocity` | cos/sin per wheel, 3×3 determinant via Cramer's rule | per loop | 3 wheels | Double | Kotlin |
| `MecanumDrive` holonomic controller | 6 gain multiplies + vector add | per action step (~50 Hz) | 2D | Double | Road Runner (Java) |
| `MecanumDrive` kinematics inverse | 4×4 matrix-ish (mecanum wheel mix) | per action step | 4 wheels | Double | Road Runner (Java) |
| `MecanumDrive` pose integration | `Twist2d` integration (`pose.plus`) | per loop | Pose2d | Double | Road Runner (Java) |
| `WorldModel.update` | atan2, cos/sin, hypot, exp decay, EMA, nearest-neighbor association (O(n×m)) | per loop (~10 Hz) | ~10-50 tracks | Double | Kotlin |
| `WorldModel.chaseUtilityOf` | hypot, basic arithmetic | per decision | candidates | Double | Kotlin |
| `StrategicPlanner.decide` | hypot, arithmetic | per decision | ~10 candidates | Double | Kotlin |
| `ShooterModel.rpmForDistance` | linear interpolation, sqrt (physics estimate) | per shot decision | 6 calibration points | Double | Kotlin |
| `ShooterModel.estimatedRpmForDistance` | sqrt, arithmetic | fallback only | scalar | Double | Kotlin |
| `HiveScoring.rangeCorrection` | atan2 (indirect via target), cos, arithmetic | per loop when aligning | scalar | Double | Kotlin |
| `HiveScoring.toTarget` (pixel fallback) | atan2, tan, hypot, sqrt | per tag detection | scalar | Double | Kotlin |
| `BallLocator` distance/bearing | atan2, hypot | per blob | per blob | Double | Kotlin |
| `ShotPredictor.pHit` | MLP forward: tanh, dot products (3→hidden→1) | ~1 Hz throttle | 3 inputs, small hidden | Double | Kotlin |
| `ShotPredictor.adjustRpm` | numeric gradient (2× pHit) | per fire decision | scalar | Double | Kotlin |
| `NeuralReferee` IoU + NMS | arithmetic per box | 3 Hz | ≤12 detections | Double/Float | Kotlin |
| `ControlFrame` | nanoTime arithmetic | per loop | scalar | Long | Kotlin |
| `LandmarkTracker` triangulation | 3×3 least squares, determinant, Cramer's rule | per landmark per frame | 3×3 | Double | Kotlin |
| `LandmarkTracker.pixelToRobotRay` | rotation matrices (pitch/yaw/roll), trig | per landmark per frame | 3-vectors | Double | Kotlin |

### 3.2 Analysis: is a specialized math engine worthwhile?

**Individual Kotlin calculations are already fast.** The heaviest per-loop math is:
- `DeadWheelMath`: ~10 trig calls + a 3×3 determinant — sub-microsecond on modern ARM.
- `WorldModel.update`: O(n×m) nearest-neighbor with ~10-50 tracks — microseconds.
- `ShotPredictor`: tiny MLP — microseconds.
- RANSAC (40 iterations × O(n) inlier tests) — this is in vision, not pure math, and dominates at ~5–15 ms per frame but is already native OpenCV for the heavy parts; the RANSAC Kotlin portion is small.

**Total pure-Kotlin math per control loop is likely <1 ms.** Even a 10× faster native math library saves <1 ms per 20 ms frame — not enough to justify a custom math engine *for the control loop alone*.

**However**, a shared math engine becomes valuable if it:
1. Is shared with the custom vision engine (fixed 3×3 matrices, vector ops, coordinate transformations used by both RANSAC refinement and landmark triangulation).
2. Enables stack allocation / fixed-size arrays, avoiding GC pressure from per-frame `DoubleArray`, `ArrayList`, `Pair` allocations in the vision thread.
3. Supports fused operations (e.g., "rotate + translate + scale" as one kernel) reducing passes over small arrays.

### 3.3 Language comparison for the math engine

| Language | Speed vs Kotlin | Memory | JNI overhead | SIMD access | Android NDK | FTC build | Maintainability |
|----------|----------------|--------|--------------|-------------|-------------|-----------|-----------------|
| Kotlin (current) | Baseline | JVM heap, GC | None | None (JVM) | N/A | Native | Excellent |
| C++ (NDK) | 2–5× for tight loops, but JNI cost dominates small calls | Native heap, manual | High per call | NEON intrinsics | r21 supported | Custom Gradle | Poor |
| Rust (via JNI) | Same as C++ | Native, safe | Very high | NEON via stdarch | cargo-ndk | Very custom | Very poor |
| Kotlin + inline SIMD (Project Panama/Vector API) | N/A on Android 1.8 | JVM | None | Not on Java 1.8/Android | N/A | N/A | N/A |

**Key insight:** On Java 1.8 / Android targetSdk 28, there is **no SIMD vector API** in Kotlin/JVM. To get NEON, you must go native. But JNI overhead (~50–200 ns per call, plus argument marshalling) means a native math function must do *enough work per call* to amortize the boundary crossing. A single 3×3 determinant does not. A batch of 100 triangulations does.

**Verdict:** A specialized math engine is only justified as part of a **native vision engine** (shared fixed-size linear algebra for RANSAC/refit/triangulation). As a standalone library for the control loop, it is **not worth it** — the Kotlin math is already faster than the JNI boundary would be.

### 3.4 Recommended math-engine scope (if pursuing Architecture 2)

A minimal native math module (`libbuzzmath.so`) with:
- Fixed-size `Vec2`, `Vec3`, `Mat3x3`, `Pose2d` (stack structs)
- `rotate`, `translate`, `scale` fused 2D similarity transform
- `triangulate3x3` (least-squares bearing-ray intersection)
- `ransacSimilarity2D` (2-point model, inlier counting)
- `deadwheelKinematics3` (position + velocity)
- All operating on `float` (32-bit) — sufficient for pixel/robot math; avoids double→float conversions on ARM NEON (NEON is float-optimized, double is scalar on many ARM cores)

Called in **batches** from Kotlin via a single JNI entry point per frame (e.g., `processVisionFrame(byte[] yuv, out: LongArray)`) to amortize JNI cost.

---

## 4. Deep Road Runner Investigation

### 4.1 Current execution model (from source)

`MecanumDrive` (Kotlin port of RR 1.0 quickstart):

**Per action step (`FollowTrajectoryAction.run` / `TurnAction.run`):**
1. `now()` timestamp
2. `timeTrajectory[t]` — sample target pose at time `t` (interpolation on precomputed spline)
3. `updatePoseEstimate()` — localizer.update() + optional PoseCorrector (vision fusion)
4. `HolonomicController.compute` — 6-gain PID-ish: `targetVel + axialGain*posErr + axialVelGain*velErr`
5. `MecanumKinematics.inverse` — 4-wheel velocity mix
6. `MotorFeedforward.compute` — kS + kV*v + kA*a
7. Divide by measured battery voltage
8. Set 4 motor powers
9. FlightRecorder + telemetry writes

**Trajectory generation:** Happens once at `actionBuilder()` / path build time (spline construction, discretization). Not per-loop.

**Localization:** `DriveLocalizer` (mecanum encoders + IMU) or `DeadWheelLocalizer` (3 pods + IMU). Both integrate per loop: read 4 (or 3) encoder positions/velocities, compute wheel deltas, forward kinematics, integrate heading (IMU or omega integration).

**PoseCorrector hook:** `HybridPoseEstimator.correct` — called after localizer.update(), returns clamped confidence-gated SE(2) correction. Currently `FUSION_ENABLED_DEFAULT = false`.

**Numerical integration:** `pose.plus(Twist2d)` — simple additive, no Runge-Kutta. Heading from IMU (absolute) or integrated omega (drift-prone).

**Constraints:** `VelConstraint` (wheel max + angular max), `AccelConstraint` (profile accel), `TurnConstraints`.

### 4.2 Bottlenecks in Road Runner

| Component | Cost per loop | Bottleneck nature | Optimization headroom |
|-----------|--------------|-------------------|----------------------|
| Trajectory sampling | O(1) interpolation | Negligible | None |
| Holonomic controller | ~10 FLOPs | Negligible | None |
| Kinematics inverse | ~20 FLOPs | Negligible | None |
| Feedforward | ~10 FLOPs | Negligible | None |
| Localizer update | Encoder reads (I/O bound) + trig + 3×3/4×4 math | Encoder I/O via Lynx/Rev Hub is the real cost, not math | Reduce localizer frequency, cache reads |
| PoseCorrector (vision) | RANSAC + motion estimate | Already analyzed under vision | Vision config |
| Telemetry/FlightRecorder | Object allocation + logging | Can be significant at high frequency | Throttle telemetry |

**Road Runner's math is not the bottleneck.** The library is already lightweight. The control loop is dominated by:
1. Encoder/sensor I/O (blocking-ish hardware reads)
2. Vision processing (OpenCV native)
3. Telemetry logging

### 4.3 Could a specialized trajectory follower be faster?

Yes, marginally, but not meaningfully:
- A minimal follower (pure pursuit or Stanley + feedforward) would replace the holonomic controller + kinematics with ~5 FLOPs instead of ~50. Savings: <0.1 ms per loop.
- Trajectory generation could be simplified (spline → piecewise linear), but generation is already one-time.
- Higher-frequency control (e.g., 100 Hz instead of 50 Hz) is limited by **encoder I/O latency and motor-controller update rate**, not follower math. The REV motor controllers update at fixed rates.

### 4.4 Could localization and vision fusion share optimized math infrastructure?

Yes — this is the strongest case for a native math module:
- `DeadWheelMath` (3×3 determinant, least squares)
- `LandmarkTracker` (3×3 triangulation, rotation matrices)
- `StaticSceneEstimator.refit` (Procrustes similarity)
- `HybridPoseEstimator` (SE(2) twist integration)
- `HiveScoring` / `BallLocator` (pinhole atan2/tan/hypot)

All use fixed-size 2D/3D vector and 3×3 matrix math. A native batch kernel could compute a full frame's worth of: RANSAC refit + landmark triangulation + visual pose integration in one JNI call.

### 4.5 Road Runner verdict

| Question | Answer |
|----------|--------|
| Is RR's arithmetic too slow? | No — <1 ms per loop |
| Is RR's execution model suboptimal? | Slightly (one-time trajectory gen is fine; per-loop is fine) |
| Would a custom follower be faster? | Marginally (<0.1 ms), not worth rewrite |
| Would shared math with vision help? | Yes — as part of native vision engine, not standalone |
| Should RR be replaced? | **KEEP** — but consider `OPTIMIZE` gains tuning, and `EXPERIMENT` a lighter follower only if profiling shows control-loop overrun |

---

## 5. Hardware Acceleration Investigation (Aggressive)

### 5.1 What we know (MEASURED from codebase)
- Target ABIs: armeabi-v7a (32-bit) and arm64-v8a (64-bit) — both configured in `build.common.gradle`
- NDK r21 available
- No custom JNI, no `jniLibs` sources, no `CMakeLists.txt`
- TFLite 2.14.0 with `numThreads = 2`
- OpenCV via FTC SDK Vision (native, bundled)

### 5.2 What we do NOT know (requires device inspection — ESTIMATE only)

| Capability | Status | Notes |
|------------|--------|-------|
| CPU model / clock / cores | UNKNOWN | REV Control Hub uses Qualcomm-class SoC; exact spec unverified |
| RAM | UNKNOWN | Likely 1–2 GB shared with Android |
| ARM NEON on arm64-v8a | LIKELY (mandatory for arm64-v8a) | Must verify NDK toolchain enables it |
| ARM NEON on armeabi-v7a | OPTIONAL | May or may not be present; two-ABI complexity |
| OpenCL compute | UNKNOWN / UNLIKELY | Not standard on Android; driver not guaranteed |
| Vulkan compute | UNKNOWN / UNLIKELY | Possible on modern Android but driver-dependent; FTC context unverified |
| Neural accelerator (NPU/DSP/HTA) | UNKNOWN | Qualcomm SNPE/HTA possible but not exposed via standard FTC SDK |
| USB controller topology | UNKNOWN | 2 USB-C ports; shared bandwidth with other USB devices |
| USB version | LIKELY 2.0 | Control Hub era hardware typically USB 2.0 |

### 5.3 ARM NEON

- **arm64-v8a:** NEON is mandatory. C++/Rust can use intrinsics (`#include <arm_neon.h>` or `std::arch::aarch64`).
- **armeabi-v7a:** NEON is optional (`-mfpu=neon` required; runtime `getauxval` check needed).
- **Applicable to:** color conversion (RGB→YUV/HSV), thresholding, morphology, blob labeling, 3×3 matrix ops, trilateration.
- **Not applicable to:** pointer-chasing (contour traversal), irregular graph algorithms.
- **Expected gain:** 2–4× on data-parallel image kernels; 1.5–2× on small fixed math.

### 5.4 GPU compute (OpenCL/Vulkan)

**Do not assume availability.** On the FTC Control Hub:
- No documented OpenCL compute framework exposed to FTC apps.
- Vulkan compute possible in theory on Android 7+ but driver support on REV hardware unverified.
- Even if available, CPU↔GPU memory copy for 640×480 frames (~1.2 MB YUV) likely exceeds compute savings for small kernels.
- **GPU inference (TFLite GPU delegate):** TFLite 2.14 supports GPU delegate, but requires OpenCL or OpenGL ES 3.1 compute drivers. Unverified on Control Hub.
- **Verdict:** EXPERIMENT only. Do not base architecture on GPU.

### 5.5 Quantized neural inference

- Current TFLite model: float I/O (`FloatArray` buffer, `[0,1]` normalization).
- TFLite supports post-training quantization (int8) and dynamic-range quantization.
- Quantized model: ~2–4× smaller, faster on CPU, and **essential** if using an NPU delegate.
- `train_detector.py` already exports "float I/O, dynamic range quant" — could be strengthened to full int8 quantization.
- Expected gain: 1.5–3× inference speed, 4× smaller model. Low risk (accuracy must be re-validated).

### 5.6 Zero-copy image processing

- FTC `VisionPortal` delivers frames as OpenCV `Mat` (RGBA) — copies from camera buffer.
- Android `Camera2` `ImageReader` can provide direct `Image` / `ByteBuffer` access to YUV_420_888 or YUY2.
- A zero-copy pipeline would process camera bytes in place with NEON, producing `BallTarget` structs without any Mat allocation.
- **Blocker:** Requires bypassing `VisionPortal` — custom camera integration outside FTC SDK. Legality and complexity high.
- **Verdict:** SPECIALIZE only if profiling proves Mat copies are the bottleneck.

### 5.7 Multithreading & CPU affinity

- Current: Vision runs on VisionPortal threads; TFLite uses 2 threads; control loop on main OpMode thread.
- Opportunity: Pin vision to big cores, control loop to a dedicated core, batch JNI calls.
- Android `Thread.setAffinity` / `TaskAffinity` available but requires native or JNI.
- Expected gain: 1.2–1.5× by reducing contention and cache thrashing.

---

## 6. Three-Camera Operation (First-Class Requirement)

### 6.1 Current state (MEASURED)
- Two cameras configured: `Webcam High` (UP, 800×448) and `WebCam Ground` (FRONT, 640×480).
- `VisionSubsystem` builds exactly two `VisionPortal`s.
- `globals.kt`: `GROUND_CAM_NAME`, `HIGH_CAM_NAME`, `UP_CAM_NAME`, `FRONT_CAM_NAME`.
- README: "The Control Hub has two USB-C ports; either works." — **only two physical USB ports.**

### 6.2 Physical analysis (ESTIMATE)

| Factor | Two cameras (current) | Three cameras (target) |
|--------|----------------------|------------------------|
| USB ports needed | 2 | 3 (exceeds Control Hub's 2 ports) |
| USB 2.0 bandwidth | ~480 Mbps shared | Same bus, more streams |
| Per-camera 640×480 YUY2 | ~18.4 MB/s raw | ×3 = 55 MB/s raw (exceeds comfortable USB 2.0) |
| Per-camera 640×480 MJPEG | ~3–6 MB/s compressed | ×3 = 9–18 MB/s (feasible but tight) |
| ISP / camera stack | 2 concurrent streams | 3 concurrent — Android Camera2 may limit |
| Memory (2× RGBA frames) | ~2.4 MB raw | ~3.6 MB raw |
| Thermal | Moderate | Higher (3 ISP + 3 OpenCV pipelines) |

### 6.3 Feasibility conclusion

**Three simultaneous high-resolution processed cameras is NOT physically achievable on a single Control Hub** because:
1. Only 2 USB-C ports exist (hard limit without a USB hub).
2. USB 2.0 shared bandwidth cannot carry 3× 640×480 streams at usable frame rates with MJPEG compression overhead.
3. Adding a powered USB hub introduces latency, power draw, and a new failure point — and may violate "no new hardware" legality posture.

### 6.4 Legal alternatives (if a third camera is required)

| Alternative | Description | Legality | Performance |
|-------------|-------------|----------|-------------|
| **Time-multiplex 2 physical ports** | Switch which camera is active (not simultaneous) | Likely legal (same 2 cameras) | 15 fps effective per camera |
| **USB hub on one port** | 2 cameras on one port via hub, 1 on other | Risky (new hardware; power/latency) | Shared bandwidth worsens |
| **Lower resolution / compressed** | 320×240 MJPEG ×3 | Legal (same cameras) | Low detail, may not support blob detection |
| **External coprocessor** | 3rd camera on Raspberry Pi etc., talk to hub | **Likely illegal** (external control/compute) | High performance, high risk |
| **Drop 3rd camera** | Use 2 cameras; fuse at motion level | Legal (current design) | Adequate for current game |

**Three-camera ceiling:** On this hardware, the realistic ceiling is **2 cameras at 640×480 / 800×448, 30 fps**. A third camera requires either reduced resolution/frame rate (time-multiplexed) or is infeasible. The precise limiting factor is **USB port count (2) + USB 2.0 shared bandwidth**, both verified only as estimates pending device inspection.

---

## 7. Advanced Algorithmic Alternatives

| Alternative | Current | Specialized replacement | Applicability | Expected gain | Risk |
|-------------|---------|------------------------|---------------|---------------|------|
| Feature detector | Shi-Tomasi (goodFeaturesToTrack) | FAST-9 / AST corners | Vision tracking | 2–3× detection speed | Medium (tuning) |
| Optical flow | Pyramidal LK (3 levels) | Sparse LK (2 levels) + KLT revalidation | Vision tracking | 1.5–2× | Low |
| Contour extraction | `findContours` (full hierarchy) | Run-length encoding + external-only labeling | Blob detection | 2–3× | Low |
| Corner subpixel | OpenCV `cornerSubPix` | Not used currently | N/A | N/A | N/A |
| AprilTag detection | SDK native | Faster AprilTag variant (e.g., AprilTag3 with fewer quad decimations) | Hive detection | 1.5–2× | High (SDK-owned) |
| Tracking | Detect-every-frame + LK | Tracking-by-detection with Kalman prediction (skip detection on confident tracks) | Ball/robot tracking | 1.5–2× | Low |
| Localization | Encoder + IMU integration | Predictive localization (constant-velocity model between encoder reads) | Pose estimate | 1.1× (CPU) | Medium (drift) |
| Trajectory | Road Runner splines | Piecewise-linear + pure pursuit | Path following | <0.1 ms | Low |
| Math | Kotlin Double | Native float NEON batch | Vision + control | 2–5× (batched) | High (JNI) |
| Neural | Float TFLite 320×320 | Int8 quantized, smaller architecture (MobileNetV3-tiny / custom) | Ball detection | 2–4× inference | Medium (accuracy) |
| Computation | Frame-driven | Event-driven (process only on motion/change) | Vision pipeline | 2–5× (idle scenes) | Medium (latency) |

**Highest-value algorithms to implement ourselves:**
1. **SIMD HSV threshold + blob labeling** (replaces 6× OpenCV `ColorBlobLocatorProcessor`) — our workload is fixed (6 color ranges, fixed minArea), so a specialized kernel beats general OpenCV.
2. **Quantized TFLite model** — low risk, clear 1.5–3× inference gain.
3. **Batched native math** for RANSAC refit + landmark triangulation — shared with vision engine.

**Already difficult to outperform:**
- AprilTag detection (SDK native, mature, hardware-optimized)
- TFLite runtime (mature, multi-threaded, delegates available)
- Road Runner trajectory math (already lightweight; not the bottleneck)

---

## 8. Quantitative Comparison

All speedups are **projections** unless marked MEASURED. No benchmark results exist yet; physical hardware required.

| Approach | Speedup (proj) | CPU util | Memory | Latency | Dev effort | Maintenance | Accuracy risk | Legality | Confidence |
|----------|---------------|----------|--------|---------|------------|-------------|---------------|----------|------------|
| Existing OpenCV + Kotlin (baseline) | 1.0× | Baseline | Baseline | Baseline | None | Low | None | 100% | MEASURED |
| Config tuning (resolution/FPS/Hz) | 1.2–2× | ↓ 10–30% | Same | ↓ | None | Low | Low | 100% | ESTIMATE |
| Quantized TFLite (int8) | 1.5–3× inference | ↓ inference | ↓ 4× model | ↓ | Low | Low | Medium (re-validate) | 100% | ESTIMATE |
| Native blob kernel (NEON, zero-copy) | 2–4× vision | ↓ 30–60% vision | ↓ (no Mats) | ↓ frame latency | High | High | Medium | Needs ruling | PROJECTION |
| Native feature tracker (NEON) | 2–3× tracking | ↓ 20–40% vision | Same | ↓ | High | High | Medium | Needs ruling | PROJECTION |
| Custom math engine (standalone) | <1.1× control | Same | Same | Same | High | High | None | 100% | ESTIMATE |
| Custom math (batched, with vision) | 2–5× batched ops | ↓ vision | ↓ allocations | ↓ | High | High | Medium | Needs ruling | PROJECTION |
| GPU inference (TFLite delegate) | 2–5× inference (if available) | ↓ CPU, ↑ GPU | ↑ (GPU mem) | ↓ | High | High | Low | Uncertain | EXPERIMENT |
| Third camera (simultaneous) | Infeasible | N/A | N/A | N/A | N/A | N/A | N/A | N/A | ESTIMATE (hard limit) |

**Interpretation:** The only approaches with both meaningful speedup (≥2×) and acceptable legality risk are **config tuning** and **quantized TFLite**. Native vision kernels offer the highest potential but require an FTC legality ruling and high dev effort. A standalone custom math engine is **not justified**.

---

## 9. External Technology Research

Web research was blocked in this session, so the following is based on documented technical knowledge, not fresh lookups. Verify before adopting.

| Category | Candidates | Reusability | Notes |
|----------|-----------|-------------|-------|
| Lightweight CV | OpenCV (already bundled), libvips, OpenHW, ARM Compute Library | OpenCV: 100% (bundled); ARM Compute Library: needs NDK + licensing check | ARM Compute Library (ACL) is ARM-optimized for NEON; could replace OpenCV primitives but adds NDK complexity |
| Numerical | EJML, ND4J, custom C++ NEON | EJML/ND4J: JVM, no JNI but no SIMD; custom: NDK | No JVM SIMD on Java 1.8 — native required for NEON |
| AprilTag | apriltag C library (SDK bundles it) | SDK-owned; cannot replace without custom camera integration | AprilTag3 C is mature; speed gains from custom are marginal |
| Neural runtime | TFLite (bundled), ONNX Runtime, TensorFlow Lite Micro | TFLite: 100% (bundled) | ONNX Runtime adds dependency; TFLite Micro for tiny models |
| Trajectory | Road Runner 1.0, Pure Pursuit, Stanley, snav | RR: 100% (bundled) | Alternatives lighter but less featured |
| NEON intrinsics | ARM Compute Library, neon intrinsics directly | Direct: requires NDK | ACL: Apache 2.0, check FTC compatibility |

**Best external reuse:** Keep OpenCV + TFLite (bundled, legal, maintained). Consider ARM Compute Library only if building a native vision engine and NEON primitives are needed beyond OpenCV.

---

## 10. Two Architectures

### Architecture 1 — Practical High-Performance (recommended)

**Goal:** Best realistic improvement over current codebase with minimal complexity and full FTC legality.

```
Control Hub (Android, Kotlin, FTC SDK 12.0)
└── OpMode control loop (~50 Hz, ControlFrame)
    ├── Road Runner MecanumDrive (KEEP; tune gains via Dashboard)
    │   ├── Localizer (encoder + IMU; KEEP)
    │   └── PoseCorrector (vision fusion; OFF until tests pass)
    ├── VisionPortal ×2 (KEEP; OpenCV native)
    │   ├── UP: AprilTag (SDK native) + VisionCameraProcessor
    │   └── FRONT: 6× ColorBlobLocator + VisionCameraProcessor + DetectorProcessor (TFLite 3 Hz)
    ├── TFLite detector: quantized int8 model (OPTIMIZE — retrain export)
    ├── Black Box (KEEP; 10 Hz state + 5 fps JPEG, budget-capped)
    ├── Reflexes (KEEP: jam guard, tilt guard, push detection, pin escape)
    └── Pure-Kotlin autonomy math (KEEP: ShooterModel, WorldModel, Planner)
```

**Changes (all configuration, no new languages):**
- Quantized TFLite model (int8) — retrain on laptop, deploy `.tflite`.
- Tune `PROCESS_EVERY_NTH_FRAME`, `NN_DETECT_HZ`, camera resolution based on measured `CameraObservation.fps`.
- Tune Road Runner gains via FTC Dashboard.
- Add vision FPS + latency telemetry to DS for field tuning.

**Expected outcome:** 1.2–2× vision headroom, 1.5–3× inference speed, no new build complexity, 100% FTC legal.

**Component boundaries:** Unchanged from current. Data flow: camera → VisionPortal → immutable snapshot → control loop.

---

### Architecture 2 — Maximum-Performance Experimental (ambitious)

**Goal:** Explore the absolute maximum performance via specialized software and native acceleration. High dev effort, requires FTC legality ruling.

```
Control Hub (Android, Kotlin + C++ via NDK)
├── Kotlin control layer (OpModes, reflexes, Black Box, planner) — KEEP
│   └── Single JNI boundary per frame: processVisionFrame(yuvByteBuffer, out: VisionResults)
├── Native vision library (libbuzzvision.so, C++ + ARM NEON)
│   ├── Zero-copy YUV frame capture (Camera2 ImageReader, bypass VisionPortal for processing)
│   ├── SIMD HSV threshold (NEON) — replaces 6× ColorBlobLocatorProcessor
│   ├── Run-length component labeling (external blobs only) — replaces findContours
│   ├── FAST-9 corner detection — replaces Shi-Tomasi
│   ├── Sparse LK optical flow (2 pyramid levels) — replaces pyramidal LK
│   ├── RANSAC similarity + Procrustes refit (native, batched)
│   └── Pixel→ray + 3×3 triangulation (native float)
├── Native math library (libbuzzmath.so, C++ + ARM NEON float)
│   ├── Vec2/Vec3/Mat3x3/Pose2d (stack structs)
│   ├── Fused similarity transform (rotate+translate+scale)
│   ├── Triangulation, dead-wheel kinematics, holonomic controller
│   └── Called in batches per frame (amortize JNI)
├── TFLite with GPU/NPU delegate (EXPERIMENT — if drivers available) or int8 CPU
│   └── Quantized YOLO at 3 Hz → 4–5 Hz
└── Road Runner (KEEP) OR lightweight follower (EXPERIMENT)
```

**Threading model:**
- Main thread: OpMode control loop, motor commands.
- Vision thread(s): pinned to big cores, process 2 camera streams at 30 fps.
- Native vision library: single JNI call per camera frame, returns `VisionResults` struct (blobs + motion + pose delta).
- TFLite inference: 2–4 threads, on inference-capable cores.

**Expected outcome:** 3–5× vision throughput, 2–4× inference speed, potentially support higher control frequency. But:
- Requires NDK + CMake + Gradle integration (not currently in build).
- Requires JNI boundary discipline (batch calls, no per-object JNI).
- Requires FTC legality ruling for native libs.
- High maintenance burden (native crashes, opaque stack traces, two ABIs).

**Three-camera status in Arch 2:** Still limited to 2 physical USB ports. Third camera remains infeasible without hardware change. Time-multiplex or lower resolution only.

---

## 11. Final Conclusion

### Subsystem classifications

| Subsystem | Classification | Rationale |
|-----------|---------------|-----------|
| Kotlin OpModes (teleop, autonomous, SelfPlay) | **KEEP** | Correct, graceful degradation, not a compute bottleneck |
| Road Runner 1.0 + MecanumDrive | **KEEP** | Math already lightweight; not the bottleneck. `OPTIMIZE` gains via Dashboard |
| Pure-Kotlin autonomy math (ShooterModel, WorldModel, Planner, DeadWheelMath) | **KEEP** | Unit-tested, microsecond-scale, JNI would *slow* it. Standalone native math: `DO NOT TOUCH` |
| OpenCV vision pipeline (ColorBlobLocator, feature tracker, RANSAC) | **OPTIMIZE** (config) / **SPECIALIZE** (native kernel, Arch 2) | Config tuning first; native kernel only if profiling justifies |
| TFLite detector (float, 3 Hz) | **OPTIMIZE** → quantize to int8 | 1.5–3× inference, low risk |
| Shot predictor MLP | **KEEP** | Tiny pure-Kotlin, microseconds |
| Black Box recorder + FrameGrab | **KEEP** | Passive, budget-capped, legal |
| Reflexes (jam, tilt, push, pin escape) | **KEEP** | Safety-positive, ms-scale |
| ARM NEON / native vision engine | **SPECIALIZE** (Arch 2 only) | 2–4× vision, high dev effort, needs legality ruling |
| GPU compute / NPU delegate | **EXPERIMENT** | Unverified availability; copy overhead risk |
| Custom math engine (standalone) | **DO NOT TOUCH** | Not justified — Kotlin math already fast; JNI dominates |
| Third camera | **HARDWARE-LIMITED** | 2 USB ports + USB 2.0 bandwidth on Control Hub |
| Desktop Python tools | **KEEP** | Correctly off-robot; no need for Rust/Cython |

### Direct answers to the investigation's key questions

**What is the highest performance architecture realistically achievable on the Control Hub?**
Architecture 1 (practical) is the defensible answer: quantized TFLite + config-tuned OpenCV + Kotlin, delivering ~1.5–2× effective headroom with full legality. Architecture 2 (experimental native) could reach 3–5× vision throughput but requires an FTC legality ruling and is not justified without measured profiling proving the current stack is insufficient.

**Which algorithms are worth implementing ourselves?**
1. Quantized TFLite model (int8 export from `train_detector.py`) — high value, low risk.
2. Native SIMD blob threshold + component labeling (C++ NEON) — high value, high effort, only if profiling shows OpenCV is the bottleneck.
3. Batched native math for RANSAC refit + landmark triangulation — moderate value, only as part of native vision engine.

**Which existing libraries are already difficult to outperform?**
- AprilTag detection (SDK native, mature)
- TFLite runtime (mature, multi-threaded)
- Road Runner trajectory/control math (already lightweight; not the bottleneck)
- OpenCV color conversion/threshold (SIMD-optimized already; gains from custom are marginal unless zero-copy)

**Would Rust, C++, or a combination be best for each subsystem?**
- **Control loop / autonomy math:** Kotlin (JNI would slow it).
- **Vision kernels:** C++ via NDK (NEON intrinsics, ARM Compute Library compatibility). Rust offers no advantage across a JNI boundary and adds toolchain complexity.
- **Neural inference:** TFLite (C++ under the hood, already bundled). Don't reimplement.

**Where can SIMD produce meaningful gains?**
- HSV thresholding (per-pixel, data-parallel).
- Component labeling / run-length encoding (row-parallel).
- Color conversion (RGB→YUV/HSV).
- 3×3 matrix / vector ops in RANSAC refit and triangulation (batched).
- **Not** in contour traversal, pointer-chasing, or irregular algorithms.

**Is GPU acceleration worth pursuing?**
Only as an **EXPERIMENT**. GPU compute availability (OpenCL/Vulkan) on the Control Hub is unverified, and CPU↔GPU copy overhead likely exceeds compute savings for 640×480 frames. TFLite GPU delegate is the one GPU path worth testing — but only on physical hardware.

**What is the actual three-camera performance ceiling?**
**Two cameras max** on a single Control Hub (2 USB-C ports + USB 2.0 shared bandwidth). Three simultaneous processed cameras is infeasible without reducing resolution/frame rate (time-multiplex) or adding prohibited hardware. Precise ceiling requires device inspection (USB controller topology, per-port bandwidth).

**What would a specialized Road Runner alternative look like?**
A minimal follower: pure pursuit or Stanley + feedforward, replacing the holonomic controller + kinematics with ~5 FLOPs instead of ~50. Savings <0.1 ms per loop — **not worth replacing Road Runner**. If anything, keep RR and reduce localizer frequency or cache encoder reads.

**What is the best order to prototype these ideas?**
1. **Measure first:** Deploy current code to Control Hub; capture `CameraObservation.fps`, CPU %, end-to-end latency, Black Box frame drops. (No code change — use existing telemetry.)
2. **Quantized TFLite:** Retrain detector with int8 export; validate accuracy drop <5%; deploy; measure inference ms.
3. **Config tuning:** Adjust `PROCESS_EVERY_NTH_FRAME`, `NN_DETECT_HZ`, resolution based on measurements.
4. **Native vision kernel (only if Step 1–3 show OpenCV bottleneck):** Build C++ NEON blob detector; prototype on one camera; JNI batch call; measure.
5. **Native math batch:** Only if Step 4 proceeds; share 3×3 matrix ops with vision kernel.

**What performance improvements could realistically justify the development effort?**
- ≥2× vision throughput **with** measured proof that vision is the control-loop bottleneck, **and** an FTC legality ruling for native libs.
- <2× gains do **not** justify NDK/JNI complexity. Config tuning and quantized TFLite capture nearly all justifiable headroom at near-zero cost.

---

**Bottom line:** Do not rewrite in Rust/C++ preemptively. The existing architecture is sound; the compute headroom is best captured through **quantized neural inference** and **configuration tuning**, with a **native vision kernel** held in reserve pending physical profiling and an FTC legality ruling. A standalone custom math engine, GPU compute, and three-camera operation are not justified on this hardware.
