//! Platform-neutral diagnostic OpModes for vision, flywheel, and neural validation.
//!
//! This module implements the core logic for:
//! - Camera calibration (C270 focal length measurement)
//! - Flywheel calibration with loader and shot-dip sequencing
//! - Neural net test with CPU profiling
//! - Shot detector validation
//!
//! Hardware I/O and FTC SDK integration live in the Java/JNI adapters.

use crate::blackbox::JsonValue;
use crate::globals::{APRILTAG_PHYSICAL_WIDTH_MM, FLYWHEEL_MOTOR_MAX_RPM};
use crate::hardware::{HardwareProbe, HardwareProbeReport};
use crate::motors::{FlyWheel, Loader, LoaderPhase, ShotDetector, ShotState};
use crate::rate_gate::RateGate;
use crate::rolling_deceleration_calibrator::{
    RollingBallObservation, RollingDecelerationCalibrator, RollingDecelerationResult,
};

// ============================================================================
// Shared button state for all diagnostic OpModes
// ============================================================================

/// Edge detection memory for flywheel calibration controls.
/// One button press triggers exactly one action.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CalibrationButtons {
    pub dpad_up: bool,
    pub dpad_down: bool,
    pub dpad_left: bool,
    pub dpad_right: bool,
    pub a: bool,
    pub b: bool,
    pub y: bool,
    pub back: bool,
    pub x: bool,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CalibrationPoint {
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CalibrationTagDetection {
    pub id: i32,
    pub single: bool,
    pub corners: Vec<CalibrationPoint>,
    pub center: Option<CalibrationPoint>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct FloorTargetObservation {
    pub label: String,
    pub distance_cm: f64,
    pub bearing_deg: f64,
    pub capture_time_nanos: i64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct CameraCalibrationFrame<'a> {
    pub up_tags: &'a [CalibrationTagDetection],
    pub front_tags: &'a [CalibrationTagDetection],
    pub floor_targets: &'a [FloorTargetObservation],
}

fn rolling_observation(target: &FloorTargetObservation) -> RollingBallObservation {
    let bearing = target.bearing_deg.to_radians();
    RollingBallObservation {
        label: target.label.clone(),
        forward_cm: target.distance_cm * bearing.cos(),
        left_cm: -target.distance_cm * bearing.sin(),
        capture_time_nanos: target.capture_time_nanos,
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TagMeasurement {
    pub id: i32,
    pub center_px: CalibrationPoint,
    pub width_px: f64,
    pub height_px: f64,
    pub focal_px: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HeldFocalStats {
    pub sample_count: usize,
    pub mean_px: Option<f64>,
    pub standard_deviation_px: Option<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RollingCalibrationOutput {
    pub capturing: bool,
    pub status: String,
    pub last_result: Option<RollingDecelerationResult>,
    pub median_deceleration: Option<f64>,
    pub valid_run_count: usize,
    pub sample_count: usize,
}

/// Camera calibration test OpMode state machine.
pub struct CameraCalibrationState {
    pub known_distance_cm: f64,
    pub tag_width_mm: f64,
    pub holding: bool,
    pub held_focal_lengths: Vec<f64>,
    rolling_calibrator: RollingDecelerationCalibrator,
    prev_a: bool,
    prev_b: bool,
    prev_y: bool,
}

impl CameraCalibrationState {
    pub fn new() -> Self {
        Self {
            known_distance_cm: 100.0,
            tag_width_mm: APRILTAG_PHYSICAL_WIDTH_MM,
            holding: false,
            held_focal_lengths: Vec::new(),
            rolling_calibrator: RollingDecelerationCalibrator::new(),
            prev_a: false,
            prev_b: false,
            prev_y: false,
        }
    }

    pub fn update(
        &mut self,
        buttons: CalibrationButtons,
        frame: CameraCalibrationFrame<'_>,
        now_nanos: i64,
    ) -> CameraCalibrationOutput {
        let step = if buttons.x { 10.0 } else { 1.0 };
        if buttons.dpad_up {
            self.known_distance_cm = (self.known_distance_cm + step).clamp(10.0, 999.0);
        } else if buttons.dpad_down {
            self.known_distance_cm = (self.known_distance_cm - step).clamp(10.0, 999.0);
        }
        if buttons.dpad_right {
            self.tag_width_mm = (self.tag_width_mm + step).clamp(20.0, 500.0);
        } else if buttons.dpad_left {
            self.tag_width_mm = (self.tag_width_mm - step).clamp(20.0, 500.0);
        }

        if buttons.a && !self.prev_a {
            self.holding = !self.holding;
            if self.holding {
                self.held_focal_lengths.clear();
            }
        }
        let rolling_start_stop = buttons.b && !self.prev_b;
        if rolling_start_stop {
            if self.rolling_calibrator.capturing() {
                self.rolling_calibrator.stop();
            } else {
                self.rolling_calibrator.start();
            }
        }
        let clear_runs = buttons.y && !self.prev_y;
        if clear_runs {
            self.rolling_calibrator.clear_runs();
        }
        self.prev_a = buttons.a;
        self.prev_b = buttons.b;
        self.prev_y = buttons.y;

        let up_tag = self.measure(frame.up_tags);
        let front_tag = self.measure(frame.front_tags);
        if self.holding {
            self.held_focal_lengths.extend(
                [up_tag, front_tag]
                    .into_iter()
                    .flatten()
                    .map(|measurement| measurement.focal_px),
            );
        }

        let observations: Vec<_> = frame
            .floor_targets
            .iter()
            .filter(|target| target.label != "Flower")
            .map(rolling_observation)
            .collect();
        self.rolling_calibrator.update(&observations, now_nanos);

        CameraCalibrationOutput {
            known_distance_cm: self.known_distance_cm,
            tag_width_mm: self.tag_width_mm,
            holding: self.holding,
            up_tag,
            front_tag,
            held: self.held_stats(),
            rolling_start_stop,
            clear_runs,
            rolling: RollingCalibrationOutput {
                capturing: self.rolling_calibrator.capturing(),
                status: self.rolling_calibrator.status().to_owned(),
                last_result: self.rolling_calibrator.last_result().cloned(),
                median_deceleration: self.rolling_calibrator.median_deceleration(),
                valid_run_count: self.rolling_calibrator.valid_run_count(),
                sample_count: self.rolling_calibrator.sample_count(),
            },
        }
    }

    fn measure(&self, detections: &[CalibrationTagDetection]) -> Option<TagMeasurement> {
        let mut best = None;
        let mut best_area = 0.0;
        for detection in detections {
            if !detection.single || detection.corners.len() < 4 {
                continue;
            }
            let min_x = detection
                .corners
                .iter()
                .map(|point| point.x)
                .fold(f64::INFINITY, f64::min);
            let max_x = detection
                .corners
                .iter()
                .map(|point| point.x)
                .fold(f64::NEG_INFINITY, f64::max);
            let min_y = detection
                .corners
                .iter()
                .map(|point| point.y)
                .fold(f64::INFINITY, f64::min);
            let max_y = detection
                .corners
                .iter()
                .map(|point| point.y)
                .fold(f64::NEG_INFINITY, f64::max);
            let width_px = max_x - min_x;
            let height_px = max_y - min_y;
            if width_px <= 1.0 || height_px <= 1.0 || width_px * height_px <= best_area {
                continue;
            }
            best_area = width_px * height_px;
            best = Some(TagMeasurement {
                id: detection.id,
                center_px: detection.center.unwrap_or_default(),
                width_px,
                height_px,
                focal_px: width_px * (self.known_distance_cm * 10.0) / self.tag_width_mm,
            });
        }
        best
    }

    fn held_stats(&self) -> HeldFocalStats {
        let sample_count = self.held_focal_lengths.len();
        if sample_count == 0 {
            return HeldFocalStats::default();
        }
        let mean = self.held_focal_lengths.iter().sum::<f64>() / sample_count as f64;
        let standard_deviation = (self
            .held_focal_lengths
            .iter()
            .map(|value| (value - mean) * (value - mean))
            .sum::<f64>()
            / sample_count as f64)
            .sqrt();
        HeldFocalStats {
            sample_count,
            mean_px: Some(mean),
            standard_deviation_px: Some(standard_deviation),
        }
    }
}

impl Default for CameraCalibrationState {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraCalibrationOutput {
    pub known_distance_cm: f64,
    pub tag_width_mm: f64,
    pub holding: bool,
    pub up_tag: Option<TagMeasurement>,
    pub front_tag: Option<TagMeasurement>,
    pub held: HeldFocalStats,
    pub rolling_start_stop: bool,
    pub clear_runs: bool,
    pub rolling: RollingCalibrationOutput,
}

// ============================================================================
// Flywheel Calibration with Shot Detection
// ============================================================================

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FlywheelFirePhase {
    #[default]
    Ready,
    Stroking,
    Watching,
}

/// Flywheel calibration test OpMode state machine.
pub struct FlywheelCalibration {
    rpm_steps: [f64; 6],
    step_idx: usize,
    fine_rpm: f64,
    spinning: bool,
    last_dpad_up: bool,
    last_dpad_down: bool,
    last_dpad_left: bool,
    last_dpad_right: bool,
    last_a: bool,
    last_b: bool,
    last_x: bool,
    last_stall_reset: bool,
    flywheel: Option<FlyWheel>,
    loader: Option<Loader>,
    shot_detector: ShotDetector,
    fire_phase: FlywheelFirePhase,
    shot_commanded_rpm: f64,
}

impl FlywheelCalibration {
    pub fn new() -> Self {
        Self {
            rpm_steps: [6000.0, 5000.0, 4000.0, 3000.0, 2000.0, 1000.0],
            step_idx: 0,
            fine_rpm: 0.0,
            spinning: false,
            last_dpad_up: false,
            last_dpad_down: false,
            last_dpad_left: false,
            last_dpad_right: false,
            last_a: false,
            last_b: false,
            last_x: false,
            last_stall_reset: false,
            flywheel: None,
            loader: None,
            shot_detector: ShotDetector::new(),
            fire_phase: FlywheelFirePhase::Ready,
            shot_commanded_rpm: 0.0,
        }
    }

    pub fn initialize(&mut self, has_left: bool, has_right: bool, has_loader: bool) {
        self.flywheel = Some(FlyWheel::new(has_left, has_right));
        self.loader = if has_loader {
            Some(Loader::new())
        } else {
            None
        };
        self.shot_detector = ShotDetector::new();
        self.fire_phase = FlywheelFirePhase::Ready;
        self.shot_commanded_rpm = 0.0;
    }

    /// Returns current RPM step index.
    pub fn step_idx(&self) -> usize {
        self.step_idx
    }

    /// Returns if calibration is running.
    pub fn spinning(&self) -> bool {
        self.spinning
    }

    pub fn update(
        &mut self,
        buttons: CalibrationButtons,
        now_nanos: i64,
    ) -> FlywheelCalibrationOutput {
        if self.flywheel.is_none() {
            return FlywheelCalibrationOutput::default();
        }
        if let Some(loader) = self.loader.as_mut() {
            loader.phase_at(now_nanos);
        }

        if self.fire_phase == FlywheelFirePhase::Ready {
            if buttons.back && !self.last_stall_reset {
                if let Some(flywheel) = self.flywheel.as_mut() {
                    flywheel.reset_stall();
                }
            }
            if buttons.dpad_up && !self.last_dpad_up && self.step_idx < self.rpm_steps.len() - 1 {
                self.step_idx += 1;
                self.fine_rpm = 0.0;
            }
            if buttons.dpad_down && !self.last_dpad_down && self.step_idx > 0 {
                self.step_idx -= 1;
                self.fine_rpm = 0.0;
            }
            if buttons.dpad_right && !self.last_dpad_right {
                self.fine_rpm += 25.0;
            }
            if buttons.dpad_left && !self.last_dpad_left {
                self.fine_rpm -= 25.0;
            }
            if buttons.a && !self.last_a {
                self.spinning = !self.spinning;
            }
            if buttons.b && !self.last_b {
                self.spinning = false;
            }

            let loader_home = self.loader.as_mut().is_some_and(|loader| {
                !loader.busy_at(now_nanos) && loader.phase_at(now_nanos) == LoaderPhase::Home
            });
            if buttons.x && !self.last_x && self.spinning && loader_home {
                let started = self
                    .loader
                    .as_mut()
                    .is_some_and(|loader| loader.stroke_at(now_nanos));
                if started {
                    self.shot_commanded_rpm = self.commanded_rpm();
                    self.fire_phase = FlywheelFirePhase::Stroking;
                    self.shot_detector.idle();
                }
            }

            self.last_stall_reset = buttons.back;
            self.last_dpad_up = buttons.dpad_up;
            self.last_dpad_down = buttons.dpad_down;
            self.last_dpad_left = buttons.dpad_left;
            self.last_dpad_right = buttons.dpad_right;
            self.last_a = buttons.a;
            self.last_b = buttons.b;
            self.last_x = buttons.x;
        }

        let commanded_rpm = self.commanded_rpm();
        let flywheel = self.flywheel.as_mut().expect("checked above");
        if self.spinning {
            flywheel.spin_to_rpm(commanded_rpm);
        } else {
            flywheel.stop(false);
        }
        flywheel.update_at(now_nanos);

        if self.fire_phase == FlywheelFirePhase::Stroking
            && self
                .loader
                .as_ref()
                .is_some_and(|loader| !loader.busy_at(now_nanos))
        {
            self.shot_detector.arm_at(flywheel, now_nanos);
            self.fire_phase = FlywheelFirePhase::Watching;
        }
        if self.fire_phase == FlywheelFirePhase::Watching {
            let shot_state = self.shot_detector.update_at(flywheel, now_nanos);
            if shot_state != ShotState::Armed {
                if let Some(loader) = self.loader.as_mut() {
                    loader.retract_at(now_nanos);
                }
                let result = match shot_state {
                    ShotState::Confirmed => "CONFIRMED",
                    ShotState::Missed => "MISSED",
                    ShotState::Idle => "IDLE",
                    ShotState::Armed => unreachable!(),
                };
                crate::blackbox::global().event(
                    "calibration_shot",
                    &[
                        ("commandedRpm", JsonValue::F64(self.shot_commanded_rpm)),
                        ("dipRpm", JsonValue::F64(self.shot_detector.last_dip_rpm())),
                        ("result", JsonValue::String(result.to_owned())),
                    ],
                );
                self.fire_phase = FlywheelFirePhase::Ready;
            }
        }

        let loader_phase = self
            .loader
            .as_mut()
            .map(|loader| loader.phase_at(now_nanos));
        FlywheelCalibrationOutput {
            commanded_rpm,
            step_idx: self.step_idx,
            step_count: self.rpm_steps.len(),
            fine_rpm: self.fine_rpm,
            spinning: self.spinning,
            stalled: flywheel.stalled(),
            stall_side: flywheel.stall_side().to_owned(),
            shot_state: self.shot_detector.state(),
            last_dip_rpm: self.shot_detector.last_dip_rpm(),
            fire_phase: self.fire_phase,
            loader_phase,
        }
    }

    fn commanded_rpm(&self) -> f64 {
        let rpm = self.rpm_steps[self.step_idx] + self.fine_rpm;
        rpm.clamp(0.0, FLYWHEEL_MOTOR_MAX_RPM)
    }

    pub fn stop(&mut self) {
        if let Some(ref mut flywheel) = self.flywheel {
            flywheel.stop(true);
        }
        if let Some(ref mut loader) = self.loader {
            loader.home_at(0);
        }
        self.fire_phase = FlywheelFirePhase::Ready;
        self.shot_detector.idle();
    }
}

impl Default for FlywheelCalibration {
    fn default() -> Self {
        Self::new()
    }
}

/// Output from flywheel calibration update.
#[derive(Debug, Clone, PartialEq)]
pub struct FlywheelCalibrationOutput {
    pub commanded_rpm: f64,
    pub step_idx: usize,
    pub step_count: usize,
    pub fine_rpm: f64,
    pub spinning: bool,
    pub stalled: bool,
    pub stall_side: String,
    pub shot_state: ShotState,
    pub last_dip_rpm: f64,
    pub fire_phase: FlywheelFirePhase,
    pub loader_phase: Option<LoaderPhase>,
}

impl Default for FlywheelCalibrationOutput {
    fn default() -> Self {
        Self {
            commanded_rpm: 0.0,
            step_idx: 0,
            step_count: 6,
            fine_rpm: 0.0,
            spinning: false,
            stalled: false,
            stall_side: String::new(),
            shot_state: ShotState::Idle,
            last_dip_rpm: 0.0,
            fire_phase: FlywheelFirePhase::Ready,
            loader_phase: None,
        }
    }
}

// ============================================================================
// Neural Net Test OpMode
// ============================================================================

/// Neural net test OpMode output.
pub struct NnTestOpMode {
    cpu_gate: RateGate,
    cpu_snapshot: Option<crate::cpu_profiler::CpuSnapshot>,
}

impl NnTestOpMode {
    pub fn new() -> Self {
        Self {
            cpu_gate: RateGate::new(1_000_000_000),
            cpu_snapshot: None,
        }
    }

    pub fn update_cpu<R: crate::cpu_profiler::CpuRuntime>(
        &mut self,
        now_nanos: i64,
        profiler: &mut crate::cpu_profiler::ProcfsCpuProfiler<R>,
    ) {
        if self.cpu_gate.try_acquire(now_nanos) {
            self.cpu_snapshot = profiler.sample();
        }
    }

    /// Returns current CPU snapshot.
    pub fn cpu_snapshot(&self) -> Option<&crate::cpu_profiler::CpuSnapshot> {
        self.cpu_snapshot.as_ref()
    }
}

// ============================================================================
// Hardware Probe
// ============================================================================

/// Hardware probe test OpMode.
/// Checks which devices are available.
pub struct HardwareProbeTest;

impl HardwareProbeTest {
    pub fn new() -> Self {
        Self
    }

    /// Creates a hardware report from a configuration.
    pub fn probe<H: crate::hardware::HardwareConfiguration + ?Sized>(
        hardware: &mut H,
    ) -> HardwareProbeReport {
        HardwareProbe::probe(hardware)
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    fn update_camera(
        state: &mut CameraCalibrationState,
        buttons: CalibrationButtons,
    ) -> CameraCalibrationOutput {
        state.update(buttons, CameraCalibrationFrame::default(), 0)
    }

    #[test]
    fn camera_calibration_distance_adjustment_dpads() {
        let mut state = CameraCalibrationState::new();

        // Test DPAD up increases distance
        update_camera(
            &mut state,
            CalibrationButtons {
                dpad_up: true,
                ..Default::default()
            },
        );
        assert!((state.known_distance_cm - 101.0).abs() < 0.001);

        // Test with X held for 10x increments
        update_camera(
            &mut state,
            CalibrationButtons {
                dpad_up: true,
                x: true,
                ..Default::default()
            },
        );
        assert!((state.known_distance_cm - 111.0).abs() < 0.001);

        // Test clamping at max
        state.known_distance_cm = 995.0;
        update_camera(
            &mut state,
            CalibrationButtons {
                dpad_up: true,
                x: true,
                ..Default::default()
            },
        );
        assert_eq!(state.known_distance_cm, 999.0);
    }

    #[test]
    fn camera_calibration_tag_width_adjustment() {
        let mut state = CameraCalibrationState::new();

        // Test DPAD right increases tag width
        update_camera(
            &mut state,
            CalibrationButtons {
                dpad_right: true,
                ..Default::default()
            },
        );
        assert!((state.tag_width_mm - (APRILTAG_PHYSICAL_WIDTH_MM + 1.0)).abs() < 0.001);

        // Test with X held for 10x increments
        update_camera(
            &mut state,
            CalibrationButtons {
                dpad_right: true,
                x: true,
                ..Default::default()
            },
        );
        assert!((state.tag_width_mm - (APRILTAG_PHYSICAL_WIDTH_MM + 11.0)).abs() < 0.001);

        // Test clamping at min
        state.tag_width_mm = 21.0;
        update_camera(
            &mut state,
            CalibrationButtons {
                dpad_left: true,
                ..Default::default()
            },
        );
        assert_eq!(state.tag_width_mm, 20.0);
    }

    #[test]
    fn camera_calibration_hold_toggle() {
        let mut state = CameraCalibrationState::new();

        // First A press starts holding
        let output = update_camera(
            &mut state,
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
        );
        assert!(output.holding);
        assert!(state.holding);
        assert!(state.held_focal_lengths.is_empty());

        // Add some focal lengths while holding
        state.held_focal_lengths.push(700.0);
        state.held_focal_lengths.push(701.0);

        // Second A press stops holding after the button is released.
        update_camera(&mut state, CalibrationButtons::default());
        update_camera(
            &mut state,
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
        );
        assert!(!state.holding);

        // A while not holding starts again after another release.
        update_camera(&mut state, CalibrationButtons::default());
        update_camera(
            &mut state,
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
        );
        assert!(state.holding);
        assert!(state.held_focal_lengths.is_empty()); // Cleared on start
    }

    #[test]
    fn camera_calibration_rolling_fit_edge_detection() {
        let mut state = CameraCalibrationState::new();

        // First B press
        let output = update_camera(
            &mut state,
            CalibrationButtons {
                b: true,
                ..Default::default()
            },
        );
        assert!(output.rolling_start_stop);

        // Hold B - no new start/stop
        let output = update_camera(
            &mut state,
            CalibrationButtons {
                b: true,
                ..Default::default()
            },
        );
        assert!(!output.rolling_start_stop);

        // Release B
        update_camera(
            &mut state,
            CalibrationButtons {
                b: false,
                ..Default::default()
            },
        );

        // Press again - should trigger
        let output = update_camera(
            &mut state,
            CalibrationButtons {
                b: true,
                ..Default::default()
            },
        );
        assert!(output.rolling_start_stop);
    }

    fn tag(id: i32, single: bool, width: f64, height: f64) -> CalibrationTagDetection {
        CalibrationTagDetection {
            id,
            single,
            corners: vec![
                CalibrationPoint { x: 0.0, y: 0.0 },
                CalibrationPoint { x: width, y: 0.0 },
                CalibrationPoint {
                    x: width,
                    y: height,
                },
                CalibrationPoint { x: 0.0, y: height },
            ],
            center: Some(CalibrationPoint {
                x: width / 2.0,
                y: height / 2.0,
            }),
        }
    }

    #[test]
    fn camera_calibration_selects_largest_single_tag_and_computes_focal_length() {
        let detections = vec![
            tag(1, true, 10.0, 10.0),
            tag(2, true, 40.0, 30.0),
            tag(3, false, 100.0, 100.0),
            tag(4, true, 200.0, 1.0),
        ];
        let output = CameraCalibrationState::new().update(
            CalibrationButtons::default(),
            CameraCalibrationFrame {
                up_tags: &detections,
                ..Default::default()
            },
            0,
        );
        let measurement = output.up_tag.expect("largest valid single tag");
        assert_eq!(measurement.id, 2);
        assert_eq!(measurement.width_px, 40.0);
        assert_eq!(measurement.height_px, 30.0);
        assert_eq!(
            measurement.focal_px,
            40.0 * 1_000.0 / APRILTAG_PHYSICAL_WIDTH_MM
        );
    }

    #[test]
    fn camera_calibration_accumulates_both_cameras_and_reports_population_stddev() {
        let up = vec![tag(1, true, 10.0, 10.0)];
        let front = vec![tag(2, true, 30.0, 10.0)];
        let frame = CameraCalibrationFrame {
            up_tags: &up,
            front_tags: &front,
            ..Default::default()
        };
        let mut state = CameraCalibrationState::new();
        let output = state.update(
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
            frame,
            0,
        );
        let focal = 10.0 * 1_000.0 / APRILTAG_PHYSICAL_WIDTH_MM;
        assert_eq!(output.held.sample_count, 2);
        assert!((output.held.mean_px.unwrap() - 2.0 * focal).abs() < 1e-9);
        assert!((output.held.standard_deviation_px.unwrap() - focal).abs() < 1e-9);

        state.update(
            CalibrationButtons::default(),
            CameraCalibrationFrame::default(),
            1,
        );
        let output = state.update(
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
            CameraCalibrationFrame::default(),
            2,
        );
        assert!(!output.holding);
        assert_eq!(output.held.sample_count, 2);
    }

    #[test]
    fn camera_calibration_feeds_rolling_fit_and_excludes_flower() {
        let target = FloorTargetObservation {
            label: "Pollen".to_owned(),
            distance_cm: 100.0,
            bearing_deg: 30.0,
            capture_time_nanos: 123,
        };
        let observation = rolling_observation(&target);
        assert!((observation.forward_cm - 50.0 * 3_f64.sqrt()).abs() < 1e-9);
        assert!((observation.left_cm + 50.0).abs() < 1e-9);
        assert_eq!(observation.capture_time_nanos, 123);

        let flower = FloorTargetObservation {
            label: "Flower".to_owned(),
            ..target.clone()
        };
        let floor_targets = vec![target, flower];
        let frame = CameraCalibrationFrame {
            floor_targets: &floor_targets,
            ..Default::default()
        };
        let mut state = CameraCalibrationState::new();
        let output = state.update(
            CalibrationButtons {
                b: true,
                ..Default::default()
            },
            frame,
            1_000,
        );
        assert!(output.rolling.capturing);
        assert_eq!(output.rolling.sample_count, 1);
        let output = state.update(CalibrationButtons::default(), frame, 2_000);
        assert_eq!(output.rolling.sample_count, 1);
    }

    #[test]
    fn flywheel_calibration_waits_for_shot_result_before_retracting() {
        let mut cal = FlywheelCalibration::new();
        cal.initialize(true, true, true);
        cal.update(
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
            0,
        );
        cal.update(CalibrationButtons::default(), 0);
        let output = cal.update(
            CalibrationButtons {
                x: true,
                ..Default::default()
            },
            0,
        );
        assert_eq!(output.fire_phase, FlywheelFirePhase::Stroking);
        assert_eq!(output.loader_phase, Some(LoaderPhase::Stroking));
        assert_eq!(output.shot_state, ShotState::Idle);

        let stroked_at = (crate::globals::LOADER_STROKE_MS * 1e6) as i64;
        let output = cal.update(CalibrationButtons::default(), stroked_at - 1);
        assert_eq!(output.fire_phase, FlywheelFirePhase::Stroking);
        let output = cal.update(CalibrationButtons::default(), stroked_at);
        assert_eq!(output.fire_phase, FlywheelFirePhase::Watching);
        assert_eq!(output.loader_phase, Some(LoaderPhase::Stroked));
        assert_eq!(output.shot_state, ShotState::Armed);

        let shot_timeout = stroked_at + (crate::globals::SHOT_DETECT_WINDOW_MS * 1e6) as i64;
        let output = cal.update(CalibrationButtons::default(), shot_timeout);
        assert_eq!(output.fire_phase, FlywheelFirePhase::Ready);
        assert_eq!(output.loader_phase, Some(LoaderPhase::Retracting));
        assert_eq!(output.shot_state, ShotState::Missed);
    }

    #[test]
    fn flywheel_calibration_rpm_selection() {
        let mut cal = FlywheelCalibration::new();
        cal.flywheel = Some(FlyWheel::new(true, true));

        // Default first step
        let output = cal.update(CalibrationButtons::default(), 0);
        assert_eq!(output.step_idx, 0);
        assert!((output.commanded_rpm - 6000.0).abs() < 0.001);

        // DPAD up advances step
        cal.update(
            CalibrationButtons {
                dpad_up: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert_eq!(output.step_idx, 1);
        assert!((output.commanded_rpm - 5000.0).abs() < 0.001);

        // DPAD down goes back
        cal.update(
            CalibrationButtons {
                dpad_down: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert_eq!(output.step_idx, 0);
    }

    #[test]
    fn flywheel_calibration_fine_adjustment() {
        let mut cal = FlywheelCalibration::new();
        cal.flywheel = Some(FlyWheel::new(true, true));

        // Fine adjustment with DPAD right
        cal.update(
            CalibrationButtons {
                dpad_right: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert!((output.fine_rpm - 25.0).abs() < 0.001);

        // Another right = 50
        cal.update(
            CalibrationButtons {
                dpad_right: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert!((output.fine_rpm - 50.0).abs() < 0.001);

        // Left decreases
        cal.update(
            CalibrationButtons {
                dpad_left: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert!((output.fine_rpm - 25.0).abs() < 0.001);
    }

    #[test]
    fn flywheel_calibration_spinner_toggle() {
        let mut cal = FlywheelCalibration::new();
        cal.flywheel = Some(FlyWheel::new(true, true));

        // A press starts spinning
        cal.update(
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert!(output.spinning);

        // A press again stops
        cal.update(
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert!(!output.spinning);
    }

    #[test]
    fn flywheel_calibration_b_stop() {
        let mut cal = FlywheelCalibration::new();
        cal.flywheel = Some(FlyWheel::new(true, true));

        // Spin up
        cal.update(
            CalibrationButtons {
                a: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert!(output.spinning);

        // B stops
        cal.update(
            CalibrationButtons {
                b: true,
                ..Default::default()
            },
            0,
        );
        let output = cal.update(CalibrationButtons::default(), 0);
        assert!(!output.spinning);
    }

    #[test]
    fn camera_calibration_output_defaults() {
        let output = update_camera(
            &mut CameraCalibrationState::new(),
            CalibrationButtons::default(),
        );
        assert_eq!(output.known_distance_cm, 100.0);
        assert!(output.up_tag.is_none());
        assert!(output.front_tag.is_none());
        assert_eq!(output.held.sample_count, 0);
        assert!(!output.rolling.capturing);
    }

    #[test]
    fn flywheel_calibration_output_defaults() {
        let output = FlywheelCalibrationOutput::default();
        assert_eq!(output.commanded_rpm, 0.0);
        assert_eq!(output.step_idx, 0);
        assert_eq!(output.step_count, 6);
    }

    #[test]
    fn hardware_probe_detects_devices() {
        use crate::hardware::HardwareConfigurationState;

        let mut config = HardwareConfigurationState::default();
        config.dc_motors.insert("flywheelleft".to_owned());
        config.dc_motors.insert("flywheelright".to_owned());
        config.webcams.insert("Webcam Ground".to_owned());
        config.webcams.insert("Webcam High".to_owned());
        config.servos.insert("loader".to_owned());

        let report = HardwareProbeTest::probe(&mut config);
        assert!(report.any_flywheel());
        assert!(report.vision());
        assert!(report.loader_servo);
    }
}
