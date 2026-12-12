//! Legacy autonomous vision-guidance controller.
//!
//! Replicates the Kotlin `visionGuidance` function from VisionSubsystem.kt lines 695-795.
//! Provides a stateful controller with explicit start/execute/done/end semantics for
//! final-alignment after Road Runner trajectories.
//!
//! Usage in lib.rs requires adding: `pub mod vision_guidance;`

use crate::roadrunner::{Pose2d, PoseVelocity2d, Vector2d};
use crate::vision::config::VisionTuning;

/// Configuration for the vision guidance controller.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VisionGuidanceConfig {
    /// Target pose offsets from the captured start pose.
    pub forward_offset_in: f64,
    pub strafe_offset_in: f64,
    pub heading_offset_deg: f64,
}

impl Default for VisionGuidanceConfig {
    fn default() -> Self {
        Self {
            forward_offset_in: 0.0,
            strafe_offset_in: 0.0,
            heading_offset_deg: 0.0,
        }
    }
}

/// Vision snapshot data for guidance decisions.
#[derive(Debug, Clone)]
pub struct VisionSnapshot {
    /// Timestamp of the snapshot (nanoseconds).
    pub timestamp_nanos: i64,
    /// Overall confidence in the vision system (0.0 to 1.0).
    pub overall_confidence: f64,
}

impl VisionSnapshot {
    pub fn new(timestamp_nanos: i64, overall_confidence: f64) -> Self {
        Self {
            timestamp_nanos,
            overall_confidence,
        }
    }
}

/// Output from the guidance controller when executing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GuidanceOutput {
    /// The velocity command to apply to the drive.
    pub velocity: PoseVelocity2d,
    /// Whether the confidence check passed.
    pub confidence_ok: bool,
}

impl GuidanceOutput {
    pub fn zero() -> Self {
        Self {
            velocity: PoseVelocity2d::zero(),
            confidence_ok: false,
        }
    }

    pub const fn with_velocity(velocity: PoseVelocity2d, confidence_ok: bool) -> Self {
        Self {
            velocity,
            confidence_ok,
        }
    }
}

/// Stateful vision guidance controller.
///
/// Lifecycle:
/// - `start()`: Captures current pose as target, initializes state
/// - `execute()`: Processes current pose and vision data, returns velocity command
/// - `done()`: Returns true when converged or timed out
/// - `end()`: Clears output state
pub struct VisionGuidanceController {
    /// Captured target pose (current pose at start + offsets).
    target: Option<Pose2d>,
    /// Start time in nanoseconds.
    begin_nanos: i64,
    /// Consecutive in-tolerance frame count.
    settle_frames: usize,
    /// Rate-limited previous values.
    last_forward: f64,
    last_strafe: f64,
    last_turn: f64,
    /// Whether current vision data passes confidence threshold.
    confidence_ok: bool,
    /// Last accepted snapshot timestamp (for detecting duplicate captures).
    /// Initialized to 0; valid snapshots must have positive timestamps.
    last_snapshot_nanos: i64,
}

impl VisionGuidanceController {
    /// Creates a new controller with default configuration.
    pub const fn new() -> Self {
        Self {
            target: None,
            begin_nanos: 0,
            settle_frames: 0,
            last_forward: 0.0,
            last_strafe: 0.0,
            last_turn: 0.0,
            confidence_ok: false,
            last_snapshot_nanos: 0,
        }
    }

    /// Initializes the controller, capturing the current pose as the target.
    pub fn start(
        &mut self,
        current_pose: Pose2d,
        config: &VisionGuidanceConfig,
        current_time_nanos: i64,
    ) {
        self.begin_nanos = current_time_nanos;
        self.settle_frames = 0;
        self.last_forward = 0.0;
        self.last_strafe = 0.0;
        self.last_turn = 0.0;
        self.last_snapshot_nanos = 0;

        // Compute target pose: current pose + offsets
        let forward_offset = config.forward_offset_in;
        let strafe_offset = config.strafe_offset_in;
        let heading_offset_rad = config.heading_offset_deg.to_radians();

        let heading = current_pose.heading.log();
        let cos_h = heading.cos();
        let sin_h = heading.sin();

        let target_position = Vector2d::new(
            current_pose.position.x + forward_offset * cos_h - strafe_offset * sin_h,
            current_pose.position.y + forward_offset * sin_h + strafe_offset * cos_h,
        );
        let target_heading = heading + heading_offset_rad;

        self.target = Some(Pose2d::new(
            target_position.x,
            target_position.y,
            target_heading,
        ));
    }

    /// Executes one iteration of the guidance controller.
    ///
    /// # Arguments
    /// * `current_pose` - The current robot pose from the localizer
    /// * `snapshot` - Optional vision snapshot (None means no vision data)
    /// * `current_time_nanos` - Current monotonic time for timeout tracking
    ///
    /// # Returns
    /// The guidance output containing the velocity command and confidence status.
    pub fn execute(
        &mut self,
        current_pose: Pose2d,
        snapshot: Option<&VisionSnapshot>,
        current_time_nanos: i64,
    ) -> GuidanceOutput {
        let tgt = match self.target {
            Some(t) => t,
            None => return GuidanceOutput::zero(),
        };

        // Check confidence and staleness
        let conf = snapshot.map(|s| s.overall_confidence).unwrap_or(0.0);
        let snapshot_age_ms = if let Some(s) = snapshot {
            current_time_nanos.wrapping_sub(s.timestamp_nanos) as f64 / 1e6
        } else {
            f64::INFINITY
        };
        let stale = !snapshot_age_ms.is_finite()
            || snapshot_age_ms < 0.0
            || snapshot_age_ms > VisionTuning::CONF_STALE_AFTER_MS;
        self.confidence_ok = conf >= VisionTuning::GUIDANCE_CONFIDENCE_FLOOR && !stale;

        // Check if this is a fresh, new snapshot (timestamp > last accepted)
        // Uses wrapping comparison for signed timestamps
        let is_fresh_snapshot = snapshot
            .map(|s| s.timestamp_nanos > self.last_snapshot_nanos && !stale)
            .unwrap_or(false);

        if !self.confidence_ok {
            self.settle_frames = 0;
            return GuidanceOutput::zero();
        }

        // Compute error: body-frame twist from current to target
        // err = tgt - current_pose gives the error twist in body frame:
        // - err.line.x = forward error (+x forward when facing current heading)
        // - err.line.y = strafe error (+y left in body frame)
        // - err.angle = heading error (radians, CCW is positive)
        let err = tgt - current_pose;

        // Rate limiter helper - limits change to ±rate per call
        fn limit(old: f64, new: f64, rate: f64) -> f64 {
            old + (new - old).signum() * (new - old).abs().min(rate)
        }

        // Compute forward power (err.line.x = forward error)
        let forward = limit(
            self.last_forward,
            (VisionTuning::GUIDANCE_K_FORWARD * err.line.x).clamp(
                -VisionTuning::GUIDANCE_MAX_FORWARD_POWER,
                VisionTuning::GUIDANCE_MAX_FORWARD_POWER,
            ),
            VisionTuning::GUIDANCE_RATE_LIMIT,
        );

        // Compute strafe power (err.line.y = strafe error - positive is left)
        let strafe = limit(
            self.last_strafe,
            (VisionTuning::GUIDANCE_K_STRAFE * err.line.y).clamp(
                -VisionTuning::GUIDANCE_MAX_STRAFE_POWER,
                VisionTuning::GUIDANCE_MAX_STRAFE_POWER,
            ),
            VisionTuning::GUIDANCE_RATE_LIMIT,
        );

        // Compute turn power (err.angle is in radians, convert to degrees for gain)
        let turn = limit(
            self.last_turn,
            (VisionTuning::GUIDANCE_K_TURN * err.angle.to_degrees()).clamp(
                -VisionTuning::GUIDANCE_MAX_TURN_POWER,
                VisionTuning::GUIDANCE_MAX_TURN_POWER,
            ),
            VisionTuning::GUIDANCE_RATE_LIMIT,
        );

        self.last_forward = forward;
        self.last_strafe = strafe;
        self.last_turn = turn;

        let velocity = PoseVelocity2d::new(forward, strafe, turn);

        // Check if within tolerance for settle frames
        let pos_err = (err.line.x * err.line.x + err.line.y * err.line.y).sqrt();
        let heading_err_deg = err.angle.to_degrees().abs();

        let in_tolerance = pos_err <= VisionTuning::GUIDANCE_POS_TOLERANCE_IN
            && heading_err_deg <= VisionTuning::GUIDANCE_HEADING_TOLERANCE_DEG;

        // Only increment settle_frames for fresh, new snapshots
        // Duplicate timestamps do not advance settling
        if is_fresh_snapshot {
            self.last_snapshot_nanos = snapshot.unwrap().timestamp_nanos;
        }

        self.settle_frames = if in_tolerance {
            self.settle_frames
                .saturating_add(if is_fresh_snapshot { 1 } else { 0 })
        } else {
            0
        };

        GuidanceOutput::with_velocity(velocity, true)
    }

    /// Returns true if the controller has completed.
    ///
    /// Completion occurs when either:
    /// - The required number of consecutive in-tolerance frames have been reached
    /// - The timeout has elapsed (4 seconds from start)
    ///
    /// Requires `execute` to have been called at least once.
    pub fn done(&self, current_time_nanos: i64) -> bool {
        if self.settle_frames >= VisionTuning::GUIDANCE_SETTLE_FRAMES as usize {
            return true;
        }
        let elapsed_ms = current_time_nanos.wrapping_sub(self.begin_nanos) as f64 / 1e6;
        elapsed_ms >= VisionTuning::GUIDANCE_TIMEOUT_MS
    }

    /// Clears output state by zeroing the velocity command.
    ///
    /// This should be called when the guidance command is no longer active.
    pub fn end(&mut self) {
        self.target = None;
        self.begin_nanos = 0;
        self.settle_frames = 0;
        self.last_forward = 0.0;
        self.last_strafe = 0.0;
        self.last_turn = 0.0;
        self.confidence_ok = false;
        self.last_snapshot_nanos = 0;
    }

    /// Returns the current target pose, if one has been set.
    pub fn target(&self) -> Option<Pose2d> {
        self.target
    }

    /// Returns the current settle frame count.
    pub fn settle_frames(&self) -> usize {
        self.settle_frames
    }

    /// Returns whether the last execute saw valid vision confidence.
    pub fn confidence_ok(&self) -> bool {
        self.confidence_ok
    }

    /// Returns the total elapsed time in milliseconds since start.
    pub fn elapsed_ms(&self, current_time_nanos: i64) -> f64 {
        current_time_nanos.wrapping_sub(self.begin_nanos) as f64 / 1e6
    }
}

impl Default for VisionGuidanceController {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;
    use std::time::SystemTime;

    const ALPHA: f64 = 1e-9;

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < ALPHA, "{} != {}", a, b);
    }

    fn nanos_now() -> i64 {
        SystemTime::now()
            .duration_since(SystemTime::UNIX_EPOCH)
            .unwrap_or(Duration::ZERO)
            .as_nanos() as i64
    }

    #[test]
    fn start_captures_target_pose_with_zero_offsets() {
        let mut controller = VisionGuidanceController::new();
        let initial_pose = Pose2d::new(1.0, 2.0, 0.5);
        let config = VisionGuidanceConfig::default();

        controller.start(initial_pose, &config, nanos_now());

        let target = controller.target().expect("target should be set");
        close(target.position.x, 1.0);
        close(target.position.y, 2.0);
        close(target.heading.log(), 0.5);
    }

    #[test]
    fn start_applies_pose_offsets_correctly() {
        let initial_pose = Pose2d::new(0.0, 0.0, 0.0);
        let config = VisionGuidanceConfig {
            forward_offset_in: 10.0,
            strafe_offset_in: 5.0,
            heading_offset_deg: 15.0,
        };

        let mut controller = VisionGuidanceController::new();
        controller.start(initial_pose, &config, nanos_now());

        let target = controller.target().expect("target should be set");
        close(target.position.x, 10.0);
        close(target.position.y, 5.0);
        close(target.heading.log(), 15.0_f64.to_radians());
    }

    #[test]
    fn low_confidence_holds_zero_power() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let snapshot = VisionSnapshot::new(nanos_now(), 0.3);

        let output = controller.execute(current_pose, Some(&snapshot), nanos_now());

        assert!(!output.confidence_ok);
        close(output.velocity.linear_vel.x, 0.0);
        close(output.velocity.linear_vel.y, 0.0);
        close(output.velocity.ang_vel, 0.0);
        assert_eq!(controller.settle_frames(), 0);
    }

    #[test]
    fn stale_snapshot_holds_zero_power() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let now = nanos_now();
        // 1000 milliseconds = 1_000_000_000 nanoseconds
        let stale_nanos = now - 1_000_000_000;
        let snapshot = VisionSnapshot::new(stale_nanos, 1.0);

        let output = controller.execute(current_pose, Some(&snapshot), now);

        assert!(!output.confidence_ok);
        close(output.velocity.linear_vel.x, 0.0);
        close(output.velocity.linear_vel.y, 0.0);
        close(output.velocity.ang_vel, 0.0);
    }

    #[test]
    fn future_snapshot_holds_zero_power() {
        let mut controller = VisionGuidanceController::new();
        let pose = Pose2d::default();
        let now = nanos_now();
        controller.start(pose, &VisionGuidanceConfig::default(), now);
        let snapshot = VisionSnapshot::new(now.wrapping_add(1), 1.0);

        let output = controller.execute(pose, Some(&snapshot), now);

        assert!(!output.confidence_ok);
        close(output.velocity.linear_vel.x, 0.0);
        close(output.velocity.linear_vel.y, 0.0);
        close(output.velocity.ang_vel, 0.0);
    }

    #[test]
    fn missing_snapshot_holds_zero_power() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let output = controller.execute(current_pose, None, nanos_now());

        assert!(!output.confidence_ok);
        close(output.velocity.linear_vel.x, 0.0);
        close(output.velocity.linear_vel.y, 0.0);
        close(output.velocity.ang_vel, 0.0);
    }

    #[test]
    fn proportional_movement_on_error_is_rate_limited_first_frame() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let execute_pose = Pose2d::new(1.0, 0.0, 0.0);
        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);

        // With rate limiting from 0.0, first change is limited to 0.05
        let output = controller.execute(execute_pose, Some(&snapshot), nanos_now());

        close(output.velocity.linear_vel.x, -0.05);
        close(output.velocity.linear_vel.y, 0.0);
        close(output.velocity.ang_vel, 0.0);
    }

    #[test]
    fn proportional_movement_accumulates_after_rate_limited_frames() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let execute_pose = Pose2d::new(1.0, 0.0, 0.0);
        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);

        // First execute - rate limited
        let _output1 = controller.execute(execute_pose, Some(&snapshot), nanos_now());
        // Second execute - should continue toward limit
        let output2 = controller.execute(execute_pose, Some(&snapshot), nanos_now());

        // After two frames: -0.05 - 0.05 = -0.10 (reached target)
        close(output2.velocity.linear_vel.x, -0.10);
    }

    #[test]
    fn rate_limiting_constrains_velocity_changes() {
        let target_pose = Pose2d::new(1000.0, 0.0, 0.0);
        let current_pose = Pose2d::default();

        let mut controller = VisionGuidanceController::new();
        controller.target = Some(target_pose);
        controller.begin_nanos = nanos_now();
        controller.confidence_ok = true;
        controller.last_forward = 0.5;
        controller.last_strafe = 0.3;
        controller.last_turn = 0.4;

        let output = controller.execute(
            current_pose,
            Some(&VisionSnapshot::new(nanos_now(), 1.0)),
            nanos_now(),
        );

        // Forward should be rate-limited from 0.5 toward the clamped value
        // K_FORWARD * err.x = 0.10 * 1000 = 100, clamped to 0.25
        // Rate limit of 0.05: 0.5 - 0.05 = 0.45 (since 100 > 0.25)
        close(output.velocity.linear_vel.x, 0.45);
    }

    #[test]
    fn settle_frames_increments_on_in_tolerance() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);

        let output = controller.execute(current_pose, Some(&snapshot), nanos_now());

        assert_eq!(controller.settle_frames(), 1);
        assert!(output.confidence_ok);
    }

    #[test]
    fn settle_frames_resets_on_out_of_tolerance() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);
        controller.execute(current_pose, Some(&snapshot), nanos_now());
        assert_eq!(controller.settle_frames(), 1);

        let far_pose = Pose2d::new(2.0, 0.0, 0.0);
        controller.execute(far_pose, Some(&snapshot), nanos_now());
        assert_eq!(controller.settle_frames(), 0);
    }

    #[test]
    fn done_returns_true_after_settle_frames() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        let base_time = nanos_now();
        controller.start(current_pose, &config, base_time);

        // Use fresh snapshots for each increment (simulating real camera frames)
        for i in 0..VisionTuning::GUIDANCE_SETTLE_FRAMES as usize {
            let now = base_time + (i as i64) * 1_000_000;
            let snapshot = VisionSnapshot::new(now, 1.0);
            controller.execute(current_pose, Some(&snapshot), now);
        }

        assert!(
            controller.done(base_time + VisionTuning::GUIDANCE_SETTLE_FRAMES as i64 * 1_000_000)
        );
    }

    #[test]
    fn single_snapshot_cannot_complete_settling() {
        // One snapshot with the same timestamp cannot increment settle_frames multiple times
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let now = nanos_now();
        let snapshot = VisionSnapshot::new(now, 1.0);

        // Simulate 5 control loops with the SAME UP capture timestamp
        for _ in 0..5 {
            controller.execute(current_pose, Some(&snapshot), now);
        }

        // Should NOT complete - only 1 frame counted from the unique timestamp
        assert_eq!(controller.settle_frames(), 1);
        assert!(!controller.done(nanos_now()));
    }

    #[test]
    fn newer_valid_snapshots_can_complete_settling() {
        // Multiple fresh snapshots (each with strictly newer timestamp) can complete settling
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        // Use incrementing timestamps to simulate fresh captures
        let base_time = nanos_now();
        for i in 0..VisionTuning::GUIDANCE_SETTLE_FRAMES as usize {
            let snapshot = VisionSnapshot::new(base_time + (i as i64) * 1_000_000, 1.0);
            controller.execute(
                current_pose,
                Some(&snapshot),
                base_time + (i as i64) * 2_000_000,
            );
        }

        assert_eq!(
            controller.settle_frames(),
            VisionTuning::GUIDANCE_SETTLE_FRAMES as usize
        );
        assert!(controller.done(nanos_now()));
    }

    #[test]
    fn end_resets_duplicate_tracking() {
        // end() should reset last_snapshot_nanos so a later start/run cycle works correctly
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);
        controller.execute(current_pose, Some(&snapshot), nanos_now());
        assert_eq!(controller.settle_frames(), 1);

        // End the controller
        controller.end();

        // Start again - should reset timestamp tracking
        controller.start(current_pose, &config, nanos_now());

        // Same snapshot should now be accepted (fresh timestamp > 0)
        let new_snapshot = VisionSnapshot::new(nanos_now(), 1.0);
        controller.execute(current_pose, Some(&new_snapshot), nanos_now());
        assert_eq!(controller.settle_frames(), 1);
    }

    #[test]
    fn done_returns_true_on_timeout() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        controller.begin_nanos =
            nanos_now() - ((VisionTuning::GUIDANCE_TIMEOUT_MS + 100.0) as i64 * 1_000_000);

        assert!(controller.done(nanos_now()));
    }

    #[test]
    fn end_zeroes_output_state() {
        let mut controller = VisionGuidanceController::new();

        controller.last_forward = 0.5;
        controller.last_strafe = 0.3;
        controller.last_turn = 0.4;
        controller.last_snapshot_nanos = 12345;

        controller.end();

        close(controller.last_forward, 0.0);
        close(controller.last_strafe, 0.0);
        close(controller.last_turn, 0.0);
        assert_eq!(controller.last_snapshot_nanos, 0);
    }

    #[test]
    fn executes_without_target_returns_zero() {
        let mut controller = VisionGuidanceController::new();

        let current_pose = Pose2d::default();
        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);

        let output = controller.execute(current_pose, Some(&snapshot), nanos_now());

        assert!(!output.confidence_ok);
        close(output.velocity.linear_vel.x, 0.0);
        close(output.velocity.linear_vel.y, 0.0);
        close(output.velocity.ang_vel, 0.0);
    }

    #[test]
    fn power_capped_at_max_values() {
        let target_pose = Pose2d::new(1000.0, 1000.0, 3.14159);
        let current_pose = Pose2d::default();

        let mut controller = VisionGuidanceController::new();
        controller.target = Some(target_pose);
        controller.begin_nanos = nanos_now();
        controller.confidence_ok = true;

        let output = controller.execute(
            current_pose,
            Some(&VisionSnapshot::new(nanos_now(), 1.0)),
            nanos_now(),
        );

        assert!(
            output.velocity.linear_vel.x.abs() <= VisionTuning::GUIDANCE_MAX_FORWARD_POWER + 1e-9
        );
        assert!(
            output.velocity.linear_vel.y.abs() <= VisionTuning::GUIDANCE_MAX_STRAFE_POWER + 1e-9
        );
        assert!(output.velocity.ang_vel.abs() <= VisionTuning::GUIDANCE_MAX_TURN_POWER + 1e-9);
    }

    #[test]
    fn negative_error_goes_in_opposite_direction() {
        let config = VisionGuidanceConfig::default();
        let mut controller = VisionGuidanceController::new();
        controller.start(Pose2d::new(0.0, 0.0, 0.0), &config, nanos_now());

        let execute_pose = Pose2d::new(1.0, 0.0, 0.0);
        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);

        let output = controller.execute(execute_pose, Some(&snapshot), nanos_now());

        close(output.velocity.linear_vel.x, -0.05);
    }

    #[test]
    fn turn_power_is_rate_limited_first_frame() {
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig {
            heading_offset_deg: 180.0,
            ..Default::default()
        };

        let mut controller = VisionGuidanceController::new();
        controller.start(current_pose, &config, nanos_now());

        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);
        let now = nanos_now();

        let output = controller.execute(Pose2d::default(), Some(&snapshot), now);

        // turn = K_TURN * heading_error_deg = 0.02 * 180 = 3.6, clamped to 0.20
        // But rate limiting from 0.0 gives 0.05
        close(output.velocity.ang_vel, 0.05);
    }

    #[test]
    fn settle_frames_resets_on_negative_confidence() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();

        controller.start(current_pose, &config, nanos_now());

        let snapshot = VisionSnapshot::new(nanos_now(), 1.0);
        controller.execute(current_pose, Some(&snapshot), nanos_now());
        assert_eq!(controller.settle_frames(), 1);

        let low_conf_snapshot = VisionSnapshot::new(nanos_now(), 0.3);
        controller.execute(current_pose, Some(&low_conf_snapshot), nanos_now());
        assert_eq!(controller.settle_frames(), 0);
    }

    #[test]
    fn confidence_boundary_at_floor() {
        let mut controller = VisionGuidanceController::new();
        let current_pose = Pose2d::default();
        let config = VisionGuidanceConfig::default();
        controller.start(current_pose, &config, nanos_now());

        let snapshot = VisionSnapshot::new(nanos_now(), VisionTuning::GUIDANCE_CONFIDENCE_FLOOR);
        let output = controller.execute(current_pose, Some(&snapshot), nanos_now());

        assert!(output.confidence_ok);
    }

    #[test]
    fn start_with_heading_offset_rotates_target() {
        let current_pose = Pose2d::new(0.0, 0.0, 1.0);
        let config = VisionGuidanceConfig {
            heading_offset_deg: 90.0,
            ..Default::default()
        };

        let mut controller = VisionGuidanceController::new();
        controller.start(current_pose, &config, nanos_now());

        let target = controller.target().expect("target should be set");
        let expected_heading = 1.0 + 90.0_f64.to_radians();
        close(target.heading.log(), expected_heading);
    }

    #[test]
    fn strafe_offset_applied_correctly_at_angle() {
        let current_pose = Pose2d::new(0.0, 0.0, 45.0_f64.to_radians());
        let config = VisionGuidanceConfig {
            forward_offset_in: 0.0,
            strafe_offset_in: 10.0,
            heading_offset_deg: 0.0,
        };

        let mut controller = VisionGuidanceController::new();
        controller.start(current_pose, &config, nanos_now());

        let target = controller.target().expect("target should be set");
        close(target.position.x, -10.0 * 45.0_f64.to_radians().sin());
        close(target.position.y, 10.0 * 45.0_f64.to_radians().cos());
    }
}
