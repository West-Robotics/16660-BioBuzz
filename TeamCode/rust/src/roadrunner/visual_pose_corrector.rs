//! Confidence-gated visual odometry corrections for Road Runner localization.
//!
//! This is relative, start-pose-anchored dead reckoning, not absolute field
//! localization. Clones share the estimator so an orchestrator can retain a
//! handle for camera updates after attaching another clone to `MecanumDrive`.

use std::collections::{BTreeSet, VecDeque};
use std::ops::Deref;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use crate::vision::config::{
    CameraId, CameraObservation, PUSH_FUSION_MAX_GAIN, PUSH_FUSION_MAX_STEP_DEG,
    PUSH_FUSION_MAX_STEP_IN, RobotMotionDelta, VisionConfig, VisionSnapshot, VisionState,
    VisionTuning,
};

use super::geometry::{Pose2d, PoseVelocity2d, Twist2d, Vector2d};
use super::localizer::PoseCorrector;

const RR_POSE_HISTORY_CAPACITY: usize = 128;
const RR_POSE_HISTORY_RETENTION_NANOS: i64 = 1_000_000_000;

/// A drained UP queue plus continuity metadata from its producer.
///
/// Dereferencing to a slice keeps existing consumers source-compatible while ensuring a
/// bounded-queue overflow cannot be mistaken for a complete sequence of visual motions.
#[derive(Debug, Clone, Default)]
pub struct UpObservationBatch {
    observations: Vec<CameraObservation>,
    discontinuous: bool,
}

impl UpObservationBatch {
    pub(crate) fn new(observations: Vec<CameraObservation>, discontinuous: bool) -> Self {
        Self {
            observations,
            discontinuous,
        }
    }

    pub fn is_discontinuous(&self) -> bool {
        self.discontinuous
    }
}

impl Deref for UpObservationBatch {
    type Target = [CameraObservation];

    fn deref(&self) -> &Self::Target {
        &self.observations
    }
}

/// Observation input accepted by [`VisualPoseCorrector::update_up_observations`].
/// Plain slices and arrays are continuous; a drained [`UpObservationBatch`] also
/// reports producer-side drops.
pub trait UpObservationSource {
    fn observations(&self) -> &[CameraObservation];

    fn is_discontinuous(&self) -> bool {
        false
    }
}

impl UpObservationSource for UpObservationBatch {
    fn observations(&self) -> &[CameraObservation] {
        &self.observations
    }

    fn is_discontinuous(&self) -> bool {
        self.discontinuous
    }
}

impl UpObservationSource for [CameraObservation] {
    fn observations(&self) -> &[CameraObservation] {
        self
    }
}

impl UpObservationSource for Vec<CameraObservation> {
    fn observations(&self) -> &[CameraObservation] {
        self
    }
}

impl<const N: usize> UpObservationSource for [CameraObservation; N] {
    fn observations(&self) -> &[CameraObservation] {
        self
    }
}

#[derive(Debug, Clone, Copy)]
struct TimestampedPose {
    timestamp_nanos: i64,
    pose: Pose2d,
}

#[derive(Debug)]
struct EstimatorState {
    state: VisionState,
    state_entered_nanos: i64,
    last_switch_nanos: i64,
    last_good_vision_nanos: i64,
    usable_vision_since_nanos: i64,
    visual_pose: Pose2d,
    up_last_consumed_nanos: i64,
    front_last_consumed_nanos: i64,
    vision_lost_since_nanos: i64,
    overall_confidence: f64,
    fused_motion: Option<RobotMotionDelta>,
    correction_pending: bool,
    correction_capture_nanos: i64,
    visual_reseed_capture_nanos: Option<i64>,
    rr_pose_history: VecDeque<TimestampedPose>,
    is_being_pushed: bool,
    latest_snapshot: Option<VisionSnapshot>,
}

impl EstimatorState {
    fn new(initial_pose: Pose2d) -> Self {
        Self {
            state: VisionState::Searching,
            state_entered_nanos: 0,
            last_switch_nanos: 0,
            last_good_vision_nanos: 0,
            usable_vision_since_nanos: 0,
            visual_pose: initial_pose,
            up_last_consumed_nanos: 0,
            front_last_consumed_nanos: 0,
            vision_lost_since_nanos: 0,
            overall_confidence: 0.0,
            fused_motion: None,
            correction_pending: false,
            correction_capture_nanos: 0,
            visual_reseed_capture_nanos: None,
            rr_pose_history: VecDeque::with_capacity(RR_POSE_HISTORY_CAPACITY),
            is_being_pushed: false,
            latest_snapshot: None,
        }
    }

    fn seed(&mut self, rr_pose: Pose2d) {
        self.visual_pose = rr_pose;
        self.up_last_consumed_nanos = 0;
        self.front_last_consumed_nanos = 0;
        self.vision_lost_since_nanos = 0;
        self.correction_pending = false;
        self.correction_capture_nanos = 0;
        self.visual_reseed_capture_nanos = None;
        self.rr_pose_history.clear();
    }

    fn record_rr_pose(&mut self, timestamp_nanos: i64, pose: Pose2d) {
        if self
            .rr_pose_history
            .back()
            .is_some_and(|sample| timestamp_nanos < sample.timestamp_nanos)
        {
            // A backwards control clock cannot be aligned safely with camera captures.
            self.rr_pose_history.clear();
        }
        if self
            .rr_pose_history
            .back()
            .is_some_and(|sample| timestamp_nanos == sample.timestamp_nanos)
        {
            // update() records the pre-localizer pose and correct() then replaces it
            // with the post-localizer pose at the same control timestamp.
            self.rr_pose_history.back_mut().expect("checked above").pose = pose;
        } else {
            self.rr_pose_history.push_back(TimestampedPose {
                timestamp_nanos,
                pose,
            });
        }
        while self.rr_pose_history.len() > RR_POSE_HISTORY_CAPACITY
            || self.rr_pose_history.front().is_some_and(|sample| {
                timestamp_nanos.saturating_sub(sample.timestamp_nanos)
                    > RR_POSE_HISTORY_RETENTION_NANOS
            })
        {
            self.rr_pose_history.pop_front();
        }
    }

    fn rr_pose_at(&self, timestamp_nanos: i64) -> Option<Pose2d> {
        let mut before = None;
        for sample in &self.rr_pose_history {
            if sample.timestamp_nanos == timestamp_nanos {
                return Some(sample.pose);
            }
            if sample.timestamp_nanos < timestamp_nanos {
                before = Some(*sample);
                continue;
            }
            let before = before?;
            let after = *sample;
            let interval = after.timestamp_nanos - before.timestamp_nanos;
            if interval <= 0 {
                return None;
            }
            let fraction = (timestamp_nanos - before.timestamp_nanos) as f64 / interval as f64;
            let delta = after.pose.minus_exp(before.pose).log();
            return Some(
                before
                    .pose
                    .plus(Twist2d::new(delta.line * fraction, delta.angle * fraction)),
            );
        }
        None
    }

    fn resolve_visual_reseed(&mut self) {
        let Some(capture_nanos) = self.visual_reseed_capture_nanos else {
            return;
        };
        if let Some(rr_pose) = self.rr_pose_at(capture_nanos) {
            self.visual_pose = rr_pose;
            self.visual_reseed_capture_nanos = None;
        }
    }

    fn mark_up_discontinuity(&mut self, observations: &[CameraObservation]) {
        self.correction_pending = false;
        self.correction_capture_nanos = 0;
        self.fused_motion = None;
        let newest_capture_nanos = observations
            .iter()
            .map(|observation| observation.timestamp_nanos)
            .max();
        if let Some(capture_nanos) =
            newest_capture_nanos.filter(|capture| *capture > self.up_last_consumed_nanos)
        {
            // The rejected motion is consumed only for ordering. Re-anchor at its
            // capture-time RR pose before accepting the next visual delta.
            self.up_last_consumed_nanos = capture_nanos;
            self.visual_reseed_capture_nanos = Some(capture_nanos);
        }
    }

    fn update(
        &mut self,
        now_nanos: i64,
        rr_pose: Pose2d,
        up_observation: Option<&CameraObservation>,
        front_observation: Option<&CameraObservation>,
    ) -> VisionSnapshot {
        self.record_rr_pose(now_nanos, rr_pose);
        self.resolve_visual_reseed();
        let up = fresh(up_observation, now_nanos);
        let front = fresh(front_observation, now_nanos);

        self.overall_confidence = match (up, front) {
            (Some(up), Some(front)) => {
                let strong = up.confidence.max(front.confidence);
                let weak = up.confidence.min(front.confidence);
                (strong + 0.5 * weak) / 1.5
            }
            (Some(observation), None) | (None, Some(observation)) => observation.confidence,
            (None, None) => 0.0,
        };

        // Translation and heading have separate weights because their validity
        // depends on different camera geometry.
        let mut motion = MotionAccumulator::default();
        let mut active_cameras = BTreeSet::new();
        let mut up_consumed_nanos = None;
        let mut front_consumed_nanos = None;
        if self.visual_reseed_capture_nanos.is_none() {
            up_consumed_nanos = accumulate_camera(
                up,
                CameraId::Up,
                &mut self.up_last_consumed_nanos,
                &mut motion,
                &mut active_cameras,
            );
            front_consumed_nanos = accumulate_camera(
                front,
                CameraId::Front,
                &mut self.front_last_consumed_nanos,
                &mut motion,
                &mut active_cameras,
            );
        }

        let any_contribution = motion.translation_weight > 0.0 || motion.heading_weight > 0.0;
        // A duplicate or invalid observation may still be fresh enough to maintain
        // confidence, but it must not authorize pulling fresh encoder motion back
        // toward the previously integrated visual pose.
        self.correction_pending = any_contribution;
        self.correction_capture_nanos = if any_contribution {
            up_consumed_nanos
                .max(front_consumed_nanos)
                .unwrap_or(now_nanos)
        } else {
            0
        };
        self.fused_motion = any_contribution.then(|| RobotMotionDelta {
            dx_in: if motion.translation_weight > 0.0 {
                motion.dx_in / motion.translation_weight
            } else {
                0.0
            },
            dy_in: if motion.translation_weight > 0.0 {
                motion.dy_in / motion.translation_weight
            } else {
                0.0
            },
            d_heading_rad: if motion.heading_weight > 0.0 {
                motion.d_heading_rad / motion.heading_weight
            } else {
                0.0
            },
            confidence: self.overall_confidence,
            timestamp_nanos: now_nanos,
            valid: true,
        });

        if let Some(delta) = self.fused_motion {
            self.visual_pose = self.visual_pose.plus(Twist2d::new(
                Vector2d::new(delta.dx_in, delta.dy_in),
                delta.d_heading_rad,
            ));
            self.last_good_vision_nanos = now_nanos;
        }

        if any_contribution {
            self.vision_lost_since_nanos = 0;
        } else if self.vision_lost_since_nanos == 0 {
            self.vision_lost_since_nanos = now_nanos;
        } else if ms_between(self.vision_lost_since_nanos, now_nanos)
            >= VisionTuning::FUSION_RESEED_MS
        {
            self.visual_pose = rr_pose;
        }

        self.update_state(now_nanos);

        let snapshot = VisionSnapshot {
            timestamp_nanos: now_nanos,
            up: up.cloned(),
            front: front.cloned(),
            state: self.state,
            overall_confidence: self.overall_confidence,
            fused_motion: self.fused_motion,
            visual_pose_x_in: self.visual_pose.position.x,
            visual_pose_y_in: self.visual_pose.position.y,
            visual_pose_heading_rad: self.visual_pose.heading.log(),
            active_cameras,
        };
        self.latest_snapshot = Some(snapshot.clone());
        snapshot
    }

    fn update_state(&mut self, now_nanos: i64) {
        if self.state_entered_nanos == 0 {
            self.state_entered_nanos = now_nanos;
            self.last_switch_nanos = now_nanos;
        }
        let dwell_ok =
            ms_between(self.last_switch_nanos, now_nanos) >= VisionTuning::STATE_DWELL_MS;

        let usable_vision = self.overall_confidence >= VisionTuning::FUSION_MIN_CONFIDENCE;
        if usable_vision {
            if self.usable_vision_since_nanos == 0 {
                self.usable_vision_since_nanos = now_nanos;
            }
        } else {
            self.usable_vision_since_nanos = 0;
        }
        let recovered_for_ms = if usable_vision {
            ms_between(self.usable_vision_since_nanos, now_nanos)
        } else {
            0.0
        };
        let lost_for_ms = if usable_vision {
            0.0
        } else {
            ms_between(self.last_good_vision_nanos, now_nanos)
        };

        if !dwell_ok {
            return;
        }

        let next_state = match self.state {
            VisionState::Searching => {
                if self.overall_confidence >= VisionTuning::STATE_ACQUIRE_CONFIDENCE {
                    VisionState::Acquiring
                } else {
                    self.state
                }
            }
            VisionState::Acquiring => {
                if self.overall_confidence >= VisionTuning::STATE_TRACK_CONFIDENCE {
                    VisionState::Tracking
                } else if self.overall_confidence
                    < VisionTuning::STATE_ACQUIRE_CONFIDENCE - VisionTuning::STATE_DROP_MARGIN
                {
                    VisionState::Searching
                } else {
                    self.state
                }
            }
            VisionState::Tracking => {
                if self.overall_confidence >= VisionTuning::STATE_HIGH_CONFIDENCE {
                    VisionState::HighConfidence
                } else if self.overall_confidence
                    < VisionTuning::STATE_TRACK_CONFIDENCE - VisionTuning::STATE_DROP_MARGIN
                {
                    VisionState::Acquiring
                } else {
                    self.state
                }
            }
            VisionState::HighConfidence => {
                if self.overall_confidence
                    < VisionTuning::STATE_HIGH_CONFIDENCE - VisionTuning::STATE_DROP_MARGIN
                {
                    VisionState::Tracking
                } else {
                    self.state
                }
            }
            VisionState::Lost => {
                if recovered_for_ms >= VisionTuning::STATE_RECOVER_MS {
                    VisionState::Recovering
                } else {
                    self.state
                }
            }
            VisionState::Recovering => {
                if self.overall_confidence >= VisionTuning::STATE_TRACK_CONFIDENCE {
                    VisionState::Tracking
                } else if lost_for_ms >= VisionTuning::STATE_LOST_AFTER_MS {
                    VisionState::Lost
                } else {
                    self.state
                }
            }
        };

        let final_state = if self.state != VisionState::Lost
            && lost_for_ms >= VisionTuning::STATE_LOST_AFTER_MS
        {
            VisionState::Lost
        } else {
            next_state
        };

        if final_state != self.state {
            self.state = final_state;
            self.state_entered_nanos = now_nanos;
            self.last_switch_nanos = now_nanos;
        }
    }

    fn correct(
        &mut self,
        rr_pose: Pose2d,
        _rr_velocity: Option<PoseVelocity2d>,
        timestamp_nanos: i64,
    ) -> Pose2d {
        self.record_rr_pose(timestamp_nanos, rr_pose);
        self.resolve_visual_reseed();
        if !self.correction_pending {
            return rr_pose;
        }

        let trusting = matches!(
            self.state,
            VisionState::Tracking | VisionState::HighConfidence | VisionState::Recovering
        );
        if !trusting || self.overall_confidence < VisionTuning::FUSION_MIN_CONFIDENCE {
            return rr_pose;
        }

        if self.state_entered_nanos == 0
            || ms_between(self.state_entered_nanos, timestamp_nanos) < VisionTuning::STATE_DWELL_MS
        {
            return rr_pose;
        }

        let capture_nanos = self.correction_capture_nanos;
        let Some(capture_rr_pose) = self.rr_pose_at(capture_nanos) else {
            // Never compare an old camera pose with a newer encoder pose. Keep
            // integration blocked until a later discontinuous batch provides an anchor.
            self.correction_pending = false;
            self.visual_reseed_capture_nanos = Some(capture_nanos);
            self.visual_pose = rr_pose;
            return rr_pose;
        };
        let error = self.visual_pose - capture_rr_pose;
        if error.angle.abs() > VisionTuning::FUSION_MAX_ERR_DEG.to_radians()
            || error.line.x.hypot(error.line.y) > VisionTuning::FUSION_MAX_ERR_IN
        {
            self.visual_pose = rr_pose;
            self.correction_pending = false;
            return rr_pose;
        }

        let (max_gain, max_step_in, max_step_deg) = if self.is_being_pushed {
            (
                PUSH_FUSION_MAX_GAIN,
                PUSH_FUSION_MAX_STEP_IN,
                PUSH_FUSION_MAX_STEP_DEG,
            )
        } else {
            (
                VisionTuning::FUSION_MAX_GAIN,
                VisionTuning::FUSION_MAX_STEP_IN,
                VisionTuning::FUSION_MAX_STEP_DEG,
            )
        };
        let weight = max_gain.min(self.overall_confidence * max_gain);
        let capped_line = Vector2d::new(
            (weight * error.line.x).clamp(-max_step_in, max_step_in),
            (weight * error.line.y).clamp(-max_step_in, max_step_in),
        );
        let max_step_rad = max_step_deg.to_radians();
        let capped_angle = (weight * error.angle).clamp(-max_step_rad, max_step_rad);

        self.correction_pending = false;
        self.correction_capture_nanos = 0;
        let corrected_capture = capture_rr_pose.plus(Twist2d::new(capped_line, capped_angle));
        // Preserve the encoder motion measured after capture while applying the
        // capture-time correction to the robot's field-frame trajectory.
        corrected_capture * capture_rr_pose.inverse() * rr_pose
    }
}

#[derive(Debug, Default)]
struct MotionAccumulator {
    translation_weight: f64,
    heading_weight: f64,
    dx_in: f64,
    dy_in: f64,
    d_heading_rad: f64,
}

fn accumulate_camera(
    observation: Option<&CameraObservation>,
    calibration_camera: CameraId,
    last_consumed_nanos: &mut i64,
    accumulated: &mut MotionAccumulator,
    active_cameras: &mut BTreeSet<CameraId>,
) -> Option<i64> {
    let Some(observation) = observation else {
        return None;
    };
    if observation.confidence < VisionTuning::FUSION_MIN_CONFIDENCE {
        return None;
    }
    let Some(delta) = observation.motion else {
        return None;
    };
    if !delta.valid || delta.timestamp_nanos <= *last_consumed_nanos {
        return None;
    }

    let extrinsics = VisionConfig::calibration_for(calibration_camera).extrinsics;
    let translation_weight = observation.confidence * extrinsics.translation_trust;
    let heading_weight = observation.confidence * extrinsics.heading_trust;
    accumulated.translation_weight += translation_weight;
    accumulated.dx_in += translation_weight * delta.dx_in;
    accumulated.dy_in += translation_weight * delta.dy_in;
    accumulated.heading_weight += heading_weight;
    accumulated.d_heading_rad += heading_weight * delta.d_heading_rad;
    active_cameras.insert(observation.camera_id);
    *last_consumed_nanos = delta.timestamp_nanos;
    Some(delta.timestamp_nanos)
}

fn fresh(observation: Option<&CameraObservation>, now_nanos: i64) -> Option<&CameraObservation> {
    let observation = observation?;
    let age_ms = ms_between(observation.timestamp_nanos, now_nanos);
    (age_ms >= 0.0 && age_ms <= VisionTuning::CONF_STALE_AFTER_MS).then_some(observation)
}

fn up_batch_is_continuous(
    last_consumed_nanos: i64,
    now_nanos: i64,
    observations: &[CameraObservation],
) -> bool {
    let mut previous_capture_nanos = None;
    let mut has_new = false;
    let mut has_replayed = false;
    for observation in observations {
        if fresh(Some(observation), now_nanos).is_none()
            || previous_capture_nanos
                .is_some_and(|previous| observation.timestamp_nanos <= previous)
        {
            return false;
        }
        if observation.motion.is_some_and(|motion| {
            motion.valid && motion.timestamp_nanos != observation.timestamp_nanos
        }) {
            return false;
        }
        has_new |= observation.timestamp_nanos > last_consumed_nanos;
        has_replayed |= observation.timestamp_nanos <= last_consumed_nanos;
        previous_capture_nanos = Some(observation.timestamp_nanos);
    }
    // Replaying an entirely consumed batch is harmless. Mixing a consumed prefix
    // with a new suffix is not: the missing interval cannot be distinguished from a drop.
    !(has_new && has_replayed)
}

fn ms_between(start_nanos: i64, end_nanos: i64) -> f64 {
    (end_nanos - start_nanos) as f64 / 1e6
}

/// Production hybrid visual pose estimator and Road Runner corrector.
///
/// `update` consumes each camera motion at most once. Corrections are returned
/// only after a trusting state has dwelled long enough, and are confidence
/// scaled, component-wise clamped, and rejected when the visual/RR jump is too
/// large. All clones refer to the same state.
#[derive(Debug, Clone)]
pub struct VisualPoseCorrector {
    inner: Arc<Mutex<EstimatorState>>,
}

impl VisualPoseCorrector {
    /// Creates an estimator whose visual dead reckoning starts at `initial_pose`.
    pub fn new(initial_pose: Pose2d) -> Self {
        Self {
            inner: Arc::new(Mutex::new(EstimatorState::new(initial_pose))),
        }
    }

    fn lock(&self) -> MutexGuard<'_, EstimatorState> {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Re-anchors visual odometry and allows both cameras' next motions to be consumed.
    /// State, confidence, and push status deliberately remain unchanged.
    pub fn seed(&self, rr_pose: Pose2d) {
        self.lock().seed(rr_pose);
    }

    /// Fuses fresh observations, integrates visual odometry, and advances the state machine.
    /// Call once per control-loop iteration, before Road Runner pose correction.
    pub fn update(
        &self,
        now_nanos: i64,
        rr_pose: Pose2d,
        up_observation: Option<&CameraObservation>,
        front_observation: Option<&CameraObservation>,
    ) -> VisionSnapshot {
        self.lock()
            .update(now_nanos, rr_pose, up_observation, front_observation)
    }

    /// Fuse a drained sequence of UP observations in capture order before one correction.
    ///
    /// Every fresh, valid, previously unconsumed motion is integrated exactly once.
    /// Correction is armed only if the last update in the sequence consumed a new valid
    /// contribution, so a trailing RANSAC failure cannot correct against earlier motion.
    pub fn update_up_observations<B: UpObservationSource + ?Sized>(
        &self,
        now_nanos: i64,
        rr_pose: Pose2d,
        source: &B,
    ) -> VisionSnapshot {
        let observations = source.observations();
        let mut state = self.lock();
        state.record_rr_pose(now_nanos, rr_pose);
        state.resolve_visual_reseed();
        if source.is_discontinuous()
            || state.visual_reseed_capture_nanos.is_some()
            || !up_batch_is_continuous(state.up_last_consumed_nanos, now_nanos, observations)
        {
            let snapshot = state.update(now_nanos, rr_pose, None, None);
            state.mark_up_discontinuity(observations);
            return snapshot;
        }

        let mut snapshot = None;
        for observation in observations {
            snapshot = Some(state.update(now_nanos, rr_pose, Some(observation), None));
        }
        snapshot.unwrap_or_else(|| state.update(now_nanos, rr_pose, None, None))
    }

    pub fn latest_snapshot(&self) -> Option<VisionSnapshot> {
        self.lock().latest_snapshot.clone()
    }

    pub fn current_state(&self) -> VisionState {
        self.lock().state
    }

    pub fn confidence(&self) -> f64 {
        self.lock().overall_confidence
    }

    pub fn visual_pose(&self) -> Pose2d {
        self.lock().visual_pose
    }

    pub fn fused_motion(&self) -> Option<RobotMotionDelta> {
        self.lock().fused_motion
    }

    pub fn set_is_being_pushed(&self, is_being_pushed: bool) {
        self.lock().is_being_pushed = is_being_pushed;
    }

    pub fn is_being_pushed(&self) -> bool {
        self.lock().is_being_pushed
    }
}

impl Default for VisualPoseCorrector {
    fn default() -> Self {
        Self::new(Pose2d::default())
    }
}

impl PoseCorrector for VisualPoseCorrector {
    fn correct(
        &mut self,
        rr_pose: Pose2d,
        rr_velocity: Option<PoseVelocity2d>,
        timestamp_nanos: i64,
    ) -> Pose2d {
        self.lock().correct(rr_pose, rr_velocity, timestamp_nanos)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: i64 = 1_000_000_000;
    const DWELL: i64 = VisionTuning::STATE_DWELL_MS as i64 * 1_000_000;

    fn observation(
        camera_id: CameraId,
        timestamp_nanos: i64,
        confidence: f64,
        dx_in: f64,
        dy_in: f64,
        d_heading_rad: f64,
    ) -> CameraObservation {
        CameraObservation {
            camera_id,
            timestamp_nanos,
            fps: 30.0,
            detected_count: 40,
            tracked_count: 40,
            inlier_count: 40,
            outlier_count: 0,
            ransac_ok: true,
            inlier_ratio: 1.0,
            mean_track_error_px: 0.0,
            confidence,
            motion: Some(RobotMotionDelta {
                dx_in,
                dy_in,
                d_heading_rad,
                confidence,
                timestamp_nanos,
                valid: true,
            }),
            features: Vec::new(),
            landmarks: Vec::new(),
        }
    }

    fn update_pair(
        corrector: &VisualPoseCorrector,
        now_nanos: i64,
        confidence: f64,
        dx_in: f64,
        dy_in: f64,
        d_heading_rad: f64,
    ) -> VisionSnapshot {
        let up = observation(
            CameraId::Up,
            now_nanos,
            confidence,
            dx_in,
            dy_in,
            d_heading_rad,
        );
        let front = observation(
            CameraId::Front,
            now_nanos,
            confidence,
            100.0,
            100.0,
            d_heading_rad,
        );
        corrector.update(now_nanos, Pose2d::default(), Some(&up), Some(&front))
    }

    fn tracking_corrector(
        confidence: f64,
        dx_in: f64,
        dy_in: f64,
        d_heading_rad: f64,
    ) -> VisualPoseCorrector {
        let corrector = VisualPoseCorrector::default();
        for step in 0..=2 {
            update_pair(
                &corrector,
                START + step * DWELL,
                confidence,
                dx_in,
                dy_in,
                d_heading_rad,
            );
        }
        assert_eq!(corrector.current_state(), VisionState::Tracking);
        corrector
    }

    fn correct_at(
        corrector: &VisualPoseCorrector,
        rr_pose: Pose2d,
        timestamp_nanos: i64,
    ) -> Pose2d {
        let mut attached = corrector.clone();
        attached.correct(rr_pose, None, timestamp_nanos)
    }

    fn close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-9,
            "expected {expected}, got {actual}"
        );
    }

    fn assert_pose(actual: Pose2d, expected: Pose2d) {
        close(actual.position.x, expected.position.x);
        close(actual.position.y, expected.position.y);
        close(actual.heading.log(), expected.heading.log());
    }

    #[test]
    fn stale_future_and_low_confidence_observations_are_rejected() {
        let initial = Pose2d::new(4.0, -2.0, 0.3);
        let corrector = VisualPoseCorrector::new(initial);
        let stale = observation(CameraId::Up, START - 500_000_001, 1.0, 8.0, 0.0, 0.0);
        let snapshot = corrector.update(START, initial, Some(&stale), None);
        assert!(snapshot.up.is_none());
        assert!(snapshot.fused_motion.is_none());
        assert_eq!(corrector.confidence(), 0.0);
        assert_pose(corrector.visual_pose(), initial);

        let future = observation(CameraId::Up, START + 1, 1.0, 8.0, 0.0, 0.0);
        let snapshot = corrector.update(START, initial, Some(&future), None);
        assert!(snapshot.up.is_none());
        assert_pose(corrector.visual_pose(), initial);

        let low = VisualPoseCorrector::new(initial);
        for step in 0..=1 {
            let up = observation(CameraId::Up, START + step * DWELL, 0.30, 8.0, 0.0, 0.0);
            let front = observation(CameraId::Front, START + step * DWELL, 0.30, 8.0, 0.0, 0.0);
            let snapshot = low.update(START + step * DWELL, initial, Some(&up), Some(&front));
            assert!(snapshot.fused_motion.is_none());
            assert!(snapshot.active_cameras.is_empty());
        }
        // With no good motion by 1.4 s, legacy's LOST override wins over ACQUIRING.
        assert_eq!(low.current_state(), VisionState::Lost);
        assert_pose(low.visual_pose(), initial);
        assert_pose(correct_at(&low, initial, START + 2 * DWELL), initial);
    }

    #[test]
    fn stale_or_low_confidence_updates_block_an_already_tracking_corrector() {
        let rr_pose = Pose2d::default();
        let stale = tracking_corrector(1.0, 0.5, 0.0, 0.0);
        let visual_before = stale.visual_pose();
        let stale_observation = observation(
            CameraId::Up,
            START + 2 * DWELL - 400_000_001,
            1.0,
            10.0,
            0.0,
            0.0,
        );
        let now = START + 2 * DWELL + 100_000_000;
        stale.update(now, rr_pose, Some(&stale_observation), None);
        assert_eq!(stale.confidence(), 0.0);
        assert_pose(stale.visual_pose(), visual_before);
        assert_pose(correct_at(&stale, rr_pose, now), rr_pose);

        let low = tracking_corrector(1.0, 0.5, 0.0, 0.0);
        let visual_before = low.visual_pose();
        let low_observation = observation(CameraId::Up, now, 0.30, 10.0, 0.0, 0.0);
        low.update(now, rr_pose, Some(&low_observation), None);
        close(low.confidence(), 0.30);
        assert_pose(low.visual_pose(), visual_before);
        assert_pose(correct_at(&low, rr_pose, now), rr_pose);
    }

    #[test]
    fn trusting_state_must_dwell_before_correcting() {
        let corrector = VisualPoseCorrector::default();
        let rr_pose = Pose2d::default();
        for step in 0..=2 {
            update_pair(&corrector, START + step * DWELL, 1.0, 0.25, 0.0, 0.0);
        }
        let tracking_since = START + 2 * DWELL;
        assert_eq!(corrector.current_state(), VisionState::Tracking);
        assert_pose(correct_at(&corrector, rr_pose, tracking_since), rr_pose);
        assert_pose(
            correct_at(&corrector, rr_pose, tracking_since + DWELL - 1),
            rr_pose,
        );

        let corrected = correct_at(&corrector, rr_pose, tracking_since + DWELL);
        close(corrected.position.x, 0.15);
    }

    #[test]
    fn excessive_translation_or_heading_jumps_reseed_instead_of_correcting() {
        let rr_pose = Pose2d::new(1.0, 2.0, 0.1);
        let translation = tracking_corrector(1.0, 5.0, 0.0, 0.0);
        let corrected = correct_at(&translation, rr_pose, START + 3 * DWELL);
        assert_pose(corrected, rr_pose);
        assert_pose(translation.visual_pose(), rr_pose);

        let heading = tracking_corrector(1.0, 0.0, 0.0, 10.0_f64.to_radians());
        let corrected = correct_at(&heading, rr_pose, START + 3 * DWELL);
        assert_pose(corrected, rr_pose);
        assert_pose(heading.visual_pose(), rr_pose);
    }

    #[test]
    fn correction_steps_are_bounded_per_component() {
        let rr_pose = Pose2d::default();
        let translation = tracking_corrector(1.0, 2.0, -2.0, 0.0);
        let corrected = correct_at(&translation, rr_pose, START + 3 * DWELL);
        close(corrected.position.x, VisionTuning::FUSION_MAX_STEP_IN);
        close(corrected.position.y, -VisionTuning::FUSION_MAX_STEP_IN);

        let heading = tracking_corrector(1.0, 0.0, 0.0, 4.0_f64.to_radians());
        let corrected = correct_at(&heading, rr_pose, START + 3 * DWELL);
        close(
            corrected.heading.log(),
            VisionTuning::FUSION_MAX_STEP_DEG.to_radians(),
        );
    }

    #[test]
    fn confidence_scales_correction_gain() {
        let rr_pose = Pose2d::default();
        let medium = tracking_corrector(0.5, 0.25, 0.0, 0.0);
        let high = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let medium_correction = correct_at(&medium, rr_pose, START + 3 * DWELL);
        let high_correction = correct_at(&high, rr_pose, START + 3 * DWELL);
        close(medium_correction.position.x, 0.075);
        close(high_correction.position.x, 0.15);
        close(
            high_correction.position.x / medium_correction.position.x,
            2.0,
        );
    }

    #[test]
    fn push_mode_uses_separate_stronger_gains_and_limits() {
        let rr_pose = Pose2d::default();
        let normal = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let pushed = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        pushed.set_is_being_pushed(true);
        assert!(pushed.is_being_pushed());

        let normal_correction = correct_at(&normal, rr_pose, START + 3 * DWELL);
        let pushed_correction = correct_at(&pushed, rr_pose, START + 3 * DWELL);
        close(normal_correction.position.x, 0.15);
        close(pushed_correction.position.x, 0.75 * PUSH_FUSION_MAX_GAIN);
        assert!(pushed_correction.position.x > normal_correction.position.x);
        assert!(pushed_correction.position.x <= PUSH_FUSION_MAX_STEP_IN);
    }

    #[test]
    fn visual_motion_is_dead_reckoned_once_and_reseeded_after_sustained_loss() {
        let initial = Pose2d::new(2.0, 3.0, -0.2);
        let corrector = VisualPoseCorrector::new(initial);
        let up = observation(CameraId::Up, START, 1.0, 1.0, 0.0, 0.0);
        let front = observation(CameraId::Front, START, 1.0, 100.0, 100.0, 0.0);
        corrector.update(START, initial, Some(&up), Some(&front));
        let after_motion = corrector.visual_pose();
        let expected = initial.plus(Twist2d::new(Vector2d::new(1.0, 0.0), 0.0));
        assert_pose(after_motion, expected);

        corrector.update(START + 100_000_000, initial, Some(&up), Some(&front));
        assert_pose(corrector.visual_pose(), after_motion);
        assert!(corrector.fused_motion().is_none());

        let rr_pose = Pose2d::new(-4.0, 5.0, 0.4);
        corrector.update(START + 2_600_000_000, rr_pose, None, None);
        assert_pose(corrector.visual_pose(), rr_pose);
    }

    #[test]
    fn up_only_confidence_reaches_high_confidence_without_front_camera() {
        let corrector = VisualPoseCorrector::default();
        for step in 0..=3 {
            let timestamp = START + step * DWELL;
            let up = observation(CameraId::Up, timestamp, 1.0, 0.25, 0.0, 0.0);
            let snapshot = corrector.update(timestamp, Pose2d::default(), Some(&up), None);
            close(snapshot.overall_confidence, 1.0);
        }

        assert_eq!(corrector.current_state(), VisionState::HighConfidence);
        assert_pose(corrector.visual_pose(), Pose2d::new(1.0, 0.0, 0.0));
    }

    #[test]
    fn up_only_lower_confidence_motion_is_not_diluted_or_discarded() {
        let initial = Pose2d::new(2.0, -1.0, 0.0);
        let corrector = VisualPoseCorrector::new(initial);
        let up = observation(CameraId::Up, START, 0.5, 1.2, -0.4, 0.0);
        let snapshot = corrector.update(START, initial, Some(&up), None);

        close(snapshot.overall_confidence, 0.5);
        let motion = snapshot.fused_motion.expect("UP-only motion should fuse");
        close(motion.confidence, 0.5);
        close(motion.dx_in, 1.2);
        close(motion.dy_in, -0.4);
        assert!(snapshot.active_cameras.contains(&CameraId::Up));
        assert_pose(corrector.visual_pose(), Pose2d::new(3.2, -1.4, 0.0));
    }

    #[test]
    fn two_queued_valid_observations_are_integrated_exactly_once() {
        let initial = Pose2d::new(1.0, 2.0, 0.0);
        let corrector = VisualPoseCorrector::new(initial);
        let first = observation(CameraId::Up, START, 1.0, 1.0, 0.25, 0.0);
        let second = observation(CameraId::Up, START + 1_000_000, 1.0, 2.0, 0.5, 0.0);
        let observations = [first, second];

        corrector.update_up_observations(START + 1_000_000, initial, &observations);
        let expected = initial.plus(Twist2d::new(Vector2d::new(3.0, 0.75), 0.0));
        assert_pose(corrector.visual_pose(), expected);

        corrector.update_up_observations(START + 2_000_000, initial, &observations);
        // Replayed queue entries must not integrate a second time.
        assert_pose(corrector.visual_pose(), expected);
        assert!(corrector.fused_motion().is_none());
    }

    #[test]
    fn duplicate_observation_does_not_correct_new_encoder_motion() {
        let corrector = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let visual_before = corrector.visual_pose();
        let rr_pose = Pose2d::new(0.5, 0.0, 0.0);
        let now = START + 3 * DWELL;
        let duplicate = observation(CameraId::Up, START + 2 * DWELL, 1.0, 0.25, 0.0, 0.0);
        let snapshot = corrector.update(now, rr_pose, Some(&duplicate), None);

        close(snapshot.overall_confidence, 1.0);
        assert!(snapshot.fused_motion.is_none());
        assert_pose(corrector.visual_pose(), visual_before);
        assert_pose(correct_at(&corrector, rr_pose, now), rr_pose);
    }

    #[test]
    fn invalid_motion_update_does_not_correct_new_encoder_motion() {
        let corrector = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let visual_before = corrector.visual_pose();
        let rr_pose = Pose2d::new(0.5, 0.0, 0.0);
        let now = START + 3 * DWELL;
        let mut invalid = observation(CameraId::Up, now, 1.0, 5.0, 0.0, 0.0);
        invalid.ransac_ok = false;
        invalid.motion = None;
        let snapshot = corrector.update(now, rr_pose, Some(&invalid), None);

        close(snapshot.overall_confidence, 1.0);
        assert!(snapshot.fused_motion.is_none());
        assert_pose(corrector.visual_pose(), visual_before);
        assert_pose(correct_at(&corrector, rr_pose, now), rr_pose);
    }

    #[test]
    fn trailing_invalid_observation_blocks_correction_but_preserves_earlier_motion() {
        let corrector = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let visual_before = corrector.visual_pose();
        let rr_pose = Pose2d::new(0.5, 0.0, 0.0);
        let now = START + 3 * DWELL;
        let valid = observation(CameraId::Up, now - 1_000_000, 1.0, 0.5, 0.0, 0.0);
        let mut invalid = observation(CameraId::Up, now, 1.0, 0.0, 0.0, 0.0);
        invalid.ransac_ok = false;
        invalid.motion = None;

        let snapshot = corrector.update_up_observations(now, rr_pose, &[valid, invalid]);
        let expected_visual = visual_before.plus(Twist2d::new(Vector2d::new(0.5, 0.0), 0.0));
        assert_pose(corrector.visual_pose(), expected_visual);
        assert!(snapshot.fused_motion.is_none());
        assert_pose(correct_at(&corrector, rr_pose, now), rr_pose);
    }

    #[test]
    fn overflowed_up_batch_rejects_suffix_and_reseeds_before_next_motion() {
        let corrector = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let rr_pose = Pose2d::default();
        let now = START + 3 * DWELL;
        let batch = UpObservationBatch::new(
            vec![
                observation(CameraId::Up, now - 2_000_000, 1.0, 10.0, 0.0, 0.0),
                observation(CameraId::Up, now - 1_000_000, 1.0, 20.0, 0.0, 0.0),
            ],
            true,
        );

        let snapshot = corrector.update_up_observations(now, rr_pose, &batch);
        assert!(snapshot.fused_motion.is_none());
        assert_pose(correct_at(&corrector, rr_pose, now), rr_pose);
        assert_pose(corrector.visual_pose(), rr_pose);

        let next = observation(CameraId::Up, now + 1_000_000, 1.0, 0.5, 0.0, 0.0);
        corrector.update_up_observations(now + 1_000_000, rr_pose, &[next.clone()]);
        assert_pose(corrector.visual_pose(), Pose2d::new(0.5, 0.0, 0.0));
        corrector.update_up_observations(now + 2_000_000, rr_pose, &[next]);
        // Recovery must preserve once-only consumption.
        assert_pose(corrector.visual_pose(), Pose2d::new(0.5, 0.0, 0.0));
    }

    #[test]
    fn stale_prefix_invalidates_the_whole_up_batch_not_only_the_prefix() {
        let corrector = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let rr_pose = Pose2d::default();
        let now = START + 3 * DWELL;
        let stale = observation(CameraId::Up, now - 500_000_001, 1.0, 10.0, 0.0, 0.0);
        let fresh_suffix = observation(CameraId::Up, now - 1_000_000, 1.0, 20.0, 0.0, 0.0);

        let snapshot = corrector.update_up_observations(now, rr_pose, &[stale, fresh_suffix]);
        assert!(snapshot.fused_motion.is_none());
        assert_pose(correct_at(&corrector, rr_pose, now), rr_pose);
        assert_pose(corrector.visual_pose(), rr_pose);

        let next = observation(CameraId::Up, now + 1_000_000, 1.0, 0.25, 0.0, 0.0);
        corrector.update_up_observations(now + 1_000_000, rr_pose, &[next]);
        assert_pose(corrector.visual_pose(), Pose2d::new(0.25, 0.0, 0.0));
    }

    #[test]
    fn out_of_order_up_batch_is_rejected_before_any_motion_is_integrated() {
        let corrector = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let rr_pose = Pose2d::default();
        let now = START + 3 * DWELL;
        let newer = observation(CameraId::Up, now - 1_000_000, 1.0, 10.0, 0.0, 0.0);
        let older = observation(CameraId::Up, now - 2_000_000, 1.0, 20.0, 0.0, 0.0);

        let snapshot = corrector.update_up_observations(now, rr_pose, &[newer, older]);
        assert!(snapshot.fused_motion.is_none());
        assert_pose(correct_at(&corrector, rr_pose, now), rr_pose);
        assert_pose(corrector.visual_pose(), rr_pose);
    }

    #[test]
    fn moving_robot_with_matching_delayed_visual_motion_is_not_corrected() {
        let corrector = VisualPoseCorrector::default();
        for step in 0..=2 {
            let timestamp = START + step * DWELL;
            let rr_pose = Pose2d::new(step as f64, 0.0, 0.0);
            let motion = if step == 0 { 0.0 } else { 1.0 };
            let up = observation(CameraId::Up, timestamp, 1.0, motion, 0.0, 0.0);
            corrector.update(timestamp, rr_pose, Some(&up), None);
        }
        assert_eq!(corrector.current_state(), VisionState::Tracking);

        let now = START + 3 * DWELL;
        let capture = now - 50_000_000;
        let rr_at_update = Pose2d::new(3.0, 0.0, 0.0);
        // Capture is 87.5% of the way from the RR pose x=2 to x=3.
        let delayed = observation(CameraId::Up, capture, 1.0, 0.875, 0.0, 0.0);
        corrector.update(now, rr_at_update, Some(&delayed), None);
        assert_eq!(corrector.current_state(), VisionState::HighConfidence);
        close(corrector.visual_pose().position.x, 2.875);

        let correction_time = now + DWELL + 100_000_000;
        let current_rr = Pose2d::new(4.25, 0.0, 0.0);
        assert_pose(
            correct_at(&corrector, current_rr, correction_time),
            current_rr,
        );
    }

    #[test]
    fn correction_without_matching_capture_history_fails_closed_and_recovers() {
        let corrector = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let rr_pose = Pose2d::default();
        let correction_time = START + 2 * DWELL + RR_POSE_HISTORY_RETENTION_NANOS + 1;
        assert_pose(correct_at(&corrector, rr_pose, correction_time), rr_pose);

        // The unavailable old anchor blocks this next delta too. It becomes the new
        // capture-time anchor rather than being integrated onto incomplete motion.
        let next = observation(
            CameraId::Up,
            correction_time + 1_000_000,
            1.0,
            10.0,
            0.0,
            0.0,
        );
        corrector.update_up_observations(correction_time + 1_000_000, rr_pose, &[next]);
        assert_pose(
            correct_at(&corrector, rr_pose, correction_time + 1_000_000),
            rr_pose,
        );
        assert_pose(corrector.visual_pose(), rr_pose);

        let valid = observation(
            CameraId::Up,
            correction_time + 2_000_000,
            1.0,
            0.5,
            0.0,
            0.0,
        );
        corrector.update_up_observations(correction_time + 2_000_000, rr_pose, &[valid]);
        assert_pose(corrector.visual_pose(), Pose2d::new(0.5, 0.0, 0.0));
    }

    #[test]
    fn shared_handle_updates_the_attached_corrector() {
        let corrector = tracking_corrector(1.0, 0.25, 0.0, 0.0);
        let mut attached = corrector.clone();
        let corrected = attached.correct(Pose2d::default(), None, START + 3 * DWELL);
        close(corrected.position.x, 0.15);
        assert_eq!(
            corrector.latest_snapshot().unwrap().state,
            VisionState::Tracking
        );
    }
}
