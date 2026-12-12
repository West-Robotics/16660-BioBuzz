//! Neural network components for BallBuzz robot.
//!
//! This module contains pure-Rust implementations of:
//! - Shot outcome predictor (tiny MLP, pure Rust)
//! - Neural referee (authority ladder enforcement)
//! - Detection data structures (TFLite boundary types)
//!
//! TFLite execution is kept behind raw tensor boundaries for Java adapter interop.

use crate::autonomy::Sighting;
use crate::globals::{
    NN_AGREE_EMA_ALPHA, NN_DETECT_CONFIDENCE, NN_DETECT_IOU, NN_GHOST_RATE_LIMIT, NN_LABELS,
    NN_REF_MARGIN, NN_REF_STALE_MS, NnMode,
};
use crate::vision::neural_measurements::{
    NeuralIngestStatus, NeuralMeasurementStream, NeuralSnapshot,
};

// ============================================================================
// Detection types - raw TFLite output boundary types
// ============================================================================

/// Single detection from the neural detector.
///
/// Raw output from TFLite tensor: left, top, width, height in full-frame pixels,
/// plus class ID and confidence score.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detection {
    /// Class ID (index into NN_LABELS)
    pub label_id: usize,
    /// Confidence score (0.0 to 1.0)
    pub confidence: f64,
    /// Bounding box in full-frame pixel coordinates: left, top, width, height
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
}

impl Detection {
    /// Returns the label string for this detection.
    #[inline]
    pub fn label(&self) -> &'static str {
        NN_LABELS.get(self.label_id).copied().unwrap_or("?")
    }

    /// Center X coordinate in pixels
    #[inline]
    pub fn center_x(&self) -> f64 {
        self.x + self.w / 2.0
    }

    /// Center Y coordinate in pixels
    #[inline]
    pub fn center_y(&self) -> f64 {
        self.y + self.h / 2.0
    }
}

// ============================================================================
// Production sighting fusion
// ============================================================================

/// A legacy sighting plus its optional center in full-frame camera pixels.
///
/// Pixel coordinates must come from the same camera image as the neural boxes.
/// A sighting without pixels can still pass through OFF/ADVISORY and stale
/// modes, but it cannot corroborate a neural detection.
#[derive(Debug, Clone, PartialEq)]
pub struct SightingTarget {
    pub sighting: Sighting,
    screen_center_px: Option<(f64, f64)>,
}

impl SightingTarget {
    /// Wraps a sighting with an optional, finite full-frame pixel center.
    /// Invalid coordinates are treated as absent rather than fabricated.
    pub fn new(sighting: Sighting, screen_center_px: Option<(f64, f64)>) -> Self {
        let screen_center_px = screen_center_px.filter(|(x, y)| x.is_finite() && y.is_finite());
        Self {
            sighting,
            screen_center_px,
        }
    }

    /// Wraps a producer sighting with its measured full-frame pixel center.
    pub fn with_screen_center(sighting: Sighting, screen_x: f64, screen_y: f64) -> Self {
        Self::new(sighting, Some((screen_x, screen_y)))
    }

    /// Returns the measured full-frame pixel center, if one was transported.
    pub fn screen_center_px(&self) -> Option<(f64, f64)> {
        self.screen_center_px
    }

    pub fn into_sighting(self) -> Sighting {
        self.sighting
    }

    /// Builds a neural target from real ground projection supplied by the camera adapter.
    ///
    /// The projected sighting supplies distance, bearing, position sigma, and
    /// clipping. Neural-owned fields are always taken from the detection: label,
    /// capture time, full-frame box area, target kind, and pixel center. Invalid
    /// geometry is rejected instead of becoming an actionable world-model target.
    pub fn from_neural_projection(
        detection: &Detection,
        capture_time_nanos: i64,
        mut projected: Sighting,
    ) -> Option<Self> {
        if detection.label_id >= NN_LABELS.len()
            || capture_time_nanos <= 0
            || !detection.x.is_finite()
            || !detection.y.is_finite()
            || !detection.w.is_finite()
            || !detection.h.is_finite()
            || detection.w <= 0.0
            || detection.h <= 0.0
            || !projected.distance_cm.is_finite()
            || projected.distance_cm <= 0.0
            || !projected.bearing_deg.is_finite()
            || !projected.position_sigma_cm.is_finite()
            || projected.position_sigma_cm <= 0.0
        {
            return None;
        }
        projected.label = detection.label().to_owned();
        projected.capture_time_nanos = capture_time_nanos;
        projected.contour_area = detection.w * detection.h;
        projected.is_ball = detection.label() != "Flower";
        Some(Self::with_screen_center(
            projected,
            detection.center_x(),
            detection.center_y(),
        ))
    }
}

impl From<Sighting> for SightingTarget {
    /// Wraps a legacy sighting without inventing pixel coordinates.
    fn from(sighting: Sighting) -> Self {
        Self::new(sighting, None)
    }
}

/// Result of one production fusion update.
#[derive(Debug, Clone, PartialEq)]
pub struct NeuralFusionResult {
    pub sightings: Vec<Sighting>,
    pub ingest_status: NeuralIngestStatus,
}

// ============================================================================
// Shot Predictor - tiny MLP for shot outcome prediction
// ============================================================================

fn parse_shot_model_values(record: &str, name: &str, count: usize) -> Result<Vec<f64>, String> {
    let fields = record.split('\u{1f}').collect::<Vec<_>>();
    if fields.len() != count {
        return Err(format!("{name} must contain {count} values"));
    }
    fields
        .into_iter()
        .map(|field| {
            let value = field
                .parse::<f64>()
                .map_err(|error| format!("invalid {name}: {error}"))?;
            if value.is_finite() {
                Ok(value)
            } else {
                Err(format!("{name} must be finite"))
            }
        })
        .collect()
}

/// Shot predictor state: the tiny MLP loaded from JSON by the adapter.
pub struct ShotPredictor {
    available: bool,
    w1: Vec<[f64; 3]>,
    b1: Vec<f64>,
    w2: Vec<f64>,
    b2: f64,
    mean: [f64; 3],
    std: [f64; 3],
}

impl ShotPredictor {
    /// Creates a new shot predictor, not yet loaded.
    pub fn new() -> Self {
        Self {
            available: false,
            w1: Vec::new(),
            b1: Vec::new(),
            w2: Vec::new(),
            b2: 0.0,
            mean: [0.0; 3],
            std: [0.0; 3],
        }
    }

    /// Initializes the shot predictor with pre-parsed weights.
    ///
    /// Returns whether the model has a consistent, non-empty hidden layer.
    /// Invalid models are unavailable and [Self::p_hit] returns `None` rather
    /// than panicking or silently dropping output weights.
    pub fn init(
        &mut self,
        mean: [f64; 3],
        std: [f64; 3],
        w1: Vec<[f64; 3]>,
        b1: Vec<f64>,
        w2: Vec<f64>,
        b2: f64,
    ) -> bool {
        let valid = !w1.is_empty() && b1.len() == w1.len() && w2.len() == w1.len();
        self.mean = mean;
        self.std = std;
        self.w1 = w1;
        self.b1 = b1;
        self.w2 = w2;
        self.b2 = b2;
        self.available = valid;
        valid
    }

    pub fn init_from_records(
        &mut self,
        mean_record: &str,
        std_record: &str,
        neuron_records: &[&str],
        b2_record: &str,
    ) -> Result<bool, String> {
        let mean = parse_shot_model_values(mean_record, "shotModel.mean", 3)?;
        let std = parse_shot_model_values(std_record, "shotModel.std", 3)?;
        let mut w1 = Vec::with_capacity(neuron_records.len());
        let mut b1 = Vec::with_capacity(neuron_records.len());
        let mut w2 = Vec::with_capacity(neuron_records.len());
        for record in neuron_records {
            let neuron = parse_shot_model_values(record, "shotModel.neuron", 5)?;
            w1.push([neuron[0], neuron[1], neuron[2]]);
            b1.push(neuron[3]);
            w2.push(neuron[4]);
        }
        let b2 = parse_shot_model_values(b2_record, "shotModel.b2", 1)?[0];
        Ok(self.init(
            mean.try_into().unwrap(),
            std.try_into().unwrap(),
            w1,
            b1,
            w2,
            b2,
        ))
    }

    pub fn init_from_batch(&mut self, batch: &crate::batch::Batch) -> Result<bool, String> {
        let neurons = batch.get_all("shotModel.neuron");
        if neurons.is_empty() {
            return Ok(false);
        }
        let required = |key| {
            batch
                .get(key)
                .ok_or_else(|| format!("missing {key} for shotModel.neuron"))
        };
        self.init_from_records(
            required("shotModel.mean")?,
            required("shotModel.std")?,
            &neurons,
            required("shotModel.b2")?,
        )
    }

    /// Returns true if a model is loaded and ready.
    #[inline]
    pub fn is_available(&self) -> bool {
        self.available
    }

    /// Predicts P(hit) for the given shot parameters.
    /// Returns None if model not loaded.
    #[inline]
    pub fn p_hit(&self, distance_cm: f64, rpm: f64, battery_volts: f64) -> Option<f64> {
        if !self.available {
            return None;
        }

        let x = [
            (distance_cm - self.mean[0]) / self.std[0],
            (rpm - self.mean[1]) / self.std[1],
            (battery_volts - self.mean[2]) / self.std[2],
        ];

        let mut z2 = self.b2;
        for ((row, &bias), &output_weight) in self.w1.iter().zip(&self.b1).zip(&self.w2) {
            let z = row[0] * x[0] + row[1] * x[1] + row[2] * x[2] + bias;
            z2 += output_weight * tanh(z);
        }
        Some(sigmoid(z2))
    }

    /// Adjusts RPM based on shot prediction.
    ///
    /// ADVISORY and OFF leave RPM unchanged. REFEREE applies a single bounded
    /// multiplicative nudge in the direction that improves predicted P(hit)
    /// when confidence is below `min_confidence`. Logging remains an adapter
    /// responsibility.
    #[inline]
    pub fn adjust_rpm(
        &mut self,
        rpm: f64,
        distance_cm: f64,
        battery_volts: f64,
        mode: NnMode,
        min_confidence: f64,
        max_adjust: f64,
    ) -> f64 {
        if distance_cm <= 0.0 || !self.available {
            return rpm;
        }
        if !max_adjust.is_finite() || max_adjust <= 0.0 {
            return rpm;
        }
        let max_adjust = max_adjust.min(1.0);

        let Some(p) = self.p_hit(distance_cm, rpm, battery_volts) else {
            return rpm;
        };
        if mode != NnMode::Referee || p >= min_confidence {
            return rpm;
        }

        let eps = rpm * 0.01;
        if eps == 0.0 || !eps.is_finite() {
            return rpm;
        }
        let p_up = self
            .p_hit(distance_cm, rpm + eps, battery_volts)
            .unwrap_or(p);
        let grad = (p_up - p) / eps;
        if grad == 0.0 || !grad.is_finite() {
            return rpm;
        }

        let dir = if grad > 0.0 { 1.0 } else { -1.0 };
        rpm * (1.0 + dir * max_adjust)
    }
}

impl Default for ShotPredictor {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// Neural Referee - authority ladder enforcement
// ============================================================================

/// Neural referee state and statistics.
///
/// Capture and observation timestamps use the same monotonic nanosecond domain
/// as [crate::blackbox::monotonic_nanos]. Java adapters can instead pass their
/// normalized `captureTimeNanos` and observation time to the deterministic
/// `*_at` methods.
pub struct NeuralReferee {
    latest_list: Vec<Detection>,
    latest_capture_nanos: Option<i64>,
    inference_ms: f64,
    ghost_ema: f64,
    hsv_killed_ema: f64,
    demoted: bool,
}

impl Default for NeuralReferee {
    fn default() -> Self {
        Self::new()
    }
}

impl NeuralReferee {
    /// Creates a new neural referee. With no published frame it is stale.
    pub fn new() -> Self {
        Self {
            latest_list: Vec::new(),
            latest_capture_nanos: None,
            inference_ms: 0.0,
            ghost_ema: 0.0,
            hsv_killed_ema: 0.0,
            demoted: false,
        }
    }

    /// Publishes detections captured at `capture_time_nanos`.
    ///
    /// This is an alias for [Self::publish_at]; neither method substitutes the
    /// publication time for the camera capture time.
    pub fn publish(
        &mut self,
        dets: Vec<Detection>,
        capture_time_nanos: i64,
        inference_ms: Option<f64>,
    ) {
        self.publish_at(dets, capture_time_nanos, inference_ms);
    }

    /// Deterministically publishes detections using their camera timestamp.
    pub fn publish_at(
        &mut self,
        dets: Vec<Detection>,
        capture_time_nanos: i64,
        inference_ms: Option<f64>,
    ) {
        self.latest_list = dets;
        self.latest_capture_nanos = Some(capture_time_nanos);
        if let Some(inference_ms) = inference_ms {
            self.inference_ms = inference_ms;
        }
    }

    pub fn publish_snapshot(&mut self, snapshot: &NeuralSnapshot) {
        let detections = snapshot
            .detections
            .iter()
            .filter_map(|measurement| {
                let label_id = NN_LABELS
                    .iter()
                    .position(|label| *label == measurement.label)?;
                Some(Detection {
                    label_id,
                    confidence: measurement.confidence,
                    x: measurement.left_px,
                    y: measurement.top_px,
                    w: measurement.width_px,
                    h: measurement.height_px,
                })
            })
            .collect();
        self.publish_at(
            detections,
            snapshot.timing.capture_time_nanos,
            Some(snapshot.timing.inference_ms),
        );
    }

    /// Ingests a transported snapshot into a persistent stream and publishes it only once.
    ///
    /// Duplicate, older, missing, and conflicting records never advance the
    /// referee's capture timestamp, detections, inference time, or freshness.
    /// A newer accepted empty snapshot deliberately clears the previous verdict.
    pub fn ingest_snapshot(
        &mut self,
        stream: &mut NeuralMeasurementStream,
        snapshot: Option<NeuralSnapshot>,
    ) -> Result<NeuralIngestStatus, String> {
        let status = stream.ingest(snapshot)?;
        if status == NeuralIngestStatus::Accepted {
            if let Some(snapshot) = stream.latest() {
                self.publish_snapshot(snapshot);
            }
        }
        Ok(status)
    }

    /// Returns the latest detections.
    #[inline]
    pub fn latest(&self) -> &[Detection] {
        &self.latest_list
    }

    /// Returns the latest camera capture timestamp, if a frame was published.
    #[inline]
    pub fn latest_capture_nanos(&self) -> Option<i64> {
        self.latest_capture_nanos
    }

    /// Returns the last reported inference time in milliseconds.
    #[inline]
    pub fn inference_ms(&self) -> f64 {
        self.inference_ms
    }

    /// Returns true if the detector has spoken recently enough to referee.
    #[inline]
    pub fn is_fresh(&self) -> bool {
        self.is_fresh_at(crate::blackbox::monotonic_nanos())
    }

    /// Deterministic freshness check at a monotonic observation timestamp.
    #[inline]
    pub fn is_fresh_at(&self, now_nanos: i64) -> bool {
        let Some(capture_time_nanos) = self.latest_capture_nanos else {
            return false;
        };
        let age_nanos = now_nanos.wrapping_sub(capture_time_nanos);
        capture_time_nanos > 0
            && age_nanos >= 0
            && (age_nanos as f64) < NN_REF_STALE_MS * 1_000_000.0
    }

    /// Resets EMA statistics and auto-demotion, preserving the latest verdict.
    pub fn reset_stats(&mut self) {
        self.ghost_ema = 0.0;
        self.hsv_killed_ema = 0.0;
        self.demoted = false;
    }

    /// Returns the ghost rate statistic (detector-only additions fraction).
    #[inline]
    pub fn ghost_rate(&self) -> f64 {
        self.ghost_ema
    }

    /// Returns the HSV-killed rate statistic (HSV blobs removed fraction).
    #[inline]
    pub fn hsv_killed_rate(&self) -> f64 {
        self.hsv_killed_ema
    }

    /// Returns whether auto-demotion occurred.
    #[inline]
    pub fn is_auto_demoted(&self) -> bool {
        self.demoted
    }

    /// Returns the mode name for telemetry.
    #[inline]
    pub fn mode_name(&self, mode: NnMode) -> &'static str {
        if self.demoted {
            "PRIMARY->REFEREE (auto-demoted)"
        } else {
            match mode {
                NnMode::Off => "OFF",
                NnMode::Advisory => "ADVISORY",
                NnMode::Referee => "REFEREE",
                NnMode::Primary => "PRIMARY",
            }
        }
    }

    /// Applies the authority ladder at the current monotonic time.
    ///
    /// `convert_detection` constructs a target for a detector-only box in
    /// PRIMARY mode. It receives the detection and its original camera capture
    /// timestamp, and returns `None` when ground geometry cannot construct a
    /// target. The callback is not invoked in other modes or for stale/empty
    /// verdicts.
    pub fn filter_targets<T, F>(
        &mut self,
        targets: &[T],
        mode: NnMode,
        convert_detection: F,
    ) -> Vec<T>
    where
        T: Clone + TargetView,
        F: FnMut(&Detection, i64) -> Option<T>,
    {
        self.filter_targets_at(
            targets,
            mode,
            crate::blackbox::monotonic_nanos(),
            convert_detection,
        )
    }

    /// Deterministically applies the authority ladder at `now_nanos`.
    ///
    /// OFF/ADVISORY and stale or empty verdicts pass HSV targets through.
    /// REFEREE returns only corroborated targets. PRIMARY also appends valid,
    /// convertible detector-only targets, updates both agreement EMAs, and
    /// drops those additions on the update that crosses the ghost-rate limit.
    pub fn filter_targets_at<T, F>(
        &mut self,
        targets: &[T],
        mode: NnMode,
        now_nanos: i64,
        mut convert_detection: F,
    ) -> Vec<T>
    where
        T: Clone + TargetView,
        F: FnMut(&Detection, i64) -> Option<T>,
    {
        if matches!(mode, NnMode::Off | NnMode::Advisory) {
            return targets.to_vec();
        }
        if self.latest_list.is_empty() || !self.is_fresh_at(now_nanos) {
            return targets.to_vec();
        }
        let Some(capture_time_nanos) = self.latest_capture_nanos else {
            return targets.to_vec();
        };

        let kept: Vec<T> = targets
            .iter()
            .filter(|target| self.corroborated(*target))
            .cloned()
            .collect();

        let a = NN_AGREE_EMA_ALPHA;
        let removed_ratio = (targets.len() - kept.len()) as f64 / targets.len().max(1) as f64;
        self.hsv_killed_ema += a * (removed_ratio - self.hsv_killed_ema);

        if mode == NnMode::Referee || self.demoted {
            return kept;
        }

        let additions: Vec<T> = self
            .latest_list
            .iter()
            .filter(|detection| detection.label_id < NN_LABELS.len())
            .filter(|detection| {
                targets
                    .iter()
                    .all(|target| !Self::matches_detection(target, detection))
            })
            .filter_map(|detection| convert_detection(detection, capture_time_nanos))
            .collect();

        let ghost_ratio = additions.len() as f64 / self.latest_list.len().max(1) as f64;
        self.ghost_ema += a * (ghost_ratio - self.ghost_ema);
        if !self.demoted && self.ghost_ema > NN_GHOST_RATE_LIMIT {
            self.demoted = true;
            return kept;
        }

        let mut filtered = kept;
        filtered.extend(additions);
        filtered
    }

    /// Checks if a target is corroborated by a detection.
    #[inline]
    fn corroborated<T>(&self, target: &T) -> bool
    where
        T: TargetView,
    {
        self.latest_list
            .iter()
            .any(|detection| Self::matches_detection(target, detection))
    }

    #[inline]
    fn matches_detection<T>(target: &T, detection: &Detection) -> bool
    where
        T: TargetView,
    {
        detection.label() == target.label()
            && target
                .center_pixels()
                .is_some_and(|(center_x, center_y)| Self::inside_box(center_x, center_y, detection))
    }

    #[inline]
    fn inside_box(px: f64, py: f64, detection: &Detection) -> bool {
        let tx = detection.w * (NN_REF_MARGIN - 1.0) / 2.0;
        let ty = detection.h * (NN_REF_MARGIN - 1.0) / 2.0;
        px > detection.x - tx
            && px < detection.x + detection.w + tx
            && py > detection.y - ty
            && py < detection.y + detection.h + ty
    }
}

/// Trait for viewing target properties (label, optional pixel center).
/// Used by NeuralReferee to check corroboration without tight coupling.
pub trait TargetView {
    /// Returns the target's label/identifier string.
    fn label(&self) -> &str;

    /// Returns the measured full-frame center. `None` never corroborates a box.
    fn center_pixels(&self) -> Option<(f64, f64)>;
}

impl TargetView for SightingTarget {
    fn label(&self) -> &str {
        &self.sighting.label
    }

    fn center_pixels(&self) -> Option<(f64, f64)> {
        self.screen_center_px()
    }
}

/// Fuses one tick of legacy sightings with the persistent neural verdict.
///
/// External sightings are merged before native sightings, matching the existing
/// Runtime ordering, and the existing 500 ms legacy freshness rule is applied in
/// every mode. `stream` and `referee` must be retained across ticks. Only an
/// accepted newer snapshot is published to the referee.
///
/// `project_detection` is called only for detector-only targets in fresh PRIMARY
/// mode. It must use real camera geometry and return distance, bearing, position
/// sigma, and clipping in a `Sighting`; neural-owned fields are populated by
/// [SightingTarget::from_neural_projection].
pub fn fuse_neural_sightings_at<F>(
    now_nanos: i64,
    mode: NnMode,
    native_sightings: &[SightingTarget],
    external_sightings: &[SightingTarget],
    snapshot: Option<NeuralSnapshot>,
    stream: &mut NeuralMeasurementStream,
    referee: &mut NeuralReferee,
    mut project_detection: F,
) -> Result<NeuralFusionResult, String>
where
    F: FnMut(&Detection, i64) -> Option<Sighting>,
{
    let ingest_status = referee.ingest_snapshot(stream, snapshot)?;
    let mut targets = external_sightings.to_vec();
    targets.extend_from_slice(native_sightings);
    targets.retain(|target| legacy_sighting_is_fresh(&target.sighting, now_nanos));

    let targets = referee.filter_targets_at(&targets, mode, now_nanos, |detection, capture| {
        let projected = project_detection(detection, capture)?;
        SightingTarget::from_neural_projection(detection, capture, projected)
    });
    Ok(NeuralFusionResult {
        sightings: targets
            .into_iter()
            .map(SightingTarget::into_sighting)
            .collect(),
        ingest_status,
    })
}

fn legacy_sighting_is_fresh(sighting: &Sighting, now_nanos: i64) -> bool {
    sighting.capture_time_nanos == 0 || {
        let age = now_nanos.wrapping_sub(sighting.capture_time_nanos);
        age >= 0 && age <= 500_000_000
    }
}

// ============================================================================
// Detection decoding - TFLite output processing
// ============================================================================

/// Decodes ultralytics-style TFLite output.
///
/// Input tensor shape: [1, S, S, 3] - RGB uint8 image
/// Output format: [1][4+nc][N] - cx, cy, w, h in input pixels, then per-class scores
///
/// Returns detections in full-frame pixel coordinates.
pub fn decode_detections(
    output: &[f32],
    output_shape: &[usize; 3],
    frame_w: f64,
    frame_h: f64,
    input_size: i32,
) -> Vec<Detection> {
    let channels = output_shape[1];
    let n = output_shape[2];
    let num_classes = channels.saturating_sub(4);
    let tensor_len = channels.checked_mul(n);
    if output_shape[0] != 1
        || input_size <= 0
        || num_classes == 0
        || n == 0
        || tensor_len.is_none_or(|len| len > output.len())
    {
        return Vec::new();
    }

    let sx = frame_w / input_size as f64;
    let sy = frame_h / input_size as f64;

    // Raw detections are [cx, cy, w, h, score, class]. The flattened tensor is
    // channel-major: every detection for one channel precedes the next channel.
    let mut raw: Vec<[f64; 6]> = Vec::with_capacity(n);
    for j in 0..n {
        let mut best_score = 0.0;
        let mut best_cls = 0;
        for c in 0..num_classes {
            let score = output[(4 + c) * n + j] as f64;
            if score > best_score {
                best_score = score;
                best_cls = c;
            }
        }
        if best_score < NN_DETECT_CONFIDENCE {
            continue;
        }

        raw.push([
            output[j] as f64 * sx,
            output[n + j] as f64 * sy,
            output[2 * n + j] as f64 * sx,
            output[3 * n + j] as f64 * sy,
            best_score,
            best_cls as f64,
        ]);
    }

    raw.sort_by(|a, b| b[4].total_cmp(&a[4]));

    // Greedy, class-agnostic NMS, matching the Kotlin detector.
    let mut kept: Vec<[f64; 6]> = Vec::new();
    'outer: for candidate in raw {
        for other in &kept {
            let x1 = (candidate[0] - candidate[2] / 2.0).max(other[0] - other[2] / 2.0);
            let y1 = (candidate[1] - candidate[3] / 2.0).max(other[1] - other[3] / 2.0);
            let x2 = (candidate[0] + candidate[2] / 2.0).min(other[0] + other[2] / 2.0);
            let y2 = (candidate[1] + candidate[3] / 2.0).min(other[1] + other[3] / 2.0);
            let intersection = (x2 - x1).max(0.0) * (y2 - y1).max(0.0);
            let union = candidate[2] * candidate[3] + other[2] * other[3] - intersection;
            if union > 0.0 && intersection / union > NN_DETECT_IOU {
                continue 'outer;
            }
        }
        kept.push(candidate);
    }

    kept.into_iter()
        .take(12)
        .map(|it| Detection {
            label_id: it[5] as usize,
            confidence: it[4],
            x: it[0] - it[2] / 2.0,
            y: it[1] - it[3] / 2.0,
            w: it[2],
            h: it[3],
        })
        .collect()
}

/// Converts an RGBA8 image resized to `input_size` square pixels into normalized RGB.
///
/// The input layout is `[r, g, b, a, ...]`; alpha is ignored. The output layout
/// is tightly packed `[r, g, b, ...]`, with each channel in `[0, 1]`. Missing
/// pixels, including an incomplete trailing RGBA pixel, remain zero-filled.
/// Bytes beyond the expected image size are ignored.
pub fn preprocess_image(rgba: &[u8], input_size: usize) -> Vec<f32> {
    let Some(pixel_count) = input_size.checked_mul(input_size) else {
        return Vec::new();
    };
    let Some(float_pixels) = pixel_count.checked_mul(3) else {
        return Vec::new();
    };
    let mut pixels = vec![0.0; float_pixels];

    for (pixel_index, rgba_pixel) in rgba.chunks_exact(4).take(pixel_count).enumerate() {
        let float_index = pixel_index * 3;
        pixels[float_index] = f32::from(rgba_pixel[0]) / 255.0;
        pixels[float_index + 1] = f32::from(rgba_pixel[1]) / 255.0;
        pixels[float_index + 2] = f32::from(rgba_pixel[2]) / 255.0;
    }
    pixels
}

// ============================================================================
// Helper math functions
// ============================================================================

#[inline]
fn tanh(x: f64) -> f64 {
    x.tanh()
}

#[inline]
fn sigmoid(x: f64) -> f64 {
    if x >= 0.0 {
        1.0 / (1.0 + (-x).exp())
    } else {
        let exp = x.exp();
        exp / (1.0 + exp)
    }
}

// ============================================================================
// Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::vision::neural_measurements::{NeuralDetection, NeuralTiming};

    const CAPTURE_NANOS: i64 = 5_000_000_000;
    const FRESH_NANOS: i64 = CAPTURE_NANOS + 100_000_000;
    const STALE_NANOS: i64 = CAPTURE_NANOS + 600_000_000;

    #[test]
    fn shot_predictor_handles_missing_model_gracefully() {
        let predictor = ShotPredictor::new();
        assert!(!predictor.is_available());
        assert!(predictor.p_hit(100.0, 5000.0, 12.0).is_none());
    }

    #[test]
    fn shot_predictor_loads_and_predicts() {
        let mut predictor = ShotPredictor::new();
        predictor.init(
            [100.0, 5000.0, 12.0],
            [50.0, 1000.0, 2.0],
            vec![[0.1, 0.2, 0.3], [0.4, 0.5, 0.6]],
            vec![0.0, 0.0],
            vec![0.5, -0.3],
            0.0,
        );

        assert!(predictor.is_available());

        let p = predictor.p_hit(100.0, 5000.0, 12.0);
        assert!(p.is_some());
        let p = p.unwrap();
        assert!(p > 0.0 && p < 1.0);
    }

    #[test]
    fn shot_predictor_adjusts_rpm_in_referral_mode() {
        let mut predictor = ShotPredictor::new();
        // Zero-centered features and a negative output bias produce low P(hit).
        predictor.init(
            [80.0, 3000.0, 12.0],
            [20.0, 500.0, 1.0],
            vec![[0.5, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 0.5]],
            vec![0.0, 0.0, 0.0],
            vec![1.0, 1.0, 1.0],
            -1.0, // biases output toward 0 so sigmoid gives ~0.5
        );

        // At low confidence, RPM should be adjusted
        let rpm = 3000.0;
        let adjusted = predictor.adjust_rpm(rpm, 80.0, 12.0, NnMode::Referee, 0.9, 0.05);

        // The positive RPM gradient produces the bounded +5% nudge.
        assert!((adjusted - rpm * 1.05).abs() < 1e-9);
    }

    #[test]
    fn shot_predictor_advisory_mode_returns_unchanged_rpm() {
        let mut predictor = ShotPredictor::new();
        predictor.init(
            [100.0, 5000.0, 12.0],
            [50.0, 1000.0, 2.0],
            vec![[0.1, 0.2, 0.3]],
            vec![0.0],
            vec![0.5],
            1.0,
        );

        let rpm = 5000.0;
        let adjusted = predictor.adjust_rpm(rpm, 100.0, 12.0, NnMode::Advisory, 0.5, 0.05);
        assert_eq!(rpm, adjusted);
    }

    #[test]
    fn neural_referee_uses_capture_timestamp_for_freshness() {
        let mut referee = NeuralReferee::new();
        let det = detection(0, 100.0, 100.0);

        referee.publish(vec![det], CAPTURE_NANOS, Some(12.5));

        assert_eq!(referee.latest(), &[det]);
        assert_eq!(referee.latest_capture_nanos(), Some(CAPTURE_NANOS));
        assert_eq!(referee.inference_ms(), 12.5);
        assert!(referee.is_fresh_at(FRESH_NANOS));
        assert!(!referee.is_fresh_at(STALE_NANOS));
    }

    #[test]
    fn neural_snapshot_bridge_preserves_measurements_and_clears_empty_results() {
        let mut referee = NeuralReferee::new();
        let snapshot = NeuralSnapshot {
            timing: NeuralTiming {
                capture_time_nanos: CAPTURE_NANOS,
                inference_ms: 17.25,
                input_width: 320,
                input_height: 320,
            },
            detections: vec![
                NeuralDetection {
                    label: "Nectar Blue".to_owned(),
                    confidence: 0.82,
                    left_px: 11.0,
                    top_px: 22.0,
                    width_px: 33.0,
                    height_px: 44.0,
                    capture_time_nanos: CAPTURE_NANOS,
                },
                NeuralDetection {
                    label: "Unrecognized".to_owned(),
                    confidence: 0.99,
                    left_px: 0.0,
                    top_px: 0.0,
                    width_px: 10.0,
                    height_px: 10.0,
                    capture_time_nanos: CAPTURE_NANOS,
                },
            ],
        };

        referee.publish_snapshot(&snapshot);

        assert_eq!(referee.latest().len(), 1);
        assert_eq!(referee.latest()[0].label(), "Nectar Blue");
        assert_eq!(referee.latest()[0].confidence, 0.82);
        assert_eq!(referee.latest()[0].x, 11.0);
        assert_eq!(referee.latest()[0].y, 22.0);
        assert_eq!(referee.latest()[0].w, 33.0);
        assert_eq!(referee.latest()[0].h, 44.0);
        assert_eq!(referee.latest_capture_nanos(), Some(CAPTURE_NANOS));
        assert_eq!(referee.inference_ms(), 17.25);

        referee.publish_snapshot(&NeuralSnapshot {
            timing: NeuralTiming {
                capture_time_nanos: CAPTURE_NANOS + 1,
                ..snapshot.timing
            },
            detections: Vec::new(),
        });
        assert!(referee.latest().is_empty());
        assert_eq!(referee.latest_capture_nanos(), Some(CAPTURE_NANOS + 1));
    }

    #[test]
    fn persistent_ingest_only_publishes_accepted_newer_snapshots() {
        let snapshot = neural_snapshot(
            CAPTURE_NANOS,
            vec![neural_measurement("Pollen", CAPTURE_NANOS, 100.0, 100.0)],
        );
        let mut stream = NeuralMeasurementStream::default();
        let mut referee = NeuralReferee::new();

        assert_eq!(
            referee
                .ingest_snapshot(&mut stream, Some(snapshot.clone()))
                .unwrap(),
            NeuralIngestStatus::Accepted
        );
        assert_eq!(
            referee
                .ingest_snapshot(&mut stream, Some(snapshot))
                .unwrap(),
            NeuralIngestStatus::Duplicate
        );
        assert_eq!(referee.latest_capture_nanos(), Some(CAPTURE_NANOS));
        assert_eq!(referee.latest()[0].label(), "Pollen");
        assert!(referee.is_fresh_at(FRESH_NANOS));
        assert!(!referee.is_fresh_at(STALE_NANOS));

        let older = neural_snapshot(
            CAPTURE_NANOS - 1,
            vec![neural_measurement(
                "Flower",
                CAPTURE_NANOS - 1,
                300.0,
                100.0,
            )],
        );
        assert_eq!(
            referee.ingest_snapshot(&mut stream, Some(older)).unwrap(),
            NeuralIngestStatus::IgnoredOlder
        );
        assert_eq!(referee.latest_capture_nanos(), Some(CAPTURE_NANOS));
        assert_eq!(referee.latest()[0].label(), "Pollen");
        assert_eq!(referee.inference_ms(), 12.5);

        let conflicting = neural_snapshot(CAPTURE_NANOS, Vec::new());
        assert!(
            referee
                .ingest_snapshot(&mut stream, Some(conflicting))
                .is_err()
        );
        assert_eq!(referee.latest_capture_nanos(), Some(CAPTURE_NANOS));
        assert_eq!(referee.latest()[0].label(), "Pollen");

        assert_eq!(
            referee
                .ingest_snapshot(
                    &mut stream,
                    Some(neural_snapshot(CAPTURE_NANOS + 1, Vec::new())),
                )
                .unwrap(),
            NeuralIngestStatus::Accepted
        );
        assert_eq!(referee.latest_capture_nanos(), Some(CAPTURE_NANOS + 1));
        assert!(referee.latest().is_empty());
    }

    #[test]
    fn neural_referee_rejects_future_and_nonpositive_capture_times() {
        let mut referee = NeuralReferee::new();
        referee.publish(vec![detection(0, 100.0, 100.0)], 0, None);
        assert!(!referee.is_fresh_at(CAPTURE_NANOS));

        referee.publish(vec![detection(0, 100.0, 100.0)], CAPTURE_NANOS, None);
        assert!(!referee.is_fresh_at(CAPTURE_NANOS - 1));
        assert!(referee.is_fresh_at(CAPTURE_NANOS));
    }

    #[test]
    fn decode_detections_processes_tflite_output() {
        // Simulate a TFLite output with one detection
        // Format: [cx, cy, w, h, scores...] for each detection
        let output = vec![
            320.0, // cx
            240.0, // cy
            40.0,  // w
            60.0,  // h
            0.1,   // score for class 0 (Pollen)
            0.9,   // score for class 1 (Nectar Blue) - best
            0.2,   // score for class 2
            0.1,   // score for class 3
        ];
        let shape = [1, 4 + 4, 1]; // [1, 8, 1] - 4 coords + 4 classes, 1 detection

        let detections = decode_detections(&output, &shape, 640.0, 480.0, 320);

        assert_eq!(detections.len(), 1);
        assert_eq!(detections[0].label_id, 1); // Nectar Blue
        assert!((detections[0].confidence - 0.9).abs() < 0.01);
    }

    #[test]
    fn decode_detections_applies_class_agnostic_nms_to_channel_major_output() {
        // [channel][detection]: all cx values, then all cy values, and so on.
        // The boxes overlap heavily but have different best classes; Kotlin's
        // class-agnostic NMS still suppresses the lower-scoring second box.
        let output = vec![
            320.0, 330.0, // cx
            240.0, 250.0, // cy
            100.0, 100.0, // w
            100.0, 100.0, // h
            0.1, 0.1, // class 0 scores
            0.9, 0.1, // class 1 scores
            0.2, 0.8, // class 2 scores
            0.1, 0.1, // class 3 scores
        ];
        let shape = [1, 8, 2];

        let detections = decode_detections(&output, &shape, 640.0, 480.0, 320);

        assert_eq!(detections.len(), 1);
        assert_eq!(detections[0].label_id, 1);
        assert!((detections[0].confidence - 0.9).abs() < 0.01);
        assert!((detections[0].center_x() - 640.0).abs() < 0.01);
        assert!((detections[0].center_y() - 360.0).abs() < 0.01);
    }

    #[test]
    fn preprocess_image_normalizes_rgba_to_0_1() {
        let rgba = [255, 255, 255, 37];
        let pixels = preprocess_image(&rgba, 1);
        assert_eq!(pixels, vec![1.0, 1.0, 1.0]);
    }

    #[test]
    fn preprocess_image_handles_black_pixels() {
        let rgba = [0, 0, 0, 255];
        let pixels = preprocess_image(&rgba, 1);
        assert_eq!(pixels, vec![0.0, 0.0, 0.0]);
    }

    #[test]
    fn preprocess_image_advances_four_bytes_per_pixel() {
        let rgba = [
            255, 0, 0, 255, // red
            0, 255, 0, 128, // green
            0, 0, 255, 0, // blue
            255, 255, 255, 1, // white
        ];

        let pixels = preprocess_image(&rgba, 2);

        assert_eq!(
            pixels,
            vec![
                1.0, 0.0, 0.0, // red
                0.0, 1.0, 0.0, // green
                0.0, 0.0, 1.0, // blue
                1.0, 1.0, 1.0, // white
            ]
        );
    }

    #[test]
    fn detection_label_matches_id() {
        let labels = ["Pollen", "Nectar Blue", "Nectar Red", "Flower"];
        for (id, expected) in labels.iter().enumerate() {
            let det = Detection {
                label_id: id,
                confidence: 1.0,
                x: 0.0,
                y: 0.0,
                w: 1.0,
                h: 1.0,
            };
            assert_eq!(det.label(), *expected);
        }
    }

    #[test]
    fn detection_defaults_to_unknown_for_invalid_id() {
        let det = Detection {
            label_id: 99,
            confidence: 1.0,
            x: 0.0,
            y: 0.0,
            w: 1.0,
            h: 1.0,
        };
        assert_eq!(det.label(), "?");
    }

    #[test]
    fn neural_referee_auto_demotes_using_prior_ghost_ema_contribution() {
        let mut referee = NeuralReferee::new();
        referee.publish(vec![detection(0, 100.0, 100.0)], CAPTURE_NANOS, None);

        let mut expected_ema = 0.0;
        for update in 1..=5 {
            expected_ema += NN_AGREE_EMA_ALPHA * (1.0 - expected_ema);
            let filtered =
                referee.filter_targets_at(&[], NnMode::Primary, FRESH_NANOS, convert_detection);

            assert!((referee.ghost_rate() - expected_ema).abs() < 1e-12);
            if update < 5 {
                assert_eq!(filtered.len(), 1);
                assert!(!referee.is_auto_demoted());
            } else {
                assert!(expected_ema > NN_GHOST_RATE_LIMIT);
                assert!(filtered.is_empty());
                assert!(referee.is_auto_demoted());
            }
        }

        let demoted_ema = referee.ghost_rate();
        let after_demotion =
            referee.filter_targets_at(&[], NnMode::Primary, FRESH_NANOS, convert_detection);
        assert!(after_demotion.is_empty());
        assert_eq!(referee.ghost_rate(), demoted_ema);
        assert_eq!(
            referee.mode_name(NnMode::Primary),
            "PRIMARY->REFEREE (auto-demoted)"
        );
    }

    /// Mock target for testing filter_targets
    #[derive(Clone, Debug, PartialEq)]
    struct MockTarget {
        label: String,
        cx: f64,
        cy: f64,
    }

    impl TargetView for MockTarget {
        fn label(&self) -> &str {
            &self.label
        }

        fn center_pixels(&self) -> Option<(f64, f64)> {
            Some((self.cx, self.cy))
        }
    }

    fn detection(label_id: usize, x: f64, y: f64) -> Detection {
        Detection {
            label_id,
            confidence: 0.9,
            x,
            y,
            w: 50.0,
            h: 50.0,
        }
    }

    fn target(label: &str, cx: f64, cy: f64) -> MockTarget {
        MockTarget {
            label: label.to_string(),
            cx,
            cy,
        }
    }

    fn neural_measurement(
        label: &str,
        capture_nanos: i64,
        left_px: f64,
        top_px: f64,
    ) -> NeuralDetection {
        NeuralDetection {
            label: label.to_owned(),
            confidence: 0.9,
            left_px,
            top_px,
            width_px: 50.0,
            height_px: 50.0,
            capture_time_nanos: capture_nanos,
        }
    }

    fn neural_snapshot(capture_nanos: i64, detections: Vec<NeuralDetection>) -> NeuralSnapshot {
        NeuralSnapshot {
            timing: NeuralTiming {
                capture_time_nanos: capture_nanos,
                inference_ms: 12.5,
                input_width: 320,
                input_height: 320,
            },
            detections,
        }
    }

    fn legacy_sighting(label: &str, capture_nanos: i64) -> Sighting {
        Sighting {
            label: label.to_owned(),
            distance_cm: 75.0,
            bearing_deg: 0.0,
            contour_area: 500.0,
            capture_time_nanos: capture_nanos,
            position_sigma_cm: 5.0,
            ..Sighting::default()
        }
    }

    fn convert_detection(detection: &Detection, capture_nanos: i64) -> Option<MockTarget> {
        assert_eq!(capture_nanos, CAPTURE_NANOS);
        Some(target(
            detection.label(),
            detection.center_x(),
            detection.center_y(),
        ))
    }

    fn no_conversion<T>(_: &Detection, _: i64) -> Option<T> {
        panic!("detector-only conversion is not allowed in this mode")
    }

    #[test]
    fn sighting_targets_corroborate_only_with_matching_real_pixels() {
        let mut referee = NeuralReferee::new();
        referee.publish(vec![detection(0, 100.0, 100.0)], CAPTURE_NANOS, None);
        let targets = vec![
            SightingTarget::with_screen_center(
                legacy_sighting("Pollen", CAPTURE_NANOS),
                125.0,
                125.0,
            ),
            SightingTarget::with_screen_center(
                legacy_sighting("Flower", CAPTURE_NANOS),
                125.0,
                125.0,
            ),
            SightingTarget::with_screen_center(
                legacy_sighting("Pollen", CAPTURE_NANOS),
                500.0,
                500.0,
            ),
        ];

        let filtered =
            referee.filter_targets_at(&targets, NnMode::Referee, FRESH_NANOS, no_conversion);

        assert_eq!(filtered, vec![targets[0].clone()]);
    }

    #[test]
    fn sightings_without_pixels_do_not_corroborate_neural_boxes() {
        let mut referee = NeuralReferee::new();
        let detection = detection(0, 100.0, 100.0);
        referee.publish(vec![detection], CAPTURE_NANOS, None);
        let no_pixels = SightingTarget::from(legacy_sighting("Pollen", CAPTURE_NANOS));
        let invalid_pixels = SightingTarget::new(
            legacy_sighting("Pollen", CAPTURE_NANOS),
            Some((f64::NAN, 125.0)),
        );
        assert_eq!(no_pixels.screen_center_px(), None);
        assert_eq!(invalid_pixels.screen_center_px(), None);

        let filtered = referee.filter_targets_at(
            &[no_pixels.clone(), invalid_pixels],
            NnMode::Referee,
            FRESH_NANOS,
            no_conversion,
        );
        assert!(filtered.is_empty());

        let primary = referee.filter_targets_at(
            &[no_pixels],
            NnMode::Primary,
            FRESH_NANOS,
            |detection, capture_nanos| {
                SightingTarget::from_neural_projection(
                    detection,
                    capture_nanos,
                    legacy_sighting("ignored", 0),
                )
            },
        );
        assert_eq!(primary.len(), 1);
        assert_eq!(primary[0].sighting.label, "Pollen");
        assert_eq!(primary[0].sighting.capture_time_nanos, CAPTURE_NANOS);
        assert_eq!(primary[0].sighting.contour_area, 2500.0);
        assert_eq!(primary[0].screen_center_px(), Some((125.0, 125.0)));
    }

    #[test]
    fn production_fusion_preserves_authority_modes_freshness_and_capture_time() {
        let snapshot = neural_snapshot(
            CAPTURE_NANOS,
            vec![
                neural_measurement("Pollen", CAPTURE_NANOS, 100.0, 100.0),
                neural_measurement("Flower", CAPTURE_NANOS, 300.0, 100.0),
            ],
        );
        let native = vec![
            SightingTarget::with_screen_center(
                legacy_sighting("Pollen", CAPTURE_NANOS),
                125.0,
                125.0,
            ),
            SightingTarget::from(legacy_sighting("Pollen", CAPTURE_NANOS)),
            SightingTarget::with_screen_center(
                legacy_sighting("Nectar Red", FRESH_NANOS - 500_000_001),
                325.0,
                125.0,
            ),
        ];
        let external = vec![SightingTarget::from(legacy_sighting("Nectar Blue", 0))];

        for mode in [
            NnMode::Off,
            NnMode::Advisory,
            NnMode::Referee,
            NnMode::Primary,
        ] {
            let mut stream = NeuralMeasurementStream::default();
            let mut referee = NeuralReferee::new();
            let mut projections = 0;
            let result = fuse_neural_sightings_at(
                FRESH_NANOS,
                mode,
                &native,
                &external,
                Some(snapshot.clone()),
                &mut stream,
                &mut referee,
                |_, _| {
                    projections += 1;
                    Some(legacy_sighting("ignored", 0))
                },
            )
            .unwrap();

            assert_eq!(result.ingest_status, NeuralIngestStatus::Accepted);
            let labels: Vec<_> = result
                .sightings
                .iter()
                .map(|sighting| sighting.label.as_str())
                .collect();
            let expected: &[&str] = match mode {
                NnMode::Off | NnMode::Advisory => &["Nectar Blue", "Pollen", "Pollen"],
                NnMode::Referee => &["Pollen"],
                NnMode::Primary => &["Pollen", "Flower"],
            };
            assert_eq!(labels, expected, "mode {mode:?}");
            assert_eq!(projections, usize::from(mode == NnMode::Primary));
            if mode == NnMode::Primary {
                let added = &result.sightings[1];
                assert_eq!(added.capture_time_nanos, CAPTURE_NANOS);
                assert_eq!(added.contour_area, 2500.0);
                assert!(!added.is_ball);
                assert_eq!(added.distance_cm, 75.0);
            }
        }
    }

    #[test]
    fn neural_referee_off_and_advisory_pass_hsv_targets_through() {
        let mut referee = NeuralReferee::new();
        referee.publish(vec![detection(0, 100.0, 100.0)], CAPTURE_NANOS, None);
        let targets = vec![
            target("Pollen", 125.0, 125.0),
            target("Flower", 300.0, 200.0),
        ];

        for mode in [NnMode::Off, NnMode::Advisory] {
            let filtered = referee.filter_targets(&targets, mode, no_conversion);
            assert_eq!(filtered, targets);
        }
        assert_eq!(referee.hsv_killed_rate(), 0.0);
        assert_eq!(referee.ghost_rate(), 0.0);
    }

    #[test]
    fn neural_referee_referee_removes_uncorroborated_targets_only_while_fresh() {
        let mut referee = NeuralReferee::new();
        referee.publish(vec![detection(0, 100.0, 100.0)], CAPTURE_NANOS, None);
        let targets = vec![
            target("Pollen", 125.0, 125.0),
            target("Flower", 300.0, 200.0),
        ];

        let fresh =
            referee.filter_targets_at(&targets, NnMode::Referee, FRESH_NANOS, no_conversion);
        assert_eq!(fresh, vec![targets[0].clone()]);
        assert!((referee.hsv_killed_rate() - 0.1).abs() < 1e-12);

        let killed_rate = referee.hsv_killed_rate();
        let stale =
            referee.filter_targets_at(&targets, NnMode::Referee, STALE_NANOS, no_conversion);
        assert_eq!(stale, targets);
        assert_eq!(referee.hsv_killed_rate(), killed_rate);
    }

    #[test]
    fn neural_referee_primary_adds_only_convertible_detector_only_targets() {
        let mut referee = NeuralReferee::new();
        referee.publish(
            vec![
                detection(0, 100.0, 100.0),  // corroborates the HSV target
                detection(3, 300.0, 100.0),  // converted detector-only target
                detection(99, 500.0, 100.0), // unknown labels are ignored
                detection(1, 700.0, 100.0),  // conversion can reject geometry
            ],
            CAPTURE_NANOS,
            None,
        );
        let targets = vec![target("Pollen", 125.0, 125.0)];
        let mut converted_labels = Vec::new();

        let filtered = referee.filter_targets_at(
            &targets,
            NnMode::Primary,
            FRESH_NANOS,
            |detection, capture_nanos| {
                converted_labels.push(detection.label());
                if detection.label_id == 1 {
                    None
                } else {
                    convert_detection(detection, capture_nanos)
                }
            },
        );

        assert_eq!(filtered.len(), 2);
        assert_eq!(filtered[0], targets[0]);
        assert_eq!(filtered[1], target("Flower", 325.0, 125.0));
        assert_eq!(converted_labels, vec!["Flower", "Nectar Blue"]);
        assert!((referee.ghost_rate() - 0.05).abs() < 1e-12);
        assert_eq!(referee.hsv_killed_rate(), 0.0);

        let ghost_rate = referee.ghost_rate();
        let stale =
            referee.filter_targets_at(&targets, NnMode::Primary, STALE_NANOS, no_conversion);
        assert_eq!(stale, targets);
        assert_eq!(referee.ghost_rate(), ghost_rate);
    }

    #[test]
    fn neural_referee_reset_stats_preserves_latest_detections() {
        let mut referee = NeuralReferee::new();
        let det = detection(0, 100.0, 100.0);
        referee.publish(vec![det], CAPTURE_NANOS, Some(8.0));
        let targets = vec![target("Flower", 500.0, 500.0)];

        for _ in 0..5 {
            referee.filter_targets_at(&targets, NnMode::Primary, FRESH_NANOS, convert_detection);
        }
        assert!(referee.is_auto_demoted());
        assert!(referee.ghost_rate() > 0.0);
        assert!(referee.hsv_killed_rate() > 0.0);

        referee.reset_stats();

        assert!(!referee.is_auto_demoted());
        assert_eq!(referee.ghost_rate(), 0.0);
        assert_eq!(referee.hsv_killed_rate(), 0.0);
        assert_eq!(referee.latest(), &[det]);
        assert_eq!(referee.latest_capture_nanos(), Some(CAPTURE_NANOS));
        assert_eq!(referee.inference_ms(), 8.0);
        assert!(referee.is_fresh_at(FRESH_NANOS));

        let after_reset =
            referee.filter_targets_at(&targets, NnMode::Primary, FRESH_NANOS, convert_detection);
        assert_eq!(after_reset.len(), 1);
        assert_eq!(after_reset[0].label(), "Pollen");
    }

    #[test]
    fn detection_inside_box_requires_matching_label_and_position() {
        let det = detection(0, 100.0, 100.0);
        let mut referee = NeuralReferee::new();
        referee.publish(vec![det], CAPTURE_NANOS, None);
        let targets = vec![
            target("Pollen", det.center_x(), det.center_y()),
            target("Flower", det.center_x(), det.center_y()),
            target("Pollen", 500.0, 500.0),
        ];

        let filtered =
            referee.filter_targets_at(&targets, NnMode::Referee, FRESH_NANOS, no_conversion);

        assert_eq!(filtered, vec![targets[0].clone()]);
    }

    #[test]
    fn tanh_approximation_matches_math_tanh() {
        for x in [-2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0] {
            let approx = tanh(x);
            let exact = x.tanh();
            assert!(
                (approx - exact).abs() < 0.001,
                "tanh({}) approximation {} differs from exact {}",
                x,
                approx,
                exact
            );
        }
    }

    #[test]
    fn sigmoid_approximation_matches_math_sigmoid() {
        for x in [-3.0, -1.0, 0.0, 1.0, 3.0] {
            let approx = sigmoid(x);
            let exact = 1.0 / (1.0 + (-x).exp());
            assert!(
                (approx - exact).abs() < 1e-6,
                "sigmoid({}) approximation {} differs from exact {}",
                x,
                approx,
                exact
            );
        }
    }
}
