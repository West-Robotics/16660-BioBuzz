//! Robust static-scene motion estimation and persistent visual landmarks.
//!
//! These algorithms operate only on camera correspondences and calibration. They
//! deliberately provide relative visual odometry, not absolute field localization.

use std::collections::{HashSet, VecDeque};

use crate::roadrunner::geometry::Pose2d;

use super::config::{
    CameraCalibration, CameraId, PixelPoint, RobotMotionDelta, VisionConfig, VisionTuning,
    VisualLandmark,
};
use super::feature_tracking::{OpticalFlowTracker, Track};

/// Immutable result of a robust two-dimensional similarity fit.
#[derive(Debug, Clone, PartialEq)]
pub struct SceneMotion {
    pub ok: bool,
    pub theta_rad: f64,
    pub tx_px: f64,
    pub ty_px: f64,
    pub scale: f64,
    /// Indices into the input correspondence arrays.
    pub inlier_indices: Vec<usize>,
    pub inlier_ratio: f64,
}

impl SceneMotion {
    pub fn failure() -> Self {
        Self {
            ok: false,
            theta_rad: 0.0,
            tx_px: 0.0,
            ty_px: 0.0,
            scale: 1.0,
            inlier_indices: Vec::new(),
            inlier_ratio: 0.0,
        }
    }
}

/// Deterministic RANSAC fit of rotation, uniform scale, and translation.
#[derive(Debug, Clone, Copy, Default)]
pub struct StaticSceneEstimator;

impl StaticSceneEstimator {
    pub fn new() -> Self {
        Self
    }

    /// Estimates dominant scene motion from interleaved `(x,y)` correspondences.
    /// Malformed or non-finite input is rejected rather than allowed to poison a
    /// later pose correction.
    pub fn estimate(&self, prev: &[f64], cur: &[f64]) -> SceneMotion {
        let n = prev.len() / 2;
        if prev.len() != cur.len()
            || prev.len() % 2 != 0
            || n < VisionTuning::RANSAC_MIN_INLIERS
            || prev.iter().chain(cur).any(|value| !value.is_finite())
        {
            return SceneMotion::failure();
        }

        let threshold_squared = VisionTuning::RANSAC_INLIER_THRESHOLD_PX.powi(2);
        let mut best_inliers = Vec::new();
        let mut best_model = None;

        for iteration in 0..VisionTuning::RANSAC_ITERATIONS {
            let i = pick(n, iteration);
            let j = pick(n, iteration.wrapping_add(7919));
            if i == j {
                continue;
            }
            let Some(model) = fit_two(prev, cur, i, j) else {
                continue;
            };
            let inliers = consensus(prev, cur, &model, threshold_squared);
            if inliers.len() > best_inliers.len() {
                best_inliers = inliers;
                best_model = Some(model);
                if best_inliers.len() == n {
                    break;
                }
            }
        }

        let Some(initial) = best_model else {
            return SceneMotion::failure();
        };
        let initial_ratio = best_inliers.len() as f64 / n as f64;
        if best_inliers.len() < VisionTuning::RANSAC_MIN_INLIERS
            || initial_ratio < VisionTuning::RANSAC_MIN_INLIER_RATIO
            || (initial.scale - 1.0).abs() > VisionTuning::RANSAC_MAX_SCALE_ERROR
        {
            return SceneMotion::failure();
        }
        let Some(refined) = refit(prev, cur, &best_inliers) else {
            return SceneMotion::failure();
        };
        if !refined.is_finite()
            || (refined.scale - 1.0).abs() > VisionTuning::RANSAC_MAX_SCALE_ERROR
        {
            return SceneMotion::failure();
        }
        let final_inliers = consensus(prev, cur, &refined, threshold_squared);
        if final_inliers.len() < VisionTuning::RANSAC_MIN_INLIERS {
            return SceneMotion::failure();
        }
        SceneMotion {
            ok: true,
            theta_rad: refined.theta,
            tx_px: refined.tx,
            ty_px: refined.ty,
            scale: refined.scale,
            inlier_ratio: final_inliers.len() as f64 / n as f64,
            inlier_indices: final_inliers,
        }
    }
}

/// Stateless pseudo-random index spread, matching the original Kotlin sequence.
fn pick(n: usize, seed: usize) -> usize {
    let x = (seed as u32).wrapping_mul(2_654_435_761_u32);
    ((x >> 16) & 0x7fff_ffff) as usize % n
}

#[derive(Debug, Clone, Copy)]
struct SimilarityModel {
    theta: f64,
    tx: f64,
    ty: f64,
    scale: f64,
    a: f64,
    b: f64,
}

impl SimilarityModel {
    fn is_finite(self) -> bool {
        [self.theta, self.tx, self.ty, self.scale, self.a, self.b]
            .into_iter()
            .all(f64::is_finite)
    }
}

fn predicted(model: &SimilarityModel, x: f64, y: f64) -> (f64, f64) {
    (
        model.a * x - model.b * y + model.tx,
        model.b * x + model.a * y + model.ty,
    )
}

fn consensus(
    prev: &[f64],
    cur: &[f64],
    model: &SimilarityModel,
    threshold_squared: f64,
) -> Vec<usize> {
    let mut output = Vec::new();
    for k in 0..prev.len() / 2 {
        let (x, y) = predicted(model, prev[2 * k], prev[2 * k + 1]);
        let dx = cur[2 * k] - x;
        let dy = cur[2 * k + 1] - y;
        if dx * dx + dy * dy <= threshold_squared {
            output.push(k);
        }
    }
    output
}

fn fit_two(prev: &[f64], cur: &[f64], i: usize, j: usize) -> Option<SimilarityModel> {
    let (p1x, p1y) = (prev[2 * i], prev[2 * i + 1]);
    let (p2x, p2y) = (prev[2 * j], prev[2 * j + 1]);
    let (c1x, c1y) = (cur[2 * i], cur[2 * i + 1]);
    let (c2x, c2y) = (cur[2 * j], cur[2 * j + 1]);
    let (dpx, dpy) = (p2x - p1x, p2y - p1y);
    let (dcx, dcy) = (c2x - c1x, c2y - c1y);
    let dp_squared = dpx * dpx + dpy * dpy;
    let dc_squared = dcx * dcx + dcy * dcy;
    if dp_squared < 1e-6 || dc_squared < 1e-6 {
        return None;
    }
    let scale = (dc_squared / dp_squared).sqrt();
    let theta = (dpx * dcy - dpy * dcx).atan2(dpx * dcx + dpy * dcy);
    let (sin_theta, cos_theta) = theta.sin_cos();
    let (a, b) = (cos_theta * scale, sin_theta * scale);
    Some(SimilarityModel {
        theta,
        tx: c1x - (a * p1x - b * p1y),
        ty: c1y - (b * p1x + a * p1y),
        scale,
        a,
        b,
    })
}

/// Procrustes least-squares refit over the current consensus set.
fn refit(prev: &[f64], cur: &[f64], indices: &[usize]) -> Option<SimilarityModel> {
    if indices.len() < 2 {
        return None;
    }
    let mut mean = [0.0_f64; 4];
    for &index in indices {
        mean[0] += prev[2 * index];
        mean[1] += prev[2 * index + 1];
        mean[2] += cur[2 * index];
        mean[3] += cur[2 * index + 1];
    }
    for value in &mut mean {
        *value /= indices.len() as f64;
    }
    let (mut dot, mut cross, mut spread) = (0.0, 0.0, 0.0);
    for &index in indices {
        let px = prev[2 * index] - mean[0];
        let py = prev[2 * index + 1] - mean[1];
        let qx = cur[2 * index] - mean[2];
        let qy = cur[2 * index + 1] - mean[3];
        dot += px * qx + py * qy;
        cross += px * qy - py * qx;
        spread += px * px + py * py;
    }
    if spread < 1e-6 {
        return None;
    }
    let scale = ((dot * dot + cross * cross) / (spread * spread)).sqrt();
    let theta = cross.atan2(dot);
    let (sin_theta, cos_theta) = theta.sin_cos();
    let (a, b) = (cos_theta * scale, sin_theta * scale);
    Some(SimilarityModel {
        theta,
        tx: mean[2] - (a * mean[0] - b * mean[1]),
        ty: mean[3] - (b * mean[0] + a * mean[1]),
        scale,
        a,
        b,
    })
}

/// Converts image-plane motion into a robot-frame relative-motion measurement.
#[derive(Debug, Clone)]
pub struct VisualMotionEstimator {
    calibration: CameraCalibration,
}

impl VisualMotionEstimator {
    pub fn new(calibration: CameraCalibration) -> Self {
        Self { calibration }
    }

    pub fn for_camera(camera_id: CameraId) -> Self {
        Self::new(VisionConfig::calibration_for(camera_id))
    }

    /// Uses the documented dominant-plane approximation. Re-referencing the
    /// similarity to the principal point prevents pure yaw from becoming a
    /// fictitious camera translation.
    pub fn image_motion_to_robot(
        &self,
        scene: &SceneMotion,
        timestamp_nanos: i64,
    ) -> RobotMotionDelta {
        if !scene.ok {
            return RobotMotionDelta::invalid(timestamp_nanos);
        }
        let intrinsics = &self.calibration.intrinsics;
        let extrinsics = &self.calibration.extrinsics;
        if intrinsics.focal_length_px <= 0.0 || extrinsics.scene_distance_cm <= 0.0 {
            return RobotMotionDelta::invalid(timestamp_nanos);
        }
        let (sin_theta, cos_theta) = scene.theta_rad.sin_cos();
        let (cx, cy) = (intrinsics.center_x, intrinsics.center_y);
        let scene_x = scene.scale * (cos_theta * cx - sin_theta * cy) + scene.tx_px - cx;
        let scene_y = scene.scale * (sin_theta * cx + cos_theta * cy) + scene.ty_px - cy;
        let camera_right_cm = -scene_x * extrinsics.scene_distance_cm / intrinsics.focal_length_px;
        let camera_down_cm = -scene_y * extrinsics.scene_distance_cm / intrinsics.focal_length_px;
        let yaw = extrinsics.image_to_robot_yaw_deg.to_radians();
        let (sin_yaw, cos_yaw) = yaw.sin_cos();
        let dx_cm = camera_right_cm * cos_yaw + camera_down_cm * sin_yaw;
        let dy_cm = camera_right_cm * sin_yaw - camera_down_cm * cos_yaw;
        let delta = RobotMotionDelta {
            dx_in: dx_cm / 2.54,
            dy_in: dy_cm / 2.54,
            d_heading_rad: extrinsics.heading_sign * scene.theta_rad,
            confidence: scene.inlier_ratio,
            timestamp_nanos,
            valid: true,
        };
        if [delta.dx_in, delta.dy_in, delta.d_heading_rad]
            .into_iter()
            .all(f64::is_finite)
        {
            delta
        } else {
            RobotMotionDelta::invalid(timestamp_nanos)
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct WorldObservation {
    origin: [f64; 3],
    direction: [f64; 3],
}

#[derive(Debug, Clone)]
struct LandmarkState {
    id: i64,
    center_x: f64,
    center_y: f64,
    member_track_ids: HashSet<i64>,
    age_frames: usize,
    frames_since_seen: usize,
    observations: usize,
    stability: f64,
    world_observations: VecDeque<WorldObservation>,
    world_position: Option<[f64; 3]>,
}

/// Bounded pixel-space landmark clusters with optional start-pose world rays.
///
/// Track identity is only a short-lived visual association. World positions are
/// reference estimates triangulated from robot poses, not a loop-closed SLAM map.
#[derive(Debug)]
pub struct LandmarkTracker {
    camera_id: CameraId,
    calibration: CameraCalibration,
    next_landmark_id: i64,
    landmarks: Vec<LandmarkState>,
}

impl LandmarkTracker {
    pub fn new(camera_id: CameraId) -> Self {
        Self {
            camera_id,
            calibration: VisionConfig::calibration_for(camera_id),
            next_landmark_id: 0,
            landmarks: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        self.landmarks.clear();
    }

    /// Updates clusters from tracks classified as static in this frame.
    pub fn update(&mut self, stable_tracks: &[Track], robot_pose: Option<Pose2d>) {
        for landmark in &mut self.landmarks {
            landmark.age_frames = landmark.age_frames.saturating_add(1);
            landmark.frames_since_seen = landmark.frames_since_seen.saturating_add(1);
        }
        let alive: HashSet<i64> = stable_tracks.iter().map(|track| track.id).collect();
        for landmark in &mut self.landmarks {
            landmark
                .member_track_ids
                .retain(|track_id| alive.contains(track_id));
        }

        for track in stable_tracks {
            let host = self
                .landmarks
                .iter()
                .enumerate()
                .filter_map(|(index, landmark)| {
                    let distance = (landmark.center_x - track.x).hypot(landmark.center_y - track.y);
                    (distance <= VisionTuning::LANDMARK_CLUSTER_RADIUS_PX)
                        .then_some((index, distance))
                })
                .min_by(|left, right| {
                    left.1
                        .total_cmp(&right.1)
                        .then_with(|| left.0.cmp(&right.0))
                })
                .map(|(index, _)| index);
            if let Some(index) = host {
                let landmark = &mut self.landmarks[index];
                landmark.member_track_ids.insert(track.id);
                landmark.frames_since_seen = 0;
                landmark.observations = landmark.observations.saturating_add(1);
            } else if self.landmarks.len() < VisionTuning::LANDMARK_MAX {
                let mut members = HashSet::new();
                members.insert(track.id);
                self.landmarks.push(LandmarkState {
                    id: self.next_landmark_id,
                    center_x: track.x,
                    center_y: track.y,
                    member_track_ids: members,
                    age_frames: 0,
                    frames_since_seen: 0,
                    observations: 1,
                    stability: 0.2,
                    world_observations: VecDeque::new(),
                    world_position: None,
                });
                self.next_landmark_id = self.next_landmark_id.saturating_add(1);
            }
        }

        for landmark in &mut self.landmarks {
            let members: Vec<&Track> = stable_tracks
                .iter()
                .filter(|track| landmark.member_track_ids.contains(&track.id))
                .collect();
            if members.is_empty() {
                landmark.stability *= 0.85;
                continue;
            }
            landmark.center_x =
                members.iter().map(|track| track.x).sum::<f64>() / members.len() as f64;
            landmark.center_y =
                members.iter().map(|track| track.y).sum::<f64>() / members.len() as f64;
            let consistency = members
                .iter()
                .map(|track| track.static_consistency)
                .sum::<f64>()
                / members.len() as f64;
            let population = (members.len() as f64
                / VisionTuning::LANDMARK_MIN_OBSERVATIONS.max(1) as f64)
                .min(1.0);
            landmark.stability = 0.85 * landmark.stability + 0.15 * population * consistency;
        }

        if VisionTuning::WORLD_MAP_ENABLED {
            if let Some(pose) = robot_pose {
                for landmark in &mut self.landmarks {
                    if !landmark.member_track_ids.is_empty() {
                        Self::add_world_observation(&self.calibration, landmark, pose);
                    }
                }
            }
        }

        self.landmarks.retain(|landmark| {
            !landmark.member_track_ids.is_empty()
                || (landmark.frames_since_seen <= VisionTuning::LANDMARK_MIN_OBSERVATIONS
                    && landmark.stability >= 0.05)
        });
        while self.landmarks.len() > VisionTuning::LANDMARK_MAX {
            let weakest = self
                .landmarks
                .iter()
                .enumerate()
                .min_by(|(left_index, left), (right_index, right)| {
                    left.stability
                        .total_cmp(&right.stability)
                        .then_with(|| left_index.cmp(right_index))
                })
                .map(|(index, _)| index)
                .unwrap_or(0);
            self.landmarks.remove(weakest);
        }
    }

    fn add_world_observation(
        calibration: &CameraCalibration,
        landmark: &mut LandmarkState,
        pose: Pose2d,
    ) {
        let (origin, direction) =
            pixel_to_world_ray(calibration, landmark.center_x, landmark.center_y, pose);
        landmark
            .world_observations
            .push_back(WorldObservation { origin, direction });
        while landmark.world_observations.len() > VisionTuning::WORLD_MAP_MAX_OBSERVATIONS {
            landmark.world_observations.pop_front();
        }
        if landmark.world_observations.len() < 2 {
            return;
        }
        let first = landmark.world_observations.front().expect("checked length");
        let last = landmark.world_observations.back().expect("checked length");
        let baseline = (last.origin[0] - first.origin[0]).hypot(last.origin[1] - first.origin[1]);
        if baseline < VisionTuning::WORLD_MAP_MIN_BASELINE_IN {
            return;
        }
        landmark.world_position = triangulate(landmark.world_observations.iter());
    }

    pub fn snapshot(&self) -> Vec<VisualLandmark> {
        self.landmarks
            .iter()
            .map(|landmark| VisualLandmark {
                id: landmark.id,
                camera_id: self.camera_id,
                center_pixel: PixelPoint::new(landmark.center_x, landmark.center_y),
                feature_count: landmark.member_track_ids.len(),
                age_frames: landmark.age_frames,
                observations: landmark.observations,
                stability_score: landmark.stability,
                confidence: landmark.stability
                    * if landmark.observations >= VisionTuning::LANDMARK_MIN_OBSERVATIONS {
                        1.0
                    } else {
                        landmark.observations as f64
                            / VisionTuning::LANDMARK_MIN_OBSERVATIONS.max(1) as f64
                    },
                world_x_in: landmark.world_position.map(|position| position[0]),
                world_y_in: landmark.world_position.map(|position| position[1]),
                world_z_in: landmark.world_position.map(|position| position[2]),
            })
            .collect()
    }

    pub fn mature_count(&self) -> usize {
        self.landmarks
            .iter()
            .filter(|landmark| {
                landmark.observations >= VisionTuning::LANDMARK_MIN_OBSERVATIONS
                    && landmark.stability > 0.4
            })
            .count()
    }
}

fn pixel_to_world_ray(
    calibration: &CameraCalibration,
    pixel_x: f64,
    pixel_y: f64,
    pose: Pose2d,
) -> ([f64; 3], [f64; 3]) {
    let intrinsics = &calibration.intrinsics;
    let extrinsics = &calibration.extrinsics;
    let (mut dx, mut dy) = (pixel_x - intrinsics.center_x, pixel_y - intrinsics.center_y);
    let roll = extrinsics.roll_deg.to_radians();
    let (sin_roll, cos_roll) = roll.sin_cos();
    (dx, dy) = (
        dx * cos_roll + dy * sin_roll,
        -dx * sin_roll + dy * cos_roll,
    );
    let camera = [
        dx / intrinsics.focal_length_px,
        dy / intrinsics.focal_length_px,
        1.0,
    ];
    // Neutral mount: camera optical +z -> robot +x, image right -> -y,
    // image down -> -z.
    let neutral = [camera[2], -camera[0], -camera[1]];
    let pitch = extrinsics.pitch_deg.to_radians();
    let (sin_pitch, cos_pitch) = pitch.sin_cos();
    let pitched = [
        neutral[0] * cos_pitch - neutral[2] * sin_pitch,
        neutral[1],
        neutral[0] * sin_pitch + neutral[2] * cos_pitch,
    ];
    let yaw = extrinsics.yaw_deg.to_radians() + pose.heading.log();
    let (sin_yaw, cos_yaw) = yaw.sin_cos();
    let direction = [
        pitched[0] * cos_yaw - pitched[1] * sin_yaw,
        pitched[0] * sin_yaw + pitched[1] * cos_yaw,
        pitched[2],
    ];
    let heading = pose.heading.log();
    let (sin_heading, cos_heading) = heading.sin_cos();
    let offset_x = extrinsics.position_x_cm / 2.54;
    let offset_y = extrinsics.position_y_cm / 2.54;
    let origin = [
        pose.position.x + offset_x * cos_heading - offset_y * sin_heading,
        pose.position.y + offset_x * sin_heading + offset_y * cos_heading,
        extrinsics.position_z_cm / 2.54,
    ];
    (origin, direction)
}

/// Least-squares closest point to all bearing rays (3x3 normal equations).
fn triangulate<'a>(observations: impl Iterator<Item = &'a WorldObservation>) -> Option<[f64; 3]> {
    let mut a = [[0.0_f64; 3]; 3];
    let mut b = [0.0_f64; 3];
    let mut count = 0_usize;
    for observation in observations {
        count += 1;
        let d = observation.direction;
        let norm = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if norm <= 1e-12 || !norm.is_finite() {
            return None;
        }
        let d = [d[0] / norm, d[1] / norm, d[2] / norm];
        for row in 0..3 {
            for column in 0..3 {
                let projection = if row == column { 1.0 } else { 0.0 } - d[row] * d[column];
                a[row][column] += projection;
                b[row] += projection * observation.origin[column];
            }
        }
    }
    if count < 2 {
        return None;
    }
    let determinant = det3(a);
    if determinant.abs() < 1e-9 {
        return None;
    }
    let mut output = [0.0_f64; 3];
    for (column, value) in output.iter_mut().enumerate() {
        *value = det3(replace_column(a, column, b)) / determinant;
    }
    output
        .iter()
        .all(|value| value.is_finite() && value.abs() <= 10_000.0)
        .then_some(output)
}

fn det3(matrix: [[f64; 3]; 3]) -> f64 {
    matrix[0][0] * (matrix[1][1] * matrix[2][2] - matrix[1][2] * matrix[2][1])
        - matrix[0][1] * (matrix[1][0] * matrix[2][2] - matrix[1][2] * matrix[2][0])
        + matrix[0][2] * (matrix[1][0] * matrix[2][1] - matrix[1][1] * matrix[2][0])
}

fn replace_column(mut matrix: [[f64; 3]; 3], column: usize, values: [f64; 3]) -> [[f64; 3]; 3] {
    for row in 0..3 {
        matrix[row][column] = values[row];
    }
    matrix
}

/// Selects mature tracks for landmark association without exposing tracker internals.
pub fn mature_static_tracks<D: super::feature_tracking::FeatureDetector>(
    tracker: &OpticalFlowTracker<D>,
) -> Vec<Track> {
    tracker.mature_static_tracks()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn correspondences(count: usize) -> (Vec<f64>, Vec<f64>) {
        let mut previous = Vec::new();
        let mut current = Vec::new();
        for index in 0..count {
            let x = 20.0 + (index % 5) as f64 * 31.0;
            let y = 15.0 + (index / 5) as f64 * 27.0;
            previous.extend_from_slice(&[x, y]);
            current.extend_from_slice(&[x + 3.0, y - 2.0]);
        }
        (previous, current)
    }

    #[test]
    fn ransac_recovers_translation_and_marks_outliers() {
        let (mut previous, mut current) = correspondences(20);
        previous.extend_from_slice(&[100.0, 100.0, 180.0, 80.0]);
        current.extend_from_slice(&[130.0, 120.0, 150.0, 55.0]);
        let result = StaticSceneEstimator.estimate(&previous, &current);
        assert!(result.ok);
        assert!((result.tx_px - 3.0).abs() < 1e-9);
        assert!((result.ty_px + 2.0).abs() < 1e-9);
        assert_eq!(result.inlier_indices.len(), 20);
        assert_eq!(result.inlier_ratio, 20.0 / 22.0);
    }

    #[test]
    fn ransac_rejects_bad_shape_scale_and_degenerate_geometry() {
        let estimator = StaticSceneEstimator;
        assert!(!estimator.estimate(&[0.0, 1.0], &[]).ok);
        let (previous, mut current) = correspondences(20);
        for value in &mut current {
            *value *= 2.0;
        }
        assert!(!estimator.estimate(&previous, &current).ok);
        let repeated = vec![10.0; 40];
        assert!(!estimator.estimate(&repeated, &repeated).ok);
    }

    #[test]
    fn principal_point_referencing_removes_pure_rotation_lever_arm() {
        let calibration = VisionConfig::up_camera();
        let estimator = VisualMotionEstimator::new(calibration.clone());
        let theta = 0.02_f64;
        let (sin_theta, cos_theta) = theta.sin_cos();
        let (cx, cy) = (
            calibration.intrinsics.center_x,
            calibration.intrinsics.center_y,
        );
        let scene = SceneMotion {
            ok: true,
            theta_rad: theta,
            tx_px: cx - cos_theta * cx + sin_theta * cy,
            ty_px: cy - sin_theta * cx - cos_theta * cy,
            scale: 1.0,
            inlier_indices: (0..12).collect(),
            inlier_ratio: 1.0,
        };
        let motion = estimator.image_motion_to_robot(&scene, 123);
        assert!(motion.valid);
        assert!(motion.dx_in.abs() < 1e-12);
        assert!(motion.dy_in.abs() < 1e-12);
        assert!((motion.d_heading_rad + theta).abs() < 1e-12);
        assert_eq!(motion.timestamp_nanos, 123);
    }

    #[test]
    fn triangulation_intersects_two_world_rays() {
        let observations = [
            WorldObservation {
                origin: [0.0, 0.0, 0.0],
                direction: [1.0, 0.0, 0.0],
            },
            WorldObservation {
                origin: [0.0, 1.0, 0.0],
                direction: [0.0, -1.0, 0.0],
            },
        ];
        let point = triangulate(observations.iter()).unwrap();
        assert!(point[0].abs() < 1e-12);
        assert!(point[1].abs() < 1e-12);
        assert!(point[2].abs() < 1e-12);
        assert!(triangulate(observations[..1].iter()).is_none());
    }

    #[test]
    fn landmarks_persist_and_remain_bounded() {
        let mut tracker = LandmarkTracker::new(CameraId::Up);
        for frame in 0..10 {
            let tracks: Vec<Track> = (0..30)
                .map(|index| Track {
                    id: index,
                    x: 10.0 + index as f64 * 2.0,
                    y: 20.0,
                    static_consistency: 1.0,
                    is_static_inlier: true,
                    successful_frames: 10,
                    age_frames: 20,
                    ..Track::default()
                })
                .collect();
            tracker.update(&tracks, None);
            if frame == 9 {
                assert!(!tracker.snapshot().is_empty());
            }
        }
        assert!(tracker.snapshot().len() <= VisionTuning::LANDMARK_MAX);
        assert!(tracker.mature_count() > 0);
        tracker.update(&[], None);
        assert!(
            tracker
                .snapshot()
                .iter()
                .all(|landmark| landmark.feature_count == 0)
        );
    }
}
