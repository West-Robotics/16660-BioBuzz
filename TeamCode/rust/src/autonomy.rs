//! Persistent field memory, capture-time fusion, and deterministic strategic planning.

use std::collections::{BTreeSet, VecDeque};

use crate::ball_physics::{self, BallMotionState};
use crate::ball_track_filter::BallTrackFilter;
use crate::blackbox::{JsonValue, WorldModelLogPayload};
use crate::globals::{
    AUTONOMY_PERIOD_SEC, CHASE_MAX_SIGMA_CM, CHASE_MIN_CONTOUR_AREA_PX, DEAD_RECKON_MAX_AGE_SEC,
    FLOWER_PULL_ENABLED, LAST_SLOT_PREFER_HIGHEST_VALUE, MAX_BALLS_HELD, NECTAR_VALUE,
    PLANNER_COLLECT_HANDLE_SEC, PLANNER_ENDGAME_MARGIN_SEC, PLANNER_FLOWER_TOTAL_SEC,
    PLANNER_OPPONENT_DISCOUNT, PLANNER_PARK_SEC, PLANNER_SCORE_TOTAL_SEC, POLLEN_VALUE,
    PRIORITY_DISTANCE_WEIGHT, PRIORITY_VALUE_WEIGHT, ROBOT_SPEED_CM_PER_SEC, WM_BALL_MAX_AGE_SEC,
    WM_CONFIDENCE_TAU_SEC, WM_CONTEST_LOOKAHEAD_SEC, WM_CONTEST_POSITION_SIGMA_CM, WM_GATE_SIGMA,
    WM_MEASUREMENT_SIGMA_CM, WM_OPPONENT_CONTACT_RADIUS_CM, WM_ROBOT_MAX_AGE_SEC,
    WM_TRACK_MATCH_CM, WM_VISIBLE_FRESH_SEC,
};
use crate::hive_scoring::HiveTarget;
use crate::odometry::wrap_degrees;

#[derive(Debug, Clone)]
pub struct PhaseClock<F = fn() -> i64> {
    period_sec: f64,
    now_nanos: F,
    start_nanos: i64,
}

impl PhaseClock<fn() -> i64> {
    pub fn system(period_sec: f64) -> Self {
        Self::new(period_sec, crate::blackbox::monotonic_nanos)
    }
}

impl Default for PhaseClock<fn() -> i64> {
    fn default() -> Self {
        Self::system(AUTONOMY_PERIOD_SEC)
    }
}

impl<F: Fn() -> i64> PhaseClock<F> {
    pub fn new(period_sec: f64, now_nanos: F) -> Self {
        let start_nanos = now_nanos();
        Self {
            period_sec,
            now_nanos,
            start_nanos,
        }
    }

    pub fn elapsed_sec(&self) -> f64 {
        (self.now_nanos)().wrapping_sub(self.start_nanos) as f64 / 1e9
    }

    pub fn remaining_sec(&self) -> f64 {
        coerce_at_least(self.period_sec - self.elapsed_sec(), 0.0)
    }

    pub fn fits(&self, sec: f64) -> bool {
        self.remaining_sec() >= sec
    }

    pub fn deadline_nanos(&self, phase_timeout_ms: f64, reserve_sec: f64) -> i64 {
        let available_ms = (self.remaining_sec() - reserve_sec) * 1e3;
        if available_ms <= 0.0 {
            return (self.now_nanos)();
        }
        (self.now_nanos)().wrapping_add((phase_timeout_ms.min(available_ms) * 1e6) as i64)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Sighting {
    pub label: String,
    pub distance_cm: f64,
    pub bearing_deg: f64,
    pub contour_area: f64,
    pub is_ball: bool,
    pub capture_time_nanos: i64,
    pub position_sigma_cm: f64,
    pub clipped: bool,
}

impl Default for Sighting {
    fn default() -> Self {
        Self {
            label: String::new(),
            distance_cm: 0.0,
            bearing_deg: 0.0,
            contour_area: 0.0,
            is_ball: true,
            capture_time_nanos: 0,
            position_sigma_cm: WM_MEASUREMENT_SIGMA_CM,
            clipped: false,
        }
    }
}

#[derive(Debug, Clone)]
pub struct TrackedObject {
    pub id: i32,
    pub label: String,
    pub field_x_cm: f64,
    pub field_y_cm: f64,
    pub confidence: f64,
    pub last_seen_nanos: i64,
    pub vel_x_cm_per_sec: f64,
    pub vel_y_cm_per_sec: f64,
    pub is_ball: bool,
    pub last_area_px: f64,
    pub position_sigma_cm: f64,
    pub last_predict_nanos: i64,
    pub observation_count: i32,
    pub contested: bool,
    pub invalidation_reason: Option<String>,
    pub filter: BallTrackFilter,
}

impl Default for TrackedObject {
    fn default() -> Self {
        Self::new(0, String::new(), 0.0, 0.0, true, 0)
    }
}

impl TrackedObject {
    pub fn new(
        id: i32,
        label: String,
        field_x_cm: f64,
        field_y_cm: f64,
        is_ball: bool,
        now_nanos: i64,
    ) -> Self {
        Self {
            id,
            label,
            field_x_cm,
            field_y_cm,
            confidence: 0.65,
            last_seen_nanos: now_nanos,
            vel_x_cm_per_sec: 0.0,
            vel_y_cm_per_sec: 0.0,
            is_ball,
            last_area_px: CHASE_MIN_CONTOUR_AREA_PX,
            position_sigma_cm: WM_MEASUREMENT_SIGMA_CM,
            last_predict_nanos: now_nanos,
            observation_count: 1,
            contested: false,
            invalidation_reason: None,
            filter: BallTrackFilter::at_rest(field_x_cm, field_y_cm),
        }
    }

    pub fn value(&self) -> f64 {
        if self.label.contains("Nectar") {
            NECTAR_VALUE
        } else if self.is_ball {
            POLLEN_VALUE
        } else {
            0.0
        }
    }

    pub fn distance_to(&self, x_cm: f64, y_cm: f64) -> f64 {
        (self.field_x_cm - x_cm).hypot(self.field_y_cm - y_cm)
    }

    pub fn age_sec(&self, now_nanos: i64) -> f64 {
        now_nanos.wrapping_sub(self.last_seen_nanos) as f64 / 1e9
    }

    pub fn is_chaseable(&self, now_nanos: i64) -> bool {
        !self.contested
            && self.age_sec(now_nanos) <= DEAD_RECKON_MAX_AGE_SEC
            && self.position_sigma_cm <= CHASE_MAX_SIGMA_CM
            && self.last_area_px >= CHASE_MIN_CONTOUR_AREA_PX
    }

    pub fn relative_to_robot(
        &self,
        robot_x_cm: f64,
        robot_y_cm: f64,
        heading_rad: f64,
    ) -> (f64, f64) {
        let dx = self.field_x_cm - robot_x_cm;
        let dy = self.field_y_cm - robot_y_cm;
        let bearing = wrap_degrees(heading_rad.to_degrees() - dy.atan2(dx).to_degrees());
        (dx.hypot(dy), bearing)
    }

    fn sync_from_filter(&mut self) {
        self.field_x_cm = self.filter.x_cm();
        self.field_y_cm = self.filter.y_cm();
        self.vel_x_cm_per_sec = self.filter.velocity_x_cm_per_sec();
        self.vel_y_cm_per_sec = self.filter.velocity_y_cm_per_sec();
        self.position_sigma_cm = self.filter.position_sigma_cm();
    }
}

#[derive(Debug, Clone, Copy)]
struct PoseSample {
    time_nanos: i64,
    x_cm: f64,
    y_cm: f64,
    heading_rad: f64,
}

#[derive(Debug, Default)]
pub struct WorldModel {
    tracks: Vec<TrackedObject>,
    pose_history: VecDeque<PoseSample>,
    next_id: i32,
    field_frame_active: Option<bool>,
    hive_x_cm: f64,
    hive_y_cm: f64,
    hive_confidence: f64,
    hive_seen_nanos: i64,
    last_update_nanos: Option<i64>,
}

impl WorldModel {
    pub fn new() -> Self {
        Self {
            next_id: 1,
            ..Self::default()
        }
    }

    pub fn update(
        &mut self,
        sightings: &[Sighting],
        pose_x_cm: Option<f64>,
        pose_y_cm: Option<f64>,
        heading_rad: f64,
        now_nanos: i64,
    ) {
        let has_field_pose = pose_x_cm.is_some_and(f64::is_finite)
            && pose_y_cm.is_some_and(f64::is_finite)
            && heading_rad.is_finite();
        if self
            .field_frame_active
            .is_some_and(|active| active != has_field_pose)
        {
            self.tracks.clear();
            self.pose_history.clear();
            self.hive_confidence = 0.0;
            self.hive_seen_nanos = 0;
        }
        self.field_frame_active = Some(has_field_pose);

        let dt_sec = self.last_update_nanos.map_or(0.0, |previous| {
            coerce_at_least(now_nanos.wrapping_sub(previous) as f64 / 1e9, 0.0)
        });
        self.last_update_nanos = Some(now_nanos);
        let current_pose = if has_field_pose {
            let sample = PoseSample {
                time_nanos: now_nanos,
                x_cm: pose_x_cm.unwrap(),
                y_cm: pose_y_cm.unwrap(),
                heading_rad,
            };
            self.record_pose(sample);
            Some(sample)
        } else {
            None
        };

        for track in &mut self.tracks {
            let track_dt = coerce_at_least(
                now_nanos.wrapping_sub(track.last_predict_nanos) as f64 / 1e9,
                0.0,
            );
            if track_dt > 0.0 {
                if has_field_pose {
                    track.filter.predict(track_dt, track.is_ball);
                }
                track.confidence *= (-track_dt / WM_CONFIDENCE_TAU_SEC).exp();
                track.last_predict_nanos = now_nanos;
                track.sync_from_filter();
            }
        }

        let mut used = BTreeSet::new();
        for sighting in sightings {
            if !sighting.distance_cm.is_finite()
                || sighting.distance_cm <= 0.0
                || !sighting.bearing_deg.is_finite()
            {
                continue;
            }
            let capture_nanos = if sighting.capture_time_nanos > 0 {
                sighting.capture_time_nanos.min(now_nanos)
            } else {
                now_nanos
            };
            let lag_sec = coerce_at_least(now_nanos.wrapping_sub(capture_nanos) as f64 / 1e9, 0.0);
            if lag_sec > 0.5 {
                continue;
            }
            let observation_pose =
                current_pose.and_then(|current| self.pose_at(capture_nanos, current));
            if current_pose.is_some() && observation_pose.is_none() {
                continue;
            }

            let bearing_rad = sighting.bearing_deg.to_radians();
            let forward_cm = sighting.distance_cm * bearing_rad.cos();
            let left_cm = -sighting.distance_cm * bearing_rad.sin();
            let (measured_x, measured_y) = if let Some(pose) = observation_pose {
                (
                    pose.x_cm + forward_cm * pose.heading_rad.cos()
                        - left_cm * pose.heading_rad.sin(),
                    pose.y_cm
                        + forward_cm * pose.heading_rad.sin()
                        + left_cm * pose.heading_rad.cos(),
                )
            } else {
                (forward_cm, left_cm)
            };
            let measurement_sigma = clamp(sighting.position_sigma_cm, 1.0, 100.0) + lag_sec * 10.0;
            let measurement_variance = measurement_sigma * measurement_sigma;

            let mut best_index = None;
            let mut best_distance = f64::INFINITY;
            for (index, track) in self.tracks.iter().enumerate() {
                if track.label != sighting.label || used.contains(&track.id) {
                    continue;
                }
                let dx = measured_x - track.field_x_cm;
                let dy = measured_y - track.field_y_cm;
                let distance = dx.hypot(dy);
                let normalized_distance = (dx * dx
                    / (track.filter.x_position_variance() + measurement_variance)
                    + dy * dy / (track.filter.y_position_variance() + measurement_variance))
                    .sqrt();
                let gate = WM_TRACK_MATCH_CM.max(
                    WM_GATE_SIGMA
                        * (track.filter.x_position_variance()
                            + track.filter.y_position_variance()
                            + 2.0 * measurement_variance)
                            .sqrt(),
                );
                if normalized_distance <= WM_GATE_SIGMA
                    && distance <= gate
                    && distance < best_distance
                {
                    best_index = Some(index);
                    best_distance = distance;
                }
            }

            if let Some(index) = best_index {
                let track = &mut self.tracks[index];
                if capture_nanos <= track.last_seen_nanos {
                    used.insert(track.id);
                    continue;
                }
                let compensated = if current_pose.is_some() && lag_sec > 0.0 {
                    if track.is_ball {
                        ball_physics::roll_with_default_deceleration(
                            measured_x,
                            measured_y,
                            track.vel_x_cm_per_sec,
                            track.vel_y_cm_per_sec,
                            lag_sec,
                        )
                    } else {
                        BallMotionState::new(
                            measured_x + track.vel_x_cm_per_sec * lag_sec,
                            measured_y + track.vel_y_cm_per_sec * lag_sec,
                            track.vel_x_cm_per_sec,
                            track.vel_y_cm_per_sec,
                        )
                    }
                } else {
                    BallMotionState::new(
                        measured_x,
                        measured_y,
                        track.vel_x_cm_per_sec,
                        track.vel_y_cm_per_sec,
                    )
                };
                track
                    .filter
                    .update(compensated.x_cm, compensated.y_cm, measurement_sigma);
                track.sync_from_filter();
                track.confidence = (track.confidence * 0.35 + 0.85).min(1.0);
                track.last_seen_nanos = capture_nanos;
                track.last_predict_nanos = now_nanos;
                track.last_area_px = sighting.contour_area;
                track.observation_count += 1;
                track.contested = false;
                track.invalidation_reason = None;
                used.insert(track.id);
            } else {
                let mut track = TrackedObject::new(
                    self.next_id,
                    sighting.label.clone(),
                    measured_x,
                    measured_y,
                    sighting.is_ball,
                    capture_nanos,
                );
                self.next_id = self.next_id.wrapping_add(1);
                track.last_area_px = sighting.contour_area;
                track.position_sigma_cm = measurement_sigma;
                track.filter =
                    BallTrackFilter::with_position_sigma(measured_x, measured_y, measurement_sigma);
                track.last_predict_nanos = now_nanos;
                used.insert(track.id);
                self.tracks.push(track);
            }
        }

        if current_pose.is_some() {
            self.invalidate_contested_balls(&used);
        }
        self.tracks.retain(|track| {
            let max_age = if track.is_ball {
                WM_BALL_MAX_AGE_SEC
            } else {
                WM_ROBOT_MAX_AGE_SEC
            };
            track.age_sec(now_nanos) <= max_age && track.confidence >= 0.05
        });
        if self.hive_seen_nanos != 0 && dt_sec > 0.0 {
            self.hive_confidence *= (-dt_sec / WM_CONFIDENCE_TAU_SEC).exp();
        }
    }

    fn record_pose(&mut self, sample: PoseSample) {
        if let Some(last) = self.pose_history.back() {
            if sample.time_nanos < last.time_nanos {
                return;
            }
            if sample.time_nanos == last.time_nanos {
                self.pose_history.pop_back();
            }
        }
        self.pose_history.push_back(sample);
        while self.pose_history.len() > 240 {
            self.pose_history.pop_front();
        }
    }

    fn pose_at(&self, time_nanos: i64, current: PoseSample) -> Option<PoseSample> {
        if time_nanos >= current.time_nanos || self.pose_history.is_empty() {
            return Some(current);
        }
        let mut before = *self.pose_history.front().unwrap();
        if time_nanos <= before.time_nanos {
            return (before.time_nanos.wrapping_sub(time_nanos) <= 250_000_000).then_some(before);
        }
        for &after in &self.pose_history {
            if after.time_nanos == time_nanos {
                return Some(after);
            }
            if after.time_nanos > time_nanos {
                let fraction = time_nanos.wrapping_sub(before.time_nanos) as f64
                    / after.time_nanos.wrapping_sub(before.time_nanos) as f64;
                let heading_delta =
                    wrap_degrees((after.heading_rad - before.heading_rad).to_degrees())
                        .to_radians();
                return Some(PoseSample {
                    time_nanos,
                    x_cm: before.x_cm + fraction * (after.x_cm - before.x_cm),
                    y_cm: before.y_cm + fraction * (after.y_cm - before.y_cm),
                    heading_rad: before.heading_rad + fraction * heading_delta,
                });
            }
            before = after;
        }
        Some(current)
    }

    fn invalidate_contested_balls(&mut self, used: &BTreeSet<i32>) {
        let active_opponents: Vec<TrackedObject> = self
            .tracks
            .iter()
            .filter(|track| !track.is_ball && track.label != "Flower" && track.confidence > 0.1)
            .cloned()
            .collect();
        for ball in &mut self.tracks {
            if !ball.is_ball || used.contains(&ball.id) || ball.contested {
                continue;
            }
            for opponent in &active_opponents {
                let travel_x = opponent.vel_x_cm_per_sec * WM_CONTEST_LOOKAHEAD_SEC;
                let travel_y = opponent.vel_y_cm_per_sec * WM_CONTEST_LOOKAHEAD_SEC;
                let distance = point_to_segment_distance(
                    ball.field_x_cm,
                    ball.field_y_cm,
                    opponent.field_x_cm - travel_x,
                    opponent.field_y_cm - travel_y,
                    opponent.field_x_cm + travel_x,
                    opponent.field_y_cm + travel_y,
                );
                if distance <= WM_OPPONENT_CONTACT_RADIUS_CM {
                    Self::invalidate_track(ball, &format!("opponent {} crossing", opponent.id));
                    break;
                }
            }
        }
    }

    fn invalidate_track(track: &mut TrackedObject, reason: &str) {
        if track.contested {
            track.invalidation_reason = Some(reason.to_owned());
            return;
        }
        track.filter.inflate_position(WM_CONTEST_POSITION_SIGMA_CM);
        track.contested = true;
        track.invalidation_reason = Some(reason.to_owned());
        track.confidence *= 0.35;
        track.sync_from_filter();
    }

    pub fn invalidate_ball(&mut self, id: i32, reason: &str) {
        if let Some(track) = self
            .tracks
            .iter_mut()
            .find(|track| track.id == id && track.is_ball)
        {
            Self::invalidate_track(track, reason);
        }
    }

    pub fn update_hive(
        &mut self,
        target: Option<&HiveTarget>,
        pose_x_cm: Option<f64>,
        pose_y_cm: Option<f64>,
        heading_rad: f64,
        now_nanos: i64,
    ) {
        let Some(target) = target else { return };
        let bearing = target.bearing_deg.to_radians();
        let forward = target.distance_cm * bearing.cos();
        let left = -target.distance_cm * bearing.sin();
        if let (Some(x), Some(y)) = (pose_x_cm, pose_y_cm) {
            self.hive_x_cm = x + forward * heading_rad.cos() - left * heading_rad.sin();
            self.hive_y_cm = y + forward * heading_rad.sin() + left * heading_rad.cos();
        }
        self.hive_confidence = if self.hive_confidence > 0.0 {
            (self.hive_confidence * 0.5 + 0.8).min(1.0)
        } else {
            0.8
        };
        self.hive_seen_nanos = now_nanos;
    }

    pub fn balls(&self) -> Vec<TrackedObject> {
        let mut balls: Vec<_> = self
            .tracks
            .iter()
            .filter(|track| track.is_ball)
            .cloned()
            .collect();
        balls.sort_by(|a, b| b.confidence.total_cmp(&a.confidence));
        balls
    }

    pub fn chaseable_balls(&self, now_nanos: i64) -> Vec<TrackedObject> {
        self.balls()
            .into_iter()
            .filter(|track| track.is_chaseable(now_nanos))
            .collect()
    }

    pub fn chaseable_balls_at_last_update(&self) -> Vec<TrackedObject> {
        self.chaseable_balls(self.last_update_nanos.unwrap_or(0))
    }

    pub fn track_by_id(&self, id: i32) -> Option<TrackedObject> {
        self.tracks.iter().find(|track| track.id == id).cloned()
    }

    pub fn remove_ball(&mut self, id: i32) {
        self.tracks.retain(|track| track.id != id || !track.is_ball);
    }

    pub fn flowers(&self) -> Vec<TrackedObject> {
        self.tracks
            .iter()
            .filter(|track| !track.is_ball && track.label == "Flower")
            .cloned()
            .collect()
    }

    pub fn opponents(&self) -> Vec<TrackedObject> {
        let mut opponents: Vec<_> = self
            .tracks
            .iter()
            .filter(|track| !track.is_ball && track.label != "Flower")
            .cloned()
            .collect();
        opponents.sort_by(|a, b| b.confidence.total_cmp(&a.confidence));
        opponents
    }

    pub fn hive(&self) -> Option<(f64, f64)> {
        (self.hive_confidence > 0.1).then_some((self.hive_x_cm, self.hive_y_cm))
    }

    pub fn hive_confidence(&self) -> f64 {
        self.hive_confidence
    }

    pub fn clear(&mut self) {
        self.tracks.clear();
        self.pose_history.clear();
        self.field_frame_active = None;
        self.hive_confidence = 0.0;
        self.hive_seen_nanos = 0;
        self.last_update_nanos = None;
    }

    pub fn summary(&self) -> String {
        let now = self.last_update_nanos.unwrap_or(0);
        let all_balls = self.balls();
        let modeled = all_balls
            .iter()
            .filter(|track| track.age_sec(now) > WM_VISIBLE_FRESH_SEC)
            .count();
        let contested = all_balls.iter().filter(|track| track.contested).count();
        let hive = self.hive().map_or_else(
            || "no".to_owned(),
            |_| format!("yes({:.0}%)", self.hive_confidence * 100.0),
        );
        format!(
            "balls:{} ({} model, {} contested) flowers:{} opp:{} hive:{}",
            all_balls.len(),
            modeled,
            contested,
            self.flowers().len(),
            self.opponents().len(),
            hive,
        )
    }

    pub fn chase_utility_of(
        &self,
        track: &TrackedObject,
        robot_x_cm: f64,
        robot_y_cm: f64,
        now_nanos: i64,
    ) -> f64 {
        let distance = track.distance_to(robot_x_cm, robot_y_cm);
        let visibility = if track.age_sec(now_nanos) <= WM_VISIBLE_FRESH_SEC {
            1.0
        } else {
            0.75
        };
        let certainty = 1.0 / (1.0 + track.position_sigma_cm / 50.0);
        track.value() * track.confidence * PRIORITY_VALUE_WEIGHT * certainty * visibility
            / (1.0 + distance / 100.0 * PRIORITY_DISTANCE_WEIGHT)
    }

    pub fn best_ball_to_chase(
        &self,
        robot_x_cm: f64,
        robot_y_cm: f64,
        remaining_slots: i32,
        now_nanos: i64,
    ) -> Option<TrackedObject> {
        if remaining_slots <= 0 {
            return None;
        }
        let candidates = self.chaseable_balls(now_nanos);
        let mut best: Option<TrackedObject> = None;
        for candidate in candidates {
            let replace = match &best {
                None => true,
                Some(current) if remaining_slots == 1 && LAST_SLOT_PREFER_HIGHEST_VALUE => {
                    candidate.value() > current.value()
                        || (candidate.value() == current.value()
                            && candidate.distance_to(robot_x_cm, robot_y_cm)
                                > current.distance_to(robot_x_cm, robot_y_cm))
                }
                Some(current) => {
                    self.chase_utility_of(&candidate, robot_x_cm, robot_y_cm, now_nanos)
                        > self.chase_utility_of(current, robot_x_cm, robot_y_cm, now_nanos)
                }
            };
            if replace {
                best = Some(candidate);
            }
        }
        best
    }
}

impl WorldModelLogPayload for WorldModel {
    fn log_payload(&self) -> Vec<(String, JsonValue)> {
        let encode_track = |track: &TrackedObject, extended: bool| {
            let mut fields = vec![
                ("id".to_owned(), track.id.into()),
                ("x".to_owned(), track.field_x_cm.into()),
                ("y".to_owned(), track.field_y_cm.into()),
                ("conf".to_owned(), track.confidence.into()),
            ];
            if extended {
                fields.extend([
                    ("vx".to_owned(), track.vel_x_cm_per_sec.into()),
                    ("vy".to_owned(), track.vel_y_cm_per_sec.into()),
                    ("lbl".to_owned(), track.label.clone().into()),
                    ("sigmaCm".to_owned(), track.position_sigma_cm.into()),
                    ("contested".to_owned(), track.contested.into()),
                    (
                        "invalidatedBy".to_owned(),
                        track
                            .invalidation_reason
                            .clone()
                            .map_or(JsonValue::Null, JsonValue::from),
                    ),
                    ("observations".to_owned(), track.observation_count.into()),
                ]);
            } else if track.label != "Flower" {
                fields.extend([
                    ("vx".to_owned(), track.vel_x_cm_per_sec.into()),
                    ("vy".to_owned(), track.vel_y_cm_per_sec.into()),
                ]);
            }
            JsonValue::Object(fields)
        };
        vec![
            (
                "balls".to_owned(),
                JsonValue::Array(
                    self.balls()
                        .iter()
                        .map(|track| encode_track(track, true))
                        .collect(),
                ),
            ),
            (
                "opp".to_owned(),
                JsonValue::Array(
                    self.opponents()
                        .iter()
                        .map(|track| encode_track(track, false))
                        .collect(),
                ),
            ),
            (
                "flowers".to_owned(),
                JsonValue::Array(
                    self.flowers()
                        .iter()
                        .map(|track| encode_track(track, false))
                        .collect(),
                ),
            ),
            (
                "hiveX".to_owned(),
                self.hive()
                    .map_or(JsonValue::Null, |_| self.hive_x_cm.into()),
            ),
            (
                "hiveY".to_owned(),
                self.hive()
                    .map_or(JsonValue::Null, |_| self.hive_y_cm.into()),
            ),
            ("hiveConf".to_owned(), self.hive_confidence.into()),
        ]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PlannerAction {
    CollectBall,
    GoScore,
    UseFlower,
    Park,
    #[default]
    Hold,
}

impl PlannerAction {
    pub fn name(self) -> &'static str {
        match self {
            Self::CollectBall => "COLLECT_BALL",
            Self::GoScore => "GO_SCORE",
            Self::UseFlower => "USE_FLOWER",
            Self::Park => "PARK",
            Self::Hold => "HOLD",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PlannerDecision {
    pub action: PlannerAction,
    pub target_id: i32,
    pub target_label: String,
    pub target_field_x_cm: f64,
    pub target_field_y_cm: f64,
    pub expected_value: f64,
    pub estimated_cost_sec: f64,
    pub rationale: String,
}

impl Default for PlannerDecision {
    fn default() -> Self {
        Self {
            action: PlannerAction::Hold,
            target_id: -1,
            target_label: String::new(),
            target_field_x_cm: 0.0,
            target_field_y_cm: 0.0,
            expected_value: 0.0,
            estimated_cost_sec: 0.0,
            rationale: "starting".to_owned(),
        }
    }
}

#[derive(Debug, Default, Clone, Copy)]
pub struct StrategicPlanner;

impl StrategicPlanner {
    pub fn new() -> Self {
        Self
    }

    pub fn decide(
        &self,
        world: &WorldModel,
        balls_held: i32,
        time_remaining_sec: f64,
        robot_x_cm: f64,
        robot_y_cm: f64,
    ) -> PlannerDecision {
        let hive = world.hive();
        let distance_to_hive = hive.map_or(150.0, |(x, y)| (x - robot_x_cm).hypot(y - robot_y_cm));
        let score_time = distance_to_hive / ROBOT_SPEED_CM_PER_SEC + PLANNER_SCORE_TOTAL_SEC;

        if time_remaining_sec <= PLANNER_PARK_SEC + 2.0 {
            return PlannerDecision {
                action: PlannerAction::Park,
                estimated_cost_sec: PLANNER_PARK_SEC,
                rationale: format!("PARK: {time_remaining_sec:.0}s left"),
                ..PlannerDecision::default()
            };
        }
        if balls_held > 0 && time_remaining_sec <= score_time + PLANNER_ENDGAME_MARGIN_SEC {
            return PlannerDecision {
                action: PlannerAction::GoScore,
                target_label: "Hive".to_owned(),
                expected_value: balls_held as f64 * POLLEN_VALUE,
                estimated_cost_sec: score_time,
                rationale: format!(
                    "ENDGAME score run: {time_remaining_sec:.0}s left, need {score_time:.1}s"
                ),
                ..PlannerDecision::default()
            };
        }
        if balls_held >= MAX_BALLS_HELD
            && let Some((hive_x, hive_y)) = hive
        {
            return PlannerDecision {
                action: PlannerAction::GoScore,
                target_label: "Hive".to_owned(),
                target_field_x_cm: hive_x,
                target_field_y_cm: hive_y,
                expected_value: balls_held as f64 * POLLEN_VALUE,
                estimated_cost_sec: score_time,
                rationale: format!("FULL ({balls_held} balls) -> score"),
                ..PlannerDecision::default()
            };
        }

        let opponents = world.opponents();
        let mut best_ball: Option<TrackedObject> = None;
        let mut best_density = 0.0;
        let mut best_time = 0.0;
        let mut best_effective_value = 0.0;
        for ball in world.chaseable_balls_at_last_update() {
            let distance = ball.distance_to(robot_x_cm, robot_y_cm);
            let time = distance / ROBOT_SPEED_CM_PER_SEC + PLANNER_COLLECT_HANDLE_SEC;
            let mut value = ball.value() * ball.confidence;
            if opponents
                .iter()
                .any(|opponent| opponent.distance_to(ball.field_x_cm, ball.field_y_cm) < distance)
            {
                value *= PLANNER_OPPONENT_DISCOUNT;
            }
            if time_remaining_sec < time + score_time + PLANNER_ENDGAME_MARGIN_SEC {
                continue;
            }
            let density = value / (1.0 + time);
            if density > best_density {
                best_density = density;
                best_time = time;
                best_effective_value = value;
                best_ball = Some(ball);
            }
        }

        let mut best_flower: Option<TrackedObject> = None;
        let mut flower_density = 0.0;
        let mut flower_time = 0.0;
        if FLOWER_PULL_ENABLED && balls_held < MAX_BALLS_HELD {
            for flower in world.flowers() {
                let distance = flower.distance_to(robot_x_cm, robot_y_cm);
                let time = distance / ROBOT_SPEED_CM_PER_SEC + PLANNER_FLOWER_TOTAL_SEC;
                let density = POLLEN_VALUE * flower.confidence / (1.0 + time);
                if time_remaining_sec < time + score_time + PLANNER_ENDGAME_MARGIN_SEC {
                    continue;
                }
                if density > flower_density {
                    flower_density = density;
                    flower_time = time;
                    best_flower = Some(flower);
                }
            }
        }

        let score_density = if balls_held > 0 {
            balls_held as f64 * POLLEN_VALUE / (1.0 + score_time)
        } else {
            0.0
        };
        let flower_wins = best_flower.is_some()
            && flower_density > best_density
            && flower_density > score_density;
        let ball_wins = best_ball.is_some() && best_density > score_density;
        if balls_held > 0
            && !ball_wins
            && !flower_wins
            && let Some((hive_x, hive_y)) = hive
        {
            return PlannerDecision {
                action: PlannerAction::GoScore,
                target_label: "Hive".to_owned(),
                target_field_x_cm: hive_x,
                target_field_y_cm: hive_y,
                expected_value: balls_held as f64 * POLLEN_VALUE,
                estimated_cost_sec: score_time,
                rationale: format!(
                    "score beats collecting ({score_density:.2} vs {best_density:.2} density)"
                ),
                ..PlannerDecision::default()
            };
        }
        if flower_wins {
            let flower = best_flower.unwrap();
            return PlannerDecision {
                action: PlannerAction::UseFlower,
                target_id: flower.id,
                target_label: flower.label,
                target_field_x_cm: flower.field_x_cm,
                target_field_y_cm: flower.field_y_cm,
                expected_value: POLLEN_VALUE,
                estimated_cost_sec: flower_time,
                rationale: format!("best density {flower_density:.3} (flower)"),
            };
        }
        if ball_wins || (best_ball.is_some() && balls_held == 0) {
            let ball = best_ball.unwrap();
            return PlannerDecision {
                action: PlannerAction::CollectBall,
                target_id: ball.id,
                target_label: ball.label.clone(),
                target_field_x_cm: ball.field_x_cm,
                target_field_y_cm: ball.field_y_cm,
                expected_value: best_effective_value,
                estimated_cost_sec: best_time,
                rationale: format!(
                    "best density {:.3} (val {:.1} conf {:.0}%)",
                    best_density,
                    ball.value(),
                    ball.confidence * 100.0,
                ),
            };
        }
        PlannerDecision {
            rationale: "nothing worth doing — hold & scan".to_owned(),
            estimated_cost_sec: 0.0,
            ..PlannerDecision::default()
        }
    }
}

#[derive(Debug, Default)]
pub struct AutonomyModelAdapter {
    pub world: WorldModel,
    planner: StrategicPlanner,
}

impl AutonomyModelAdapter {
    pub fn new() -> Self {
        Self {
            world: WorldModel::new(),
            planner: StrategicPlanner::new(),
        }
    }
}

impl crate::opmodes::teleop::WorldPlanner for AutonomyModelAdapter {
    fn update(
        &mut self,
        sightings: &[Sighting],
        pose_x_cm: Option<f64>,
        pose_y_cm: Option<f64>,
        heading_rad: f64,
        now_nanos: i64,
    ) {
        self.world
            .update(sightings, pose_x_cm, pose_y_cm, heading_rad, now_nanos);
    }

    fn update_hive(
        &mut self,
        target: Option<&HiveTarget>,
        pose_x_cm: Option<f64>,
        pose_y_cm: Option<f64>,
        heading_rad: f64,
        now_nanos: i64,
    ) {
        self.world
            .update_hive(target, pose_x_cm, pose_y_cm, heading_rad, now_nanos);
    }

    fn chaseable_balls(&self, now_nanos: i64) -> Vec<TrackedObject> {
        self.world.chaseable_balls(now_nanos)
    }

    fn opponents(&self) -> Vec<TrackedObject> {
        self.world.opponents()
    }

    fn invalidate_ball(&mut self, id: i32, reason: &str) {
        self.world.invalidate_ball(id, reason);
    }

    fn remove_ball(&mut self, id: i32) {
        self.world.remove_ball(id);
    }

    fn hive(&self) -> Option<(f64, f64)> {
        self.world.hive()
    }

    fn summary(&self) -> String {
        self.world.summary()
    }

    fn decide(
        &mut self,
        balls_held: i32,
        remaining_sec: f64,
        robot_x_cm: f64,
        robot_y_cm: f64,
    ) -> PlannerDecision {
        self.planner.decide(
            &self.world,
            balls_held,
            remaining_sec,
            robot_x_cm,
            robot_y_cm,
        )
    }
}

impl crate::opmodes::autonomous::AutonomyModel for AutonomyModelAdapter {
    fn reset_planner(&mut self) {
        self.planner = StrategicPlanner::new();
    }

    fn decide(
        &mut self,
        balls_held: i32,
        time_remaining_sec: f64,
        robot_x_cm: f64,
        robot_y_cm: f64,
    ) -> PlannerDecision {
        crate::opmodes::teleop::WorldPlanner::decide(
            self,
            balls_held,
            time_remaining_sec,
            robot_x_cm,
            robot_y_cm,
        )
    }

    fn update(
        &mut self,
        sightings: &[Sighting],
        pose_x_cm: f64,
        pose_y_cm: f64,
        heading_rad: f64,
        now_nanos: i64,
    ) {
        self.world.update(
            sightings,
            Some(pose_x_cm),
            Some(pose_y_cm),
            heading_rad,
            now_nanos,
        );
    }

    fn update_hive(
        &mut self,
        target: Option<&HiveTarget>,
        pose_x_cm: f64,
        pose_y_cm: f64,
        heading_rad: f64,
        now_nanos: i64,
    ) {
        self.world.update_hive(
            target,
            Some(pose_x_cm),
            Some(pose_y_cm),
            heading_rad,
            now_nanos,
        );
    }

    fn track_by_id(&self, id: i32) -> Option<TrackedObject> {
        self.world.track_by_id(id)
    }

    fn flowers(&self) -> Vec<TrackedObject> {
        self.world.flowers()
    }

    fn opponents(&self) -> Vec<TrackedObject> {
        self.world.opponents()
    }

    fn remove_ball(&mut self, id: i32) {
        self.world.remove_ball(id);
    }

    fn invalidate_ball(&mut self, id: i32, reason: &str) {
        self.world.invalidate_ball(id, reason);
    }

    fn hive(&self) -> Option<(f64, f64)> {
        self.world.hive()
    }

    fn hive_confidence(&self) -> f64 {
        self.world.hive_confidence()
    }

    fn summary(&self) -> String {
        self.world.summary()
    }
}

fn point_to_segment_distance(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let dx = bx - ax;
    let dy = by - ay;
    let length_squared = dx * dx + dy * dy;
    let fraction = if length_squared < 1e-9 {
        0.0
    } else {
        clamp(((px - ax) * dx + (py - ay) * dy) / length_squared, 0.0, 1.0)
    };
    (px - (ax + fraction * dx)).hypot(py - (ay + fraction * dy))
}

fn coerce_at_least(value: f64, minimum: f64) -> f64 {
    if value < minimum { minimum } else { value }
}

fn clamp(value: f64, minimum: f64, maximum: f64) -> f64 {
    if value < minimum {
        minimum
    } else if value > maximum {
        maximum
    } else {
        value
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    fn ball(distance_cm: f64, bearing_deg: f64) -> Sighting {
        Sighting {
            label: "Pollen".to_owned(),
            distance_cm,
            bearing_deg,
            contour_area: 500.0,
            is_ball: true,
            ..Sighting::default()
        }
    }

    #[test]
    fn phase_clock_reserves_endgame_time() {
        let now = Cell::new(1_000_000_000);
        let clock = PhaseClock::new(30.0, || now.get());
        now.set(11_000_000_000);
        assert_eq!(clock.elapsed_sec(), 10.0);
        assert_eq!(clock.remaining_sec(), 20.0);
        assert!(clock.fits(20.0));
        assert_eq!(clock.deadline_nanos(9_000.0, 3.0), 20_000_000_000);
        now.set(40_000_000_000);
        assert_eq!(clock.remaining_sec(), 0.0);
        assert_eq!(clock.deadline_nanos(9_000.0, 3.0), 40_000_000_000);
    }

    #[test]
    fn capture_time_pose_is_used_for_field_coordinates() {
        let mut world = WorldModel::new();
        world.update(&[], Some(0.0), Some(0.0), 0.0, 1_000_000_000);
        let delayed = Sighting {
            capture_time_nanos: 1_000_000_000,
            ..ball(100.0, 0.0)
        };
        world.update(&[delayed], Some(50.0), Some(0.0), 0.0, 1_100_000_000);
        let track = world.balls().remove(0);
        assert!((track.field_x_cm - 100.0).abs() < 1e-9);
        assert_eq!(track.last_seen_nanos, 1_000_000_000);
        assert_eq!(track.last_predict_nanos, 1_100_000_000);
    }

    #[test]
    fn duplicate_capture_is_not_fused_as_a_new_observation() {
        let mut world = WorldModel::new();
        let sighting = Sighting {
            capture_time_nanos: 1_000_000_000,
            ..ball(100.0, 0.0)
        };
        world.update(
            std::slice::from_ref(&sighting),
            None,
            None,
            0.0,
            1_000_000_000,
        );
        let initial_confidence = world.balls()[0].confidence;

        world.update(
            std::slice::from_ref(&sighting),
            None,
            None,
            0.0,
            1_020_000_000,
        );
        let track = world.balls().remove(0);
        assert_eq!(track.observation_count, 1);
        assert_eq!(track.last_seen_nanos, 1_000_000_000);
        assert!(track.confidence < initial_confidence);

        let newer = Sighting {
            capture_time_nanos: 1_020_000_000,
            ..sighting
        };
        world.update(&[newer], None, None, 0.0, 1_020_000_000);
        assert_eq!(world.balls()[0].observation_count, 2);
    }

    #[test]
    fn robot_relative_mode_keeps_original_left_bearing_convention() {
        let mut world = WorldModel::new();
        world.update(&[ball(100.0, 30.0)], None, None, 0.0, 1_000_000_000);
        let track = world.balls().remove(0);
        assert!((track.field_x_cm - 100.0 * 30.0_f64.to_radians().cos()).abs() < 1e-9);
        assert!((track.field_y_cm + 50.0).abs() < 1e-9);
        assert!(world.chaseable_balls(1_000_000_000)[0].is_chaseable(1_000_000_000));
    }

    #[test]
    fn opponent_contact_invalidates_unseen_ball_and_resighting_restores_it() {
        let mut world = WorldModel::new();
        world.update(
            &[ball(100.0, 0.0)],
            Some(0.0),
            Some(0.0),
            0.0,
            1_000_000_000,
        );
        let opponent = Sighting {
            label: "Robot".to_owned(),
            distance_cm: 90.0,
            contour_area: 5_000.0,
            is_ball: false,
            ..ball(90.0, 0.0)
        };
        world.update(&[opponent], Some(0.0), Some(0.0), 0.0, 1_100_000_000);
        assert!(world.balls()[0].contested);
        assert!(world.chaseable_balls(1_100_000_000).is_empty());
        world.update(
            &[ball(100.0, 0.0)],
            Some(0.0),
            Some(0.0),
            0.0,
            1_200_000_000,
        );
        assert!(!world.balls()[0].contested);
        assert_eq!(world.balls()[0].observation_count, 2);
    }

    #[test]
    fn switching_coordinate_frames_clears_stale_tracks() {
        let mut world = WorldModel::new();
        world.update(
            &[ball(100.0, 0.0)],
            Some(0.0),
            Some(0.0),
            0.0,
            1_000_000_000,
        );
        world.update(&[], None, None, 0.0, 1_100_000_000);
        assert!(world.balls().is_empty());
        assert!(world.hive().is_none());
    }

    #[test]
    fn hive_memory_decays_and_preserves_alliance_target_coordinates() {
        let mut world = WorldModel::new();
        let target = HiveTarget {
            distance_cm: 100.0,
            bearing_deg: 0.0,
            ..HiveTarget::default()
        };
        world.update(&[], Some(20.0), Some(30.0), 0.0, 900_000_000);
        world.update_hive(Some(&target), Some(20.0), Some(30.0), 0.0, 1_000_000_000);
        assert_eq!(world.hive(), Some((120.0, 30.0)));
        world.update(&[], Some(20.0), Some(30.0), 0.0, 11_000_000_000);
        assert!(world.hive_confidence() < 0.8 * 0.9);
    }

    #[test]
    fn planner_budgets_park_full_payload_and_collection() {
        let mut world = WorldModel::new();
        world.update(
            &[ball(100.0, 0.0)],
            Some(0.0),
            Some(0.0),
            0.0,
            1_000_000_000,
        );
        let planner = StrategicPlanner::new();
        assert_eq!(
            planner.decide(&world, 0, 30.0, 0.0, 0.0).action,
            PlannerAction::CollectBall
        );
        assert_eq!(
            planner.decide(&world, 0, 4.0, 0.0, 0.0).action,
            PlannerAction::Park
        );
        world.update_hive(
            Some(&HiveTarget {
                distance_cm: 50.0,
                ..HiveTarget::default()
            }),
            Some(0.0),
            Some(0.0),
            0.0,
            1_000_000_000,
        );
        let full = planner.decide(&world, MAX_BALLS_HELD, 30.0, 0.0, 0.0);
        assert_eq!(full.action, PlannerAction::GoScore);
        assert_eq!(full.target_field_x_cm, 50.0);
        assert!(full.estimated_cost_sec > 0.0);
    }

    #[test]
    fn close_opponent_discounts_contested_target_value() {
        let mut world = WorldModel::new();
        world.update(
            &[ball(100.0, 0.0)],
            Some(0.0),
            Some(0.0),
            0.0,
            1_000_000_000,
        );
        let opponent = Sighting {
            label: "Robot".to_owned(),
            distance_cm: 20.0,
            is_ball: false,
            contour_area: 5_000.0,
            ..ball(20.0, 0.0)
        };
        world.update(&[opponent], Some(0.0), Some(0.0), 0.0, 1_100_000_000);
        let contested = StrategicPlanner::new().decide(&world, 0, 30.0, 0.0, 0.0);
        assert_eq!(contested.action, PlannerAction::CollectBall);
        assert!(contested.expected_value < POLLEN_VALUE);
    }

    #[test]
    fn removal_and_expiry_do_not_resurrect_collected_balls() {
        let mut world = WorldModel::new();
        world.update(
            &[ball(100.0, 0.0)],
            Some(0.0),
            Some(0.0),
            0.0,
            1_000_000_000,
        );
        let id = world.balls()[0].id;
        world.remove_ball(id);
        assert!(world.track_by_id(id).is_none());
        world.update(
            &[ball(100.0, 0.0)],
            Some(0.0),
            Some(0.0),
            0.0,
            1_100_000_000,
        );
        assert_ne!(world.balls()[0].id, id);
        world.update(&[], Some(0.0), Some(0.0), 0.0, 50_000_000_000);
        assert!(world.balls().is_empty());
    }
}
