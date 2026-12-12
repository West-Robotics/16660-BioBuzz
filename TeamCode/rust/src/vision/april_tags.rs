//! AprilTag SDK measurements transported through the versioned JNI batches.

use crate::globals::{APRILTAG_PHYSICAL_WIDTH_MM, TeamColor, team_cluster_names, team_tag_ids};
use crate::hive_scoring::HiveTarget;

use super::config::{CameraId, PixelPoint, VisionConfig, VisionTuning};

const FIELD_COUNT: usize = 18;
const MAX_TARGET_AGE_NANOS: i64 = (VisionTuning::CONF_STALE_AFTER_MS * 1_000_000.0) as i64;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AprilTagKind {
    Single,
    Cluster,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AprilTagPose {
    pub range_cm: f64,
    pub bearing_deg: f64,
    pub yaw_deg: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub x_cm: f64,
    pub y_cm: f64,
    pub z_cm: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AprilTagMeasurement {
    pub camera: CameraId,
    pub id: i32,
    pub kind: AprilTagKind,
    pub capture_time_nanos: i64,
    pub center: Option<PixelPoint>,
    pub corners: Vec<PixelPoint>,
    pub ftc_pose: Option<AprilTagPose>,
    pub metadata_short_name: Option<String>,
    pub percent_cluster_found: Option<i32>,
}

impl AprilTagMeasurement {
    pub fn parse(record: &str) -> Result<Self, String> {
        let fields: Vec<_> = record.split('\u{1f}').collect();
        if fields.len() != FIELD_COUNT {
            return Err(format!(
                "aprilTag requires {FIELD_COUNT} unit-separator fields, got {}",
                fields.len()
            ));
        }
        let camera = match fields[0] {
            "up" => CameraId::Up,
            "front" => CameraId::Front,
            value => return Err(format!("invalid aprilTag camera {value:?}")),
        };
        let id = fields[1]
            .parse::<i32>()
            .map_err(|error| format!("invalid aprilTag id: {error}"))?;
        let kind = match fields[2] {
            "single" => AprilTagKind::Single,
            "cluster" => AprilTagKind::Cluster,
            value => return Err(format!("invalid aprilTag kind {value:?}")),
        };
        let capture_time_nanos = fields[3]
            .parse::<i64>()
            .map_err(|error| format!("invalid aprilTag capture time: {error}"))?;
        if capture_time_nanos <= 0 {
            return Err("aprilTag capture time must be positive".to_owned());
        }
        let center = match (
            optional_float(fields[4], "centerX")?,
            optional_float(fields[5], "centerY")?,
        ) {
            (Some(x), Some(y)) => Some(PixelPoint::new(x, y)),
            (None, None) => None,
            _ => return Err("aprilTag center requires both x and y".to_owned()),
        };
        let corners = parse_corners(fields[6])?;
        let has_pose = match fields[7] {
            "true" => true,
            "false" => false,
            value => return Err(format!("invalid aprilTag hasFtcPose {value:?}")),
        };
        let pose_values = fields[8..16]
            .iter()
            .enumerate()
            .map(|(index, value)| optional_float(value, POSE_FIELD_NAMES[index]))
            .collect::<Result<Vec<_>, _>>()?;
        let ftc_pose = if has_pose {
            if pose_values.iter().any(Option::is_none) {
                return Err("aprilTag FTC pose requires all eight pose fields".to_owned());
            }
            let values: Vec<f64> = pose_values.into_iter().flatten().collect();
            Some(AprilTagPose {
                range_cm: values[0],
                bearing_deg: values[1],
                yaw_deg: values[2],
                pitch_deg: values[3],
                roll_deg: values[4],
                x_cm: values[5],
                y_cm: values[6],
                z_cm: values[7],
            })
        } else {
            if pose_values.iter().any(Option::is_some) {
                return Err("aprilTag pose fields must be empty without FTC pose".to_owned());
            }
            None
        };
        let metadata_short_name = (!fields[16].is_empty()).then(|| fields[16].to_owned());
        let percent_cluster_found = if fields[17].is_empty() {
            None
        } else {
            Some(
                fields[17]
                    .parse::<i32>()
                    .map_err(|error| format!("invalid aprilTag cluster percentage: {error}"))?,
            )
        };

        match kind {
            AprilTagKind::Single => {
                if id < 0 {
                    return Err("single aprilTag id must be nonnegative".to_owned());
                }
                if metadata_short_name.is_some() || percent_cluster_found.is_some() {
                    return Err("single aprilTag cannot contain cluster metadata".to_owned());
                }
                if !corners.is_empty() && corners.len() != 4 {
                    return Err("single aprilTag corners must be empty or a quad".to_owned());
                }
            }
            AprilTagKind::Cluster => {
                if id != -1 {
                    return Err("cluster aprilTag id must be -1".to_owned());
                }
                if center.is_some() || !corners.is_empty() || metadata_short_name.is_none() {
                    return Err(
                        "cluster aprilTag has inconsistent pixel or metadata fields".to_owned()
                    );
                }
                if !percent_cluster_found.is_some_and(|percent| (0..=100).contains(&percent)) {
                    return Err("cluster aprilTag percentage must be in 0..=100".to_owned());
                }
            }
        }

        Ok(Self {
            camera,
            id,
            kind,
            capture_time_nanos,
            center,
            corners,
            ftc_pose,
            metadata_short_name,
            percent_cluster_found,
        })
    }

    pub fn pixel_diagonal(&self) -> f64 {
        let mut diagonal = 0.0_f64;
        for (index, left) in self.corners.iter().enumerate() {
            for right in &self.corners[index + 1..] {
                diagonal = diagonal.max((left.x - right.x).hypot(left.y - right.y));
            }
        }
        diagonal
    }

    fn hive_target(&self, team: TeamColor) -> Option<HiveTarget> {
        if self.camera != CameraId::Up {
            return None;
        }
        match self.kind {
            AprilTagKind::Cluster => {
                let label = self.metadata_short_name.as_ref()?;
                if !team_cluster_names(team).contains(label.as_str()) {
                    return None;
                }
                let pose = self.ftc_pose.as_ref()?;
                if pose.range_cm <= 0.0 {
                    return None;
                }
                let intrinsics = VisionConfig::up_camera().intrinsics;
                Some(HiveTarget {
                    tag_id: -1,
                    label: label.clone(),
                    distance_cm: pose.range_cm,
                    bearing_deg: pose.bearing_deg,
                    screen_x: intrinsics.center_x
                        + intrinsics.focal_length_px * pose.bearing_deg.to_radians().tan(),
                    screen_y: intrinsics.center_y,
                    pixel_diagonal: 0.0,
                    percent_cluster_found: self.percent_cluster_found?,
                    from_ftc_pose: true,
                    timestamp_nanos: self.capture_time_nanos,
                })
            }
            AprilTagKind::Single => {
                if !team_tag_ids(team).contains(&self.id) {
                    return None;
                }
                let center = self.center?;
                let pixel_diagonal = self.pixel_diagonal();
                let (distance_cm, bearing_deg, from_ftc_pose) = if let Some(pose) = &self.ftc_pose {
                    if pose.range_cm <= 0.0 {
                        return None;
                    }
                    (pose.range_cm, pose.bearing_deg, true)
                } else {
                    if pixel_diagonal <= 1.0 {
                        return None;
                    }
                    let intrinsics = VisionConfig::up_camera().intrinsics;
                    let side_px = pixel_diagonal / 2.0_f64.sqrt();
                    (
                        intrinsics.focal_length_px * APRILTAG_PHYSICAL_WIDTH_MM / side_px / 10.0,
                        (center.x - intrinsics.center_x)
                            .atan2(intrinsics.focal_length_px)
                            .to_degrees(),
                        false,
                    )
                };
                Some(HiveTarget {
                    tag_id: self.id,
                    label: format!("Tag {}", self.id),
                    distance_cm,
                    bearing_deg,
                    screen_x: center.x,
                    screen_y: center.y,
                    pixel_diagonal,
                    percent_cluster_found: 0,
                    from_ftc_pose,
                    timestamp_nanos: self.capture_time_nanos,
                })
            }
        }
    }
}

pub fn capture_is_fresh(capture_time_nanos: i64, now_nanos: i64) -> bool {
    let age_nanos = now_nanos.wrapping_sub(capture_time_nanos);
    capture_time_nanos > 0 && age_nanos >= 0 && age_nanos <= MAX_TARGET_AGE_NANOS
}

pub fn select_hive_target(
    measurements: &[AprilTagMeasurement],
    team: TeamColor,
    now_nanos: i64,
) -> Option<HiveTarget> {
    let mut best_cluster: Option<HiveTarget> = None;
    let mut best_single: Option<HiveTarget> = None;
    for measurement in measurements {
        if !capture_is_fresh(measurement.capture_time_nanos, now_nanos) {
            continue;
        }
        let Some(target) = measurement.hive_target(team) else {
            continue;
        };
        match measurement.kind {
            AprilTagKind::Cluster => {
                if best_cluster
                    .as_ref()
                    .is_none_or(|best| target.percent_cluster_found > best.percent_cluster_found)
                {
                    best_cluster = Some(target);
                }
            }
            AprilTagKind::Single => {
                if best_single
                    .as_ref()
                    .is_none_or(|best| target.pixel_diagonal > best.pixel_diagonal)
                {
                    best_single = Some(target);
                }
            }
        }
    }
    best_cluster.or(best_single)
}

const POSE_FIELD_NAMES: [&str; 8] = [
    "rangeCm",
    "bearingDeg",
    "yawDeg",
    "pitchDeg",
    "rollDeg",
    "xCm",
    "yCm",
    "zCm",
];

fn optional_float(value: &str, name: &str) -> Result<Option<f64>, String> {
    if value.is_empty() {
        return Ok(None);
    }
    let parsed = value
        .parse::<f64>()
        .map_err(|error| format!("invalid aprilTag {name}: {error}"))?;
    if !parsed.is_finite() {
        return Err(format!("aprilTag {name} must be finite"));
    }
    Ok(Some(parsed))
}

fn parse_corners(value: &str) -> Result<Vec<PixelPoint>, String> {
    if value.is_empty() {
        return Ok(Vec::new());
    }
    value
        .split(';')
        .map(|corner| {
            let (x, y) = corner
                .split_once(',')
                .ok_or_else(|| "aprilTag corner requires x,y".to_owned())?;
            Ok(PixelPoint::new(
                required_float(x, "cornerX")?,
                required_float(y, "cornerY")?,
            ))
        })
        .collect()
}

fn required_float(value: &str, name: &str) -> Result<f64, String> {
    optional_float(value, name)?.ok_or_else(|| format!("aprilTag {name} cannot be empty"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fields(kind: &str) -> Vec<String> {
        let mut fields = vec![String::new(); FIELD_COUNT];
        fields[0] = "up".to_owned();
        fields[1] = if kind == "cluster" { "-1" } else { "30" }.to_owned();
        fields[2] = kind.to_owned();
        fields[3] = "900000000".to_owned();
        fields[7] = "false".to_owned();
        if kind == "cluster" {
            fields[16] = "RED SCORING".to_owned();
            fields[17] = "75".to_owned();
        }
        fields
    }

    fn record(fields: &[String]) -> String {
        fields.join("\u{1f}")
    }

    fn add_pose(fields: &mut [String]) {
        fields[7] = "true".to_owned();
        for (index, value) in [100.0, 12.0, -12.0, 2.0, 3.0, 4.0, 5.0, 6.0]
            .into_iter()
            .enumerate()
        {
            fields[8 + index] = value.to_string();
        }
    }

    #[test]
    fn parses_complete_single_and_cluster_records() {
        let mut single_fields = fields("single");
        single_fields[4] = "400".to_owned();
        single_fields[5] = "200".to_owned();
        single_fields[6] = "10,20;30,20;30,40;10,40".to_owned();
        add_pose(&mut single_fields);
        let single = AprilTagMeasurement::parse(&record(&single_fields)).unwrap();
        assert_eq!(single.camera, CameraId::Up);
        assert_eq!(single.kind, AprilTagKind::Single);
        assert_eq!(single.center, Some(PixelPoint::new(400.0, 200.0)));
        assert_eq!(single.pixel_diagonal(), 800.0_f64.sqrt());
        assert_eq!(single.ftc_pose.unwrap().range_cm, 100.0);

        let mut cluster_fields = fields("cluster");
        add_pose(&mut cluster_fields);
        let cluster = AprilTagMeasurement::parse(&record(&cluster_fields)).unwrap();
        assert_eq!(cluster.kind, AprilTagKind::Cluster);
        assert_eq!(cluster.metadata_short_name.as_deref(), Some("RED SCORING"));
        assert_eq!(cluster.percent_cluster_found, Some(75));
    }

    #[test]
    fn rejects_malformed_and_nonfinite_records() {
        assert!(AprilTagMeasurement::parse("too\u{1f}short").is_err());
        for (index, value) in [
            (0, "side"),
            (2, "unknown"),
            (3, "0"),
            (4, "NaN"),
            (7, "yes"),
        ] {
            let mut invalid = fields("single");
            invalid[index] = value.to_owned();
            assert!(
                AprilTagMeasurement::parse(&record(&invalid)).is_err(),
                "index {index}"
            );
        }
        let mut missing_center = fields("single");
        missing_center[4] = "10".to_owned();
        assert!(AprilTagMeasurement::parse(&record(&missing_center)).is_err());
        let mut incomplete_pose = fields("single");
        incomplete_pose[7] = "true".to_owned();
        assert!(AprilTagMeasurement::parse(&record(&incomplete_pose)).is_err());
        let mut unexpected_pose = fields("single");
        unexpected_pose[8] = "100".to_owned();
        assert!(AprilTagMeasurement::parse(&record(&unexpected_pose)).is_err());
        let mut bad_corners = fields("single");
        bad_corners[6] = "1,2;3,4".to_owned();
        assert!(AprilTagMeasurement::parse(&record(&bad_corners)).is_err());
    }

    #[test]
    fn selects_alliance_cluster_before_larger_single() {
        let mut cluster_fields = fields("cluster");
        add_pose(&mut cluster_fields);
        let cluster = AprilTagMeasurement::parse(&record(&cluster_fields)).unwrap();
        let mut single_fields = fields("single");
        single_fields[4] = "400".to_owned();
        single_fields[5] = "200".to_owned();
        add_pose(&mut single_fields);
        let single = AprilTagMeasurement::parse(&record(&single_fields)).unwrap();
        let selected =
            select_hive_target(&[single, cluster], TeamColor::Red, 1_000_000_000).unwrap();
        assert_eq!(selected.tag_id, -1);
        assert_eq!(selected.label, "RED SCORING");
        assert_eq!(selected.distance_cm, 100.0);
        assert_eq!(selected.bearing_deg, 12.0);
        assert!(selected.from_ftc_pose);
        assert_eq!(selected.percent_cluster_found, 75);
    }

    #[test]
    fn rejects_other_alliance_front_stale_and_future_measurements() {
        let mut other_team = fields("single");
        other_team[1] = "38".to_owned();
        other_team[4] = "400".to_owned();
        other_team[5] = "200".to_owned();
        add_pose(&mut other_team);
        let other_team = AprilTagMeasurement::parse(&record(&other_team)).unwrap();
        assert!(select_hive_target(&[other_team], TeamColor::Red, 1_000_000_000).is_none());

        let mut valid_fields = fields("single");
        valid_fields[4] = "400".to_owned();
        valid_fields[5] = "200".to_owned();
        add_pose(&mut valid_fields);
        let valid = AprilTagMeasurement::parse(&record(&valid_fields)).unwrap();
        let mut front = valid.clone();
        front.camera = CameraId::Front;
        assert!(select_hive_target(&[front], TeamColor::Red, 1_000_000_000).is_none());
        assert!(select_hive_target(&[valid.clone()], TeamColor::Red, 899_999_999).is_none());
        assert!(select_hive_target(&[valid], TeamColor::Red, 1_400_000_001).is_none());
    }

    #[test]
    fn single_pixel_fallback_uses_up_intrinsics_and_largest_diagonal() {
        let mut small_fields = fields("single");
        small_fields[4] = "420".to_owned();
        small_fields[5] = "224".to_owned();
        small_fields[6] = "0,0;10,0;10,10;0,10".to_owned();
        let small = AprilTagMeasurement::parse(&record(&small_fields)).unwrap();
        let mut large = small.clone();
        large.corners = vec![
            PixelPoint::new(0.0, 0.0),
            PixelPoint::new(20.0, 0.0),
            PixelPoint::new(20.0, 20.0),
            PixelPoint::new(0.0, 20.0),
        ];
        let selected = select_hive_target(&[small, large], TeamColor::Red, 1_000_000_000).unwrap();
        let intrinsics = VisionConfig::up_camera().intrinsics;
        let expected_distance =
            intrinsics.focal_length_px * APRILTAG_PHYSICAL_WIDTH_MM / 20.0 / 10.0;
        assert!((selected.distance_cm - expected_distance).abs() < 1e-9);
        assert_eq!(selected.pixel_diagonal, 800.0_f64.sqrt());
        assert!(!selected.from_ftc_pose);
    }
}
