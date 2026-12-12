//! Strict transport types for native TFLite detector measurements.
//!
//! Camera/model execution stays in the platform adapter. These types preserve
//! the original capture timestamp and never synthesize detections when a model
//! or inference result is unavailable.

pub const NEURAL_DETECTION_FIELD_COUNT: usize = 7;
pub const NEURAL_TIMING_FIELD_COUNT: usize = 4;
pub const NEURAL_FRESH_WINDOW_NANOS: i64 = 600_000_000;

#[derive(Debug, Clone, PartialEq)]
pub struct NeuralDetection {
    pub label: String,
    pub confidence: f64,
    pub left_px: f64,
    pub top_px: f64,
    pub width_px: f64,
    pub height_px: f64,
    pub capture_time_nanos: i64,
}

impl NeuralDetection {
    pub fn parse(record: &str) -> Result<Self, String> {
        let fields: Vec<_> = record.split('\u{1f}').collect();
        if fields.len() != NEURAL_DETECTION_FIELD_COUNT {
            return Err(format!(
                "nnDetection requires {NEURAL_DETECTION_FIELD_COUNT} unit-separator fields, got {}",
                fields.len()
            ));
        }
        if fields[0].is_empty() || fields[0].chars().any(char::is_control) {
            return Err("nnDetection label must be nonempty printable text".to_owned());
        }
        let confidence = finite(fields[1], "nnDetection confidence")?;
        if !(0.0..=1.0).contains(&confidence) {
            return Err("nnDetection confidence must be in 0..=1".to_owned());
        }
        let left_px = finite(fields[2], "nnDetection leftPx")?;
        let top_px = finite(fields[3], "nnDetection topPx")?;
        let width_px = finite(fields[4], "nnDetection widthPx")?;
        let height_px = finite(fields[5], "nnDetection heightPx")?;
        if width_px <= 0.0 || height_px <= 0.0 {
            return Err("nnDetection width and height must be positive".to_owned());
        }
        let capture_time_nanos = capture_time(fields[6], "nnDetection")?;
        Ok(Self {
            label: fields[0].to_owned(),
            confidence,
            left_px,
            top_px,
            width_px,
            height_px,
            capture_time_nanos,
        })
    }

    pub fn center_x_px(&self) -> f64 {
        self.left_px + self.width_px / 2.0
    }

    pub fn center_y_px(&self) -> f64 {
        self.top_px + self.height_px / 2.0
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NeuralTiming {
    pub capture_time_nanos: i64,
    pub inference_ms: f64,
    pub input_width: u32,
    pub input_height: u32,
}

impl NeuralTiming {
    pub fn parse(record: &str) -> Result<Self, String> {
        let fields: Vec<_> = record.split('\u{1f}').collect();
        if fields.len() != NEURAL_TIMING_FIELD_COUNT {
            return Err(format!(
                "nnTiming requires {NEURAL_TIMING_FIELD_COUNT} unit-separator fields, got {}",
                fields.len()
            ));
        }
        let capture_time_nanos = capture_time(fields[0], "nnTiming")?;
        let inference_ms = finite(fields[1], "nnTiming inferenceMs")?;
        if inference_ms < 0.0 {
            return Err("nnTiming inferenceMs must be nonnegative".to_owned());
        }
        let input_width = dimension(fields[2], "inputWidth")?;
        let input_height = dimension(fields[3], "inputHeight")?;
        Ok(Self {
            capture_time_nanos,
            inference_ms,
            input_width,
            input_height,
        })
    }
}

/// One successful inference. A timing record with no detections is a genuine
/// empty result; absence of a timing record means no result was transported.
#[derive(Debug, Clone, PartialEq)]
pub struct NeuralSnapshot {
    pub timing: NeuralTiming,
    pub detections: Vec<NeuralDetection>,
}

impl NeuralSnapshot {
    pub fn from_records(
        detection_records: &[&str],
        timing_records: &[&str],
    ) -> Result<Option<Self>, String> {
        if detection_records.is_empty() && timing_records.is_empty() {
            return Ok(None);
        }
        if timing_records.is_empty() {
            return Err("nnDetection records require an nnTiming record".to_owned());
        }
        let mut timings = timing_records
            .iter()
            .map(|record| NeuralTiming::parse(record))
            .collect::<Result<Vec<_>, _>>()?;
        let timing = timings[0];
        if timings.drain(1..).any(|other| other != timing) {
            return Err("conflicting nnTiming records in one input batch".to_owned());
        }
        let detections = detection_records
            .iter()
            .map(|record| NeuralDetection::parse(record))
            .collect::<Result<Vec<_>, _>>()?;
        if detections
            .iter()
            .any(|detection| detection.capture_time_nanos != timing.capture_time_nanos)
        {
            return Err("nnDetection and nnTiming capture timestamps differ".to_owned());
        }
        Ok(Some(Self { timing, detections }))
    }

    pub fn is_fresh(&self, now_nanos: i64) -> bool {
        capture_is_fresh(self.timing.capture_time_nanos, now_nanos)
    }
}

pub fn capture_is_fresh(capture_time_nanos: i64, now_nanos: i64) -> bool {
    let age_nanos = now_nanos.wrapping_sub(capture_time_nanos);
    capture_time_nanos > 0 && age_nanos >= 0 && age_nanos <= NEURAL_FRESH_WINDOW_NANOS
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NeuralIngestStatus {
    NoRecord,
    Accepted,
    Duplicate,
    IgnoredOlder,
}

/// Retains only the newest complete inference across repeated JNI batches.
#[derive(Debug, Default)]
pub struct NeuralMeasurementStream {
    latest: Option<NeuralSnapshot>,
}

impl NeuralMeasurementStream {
    pub fn ingest(
        &mut self,
        snapshot: Option<NeuralSnapshot>,
    ) -> Result<NeuralIngestStatus, String> {
        let Some(snapshot) = snapshot else {
            return Ok(NeuralIngestStatus::NoRecord);
        };
        let Some(current) = self.latest.as_ref() else {
            self.latest = Some(snapshot);
            return Ok(NeuralIngestStatus::Accepted);
        };
        let new_capture = snapshot.timing.capture_time_nanos;
        let old_capture = current.timing.capture_time_nanos;
        if new_capture < old_capture {
            return Ok(NeuralIngestStatus::IgnoredOlder);
        }
        if new_capture == old_capture {
            if current != &snapshot {
                return Err("conflicting neural snapshots for one capture timestamp".to_owned());
            }
            return Ok(NeuralIngestStatus::Duplicate);
        }
        self.latest = Some(snapshot);
        Ok(NeuralIngestStatus::Accepted)
    }

    pub fn latest(&self) -> Option<&NeuralSnapshot> {
        self.latest.as_ref()
    }
}

fn finite(value: &str, name: &str) -> Result<f64, String> {
    let parsed = value
        .parse::<f64>()
        .map_err(|error| format!("invalid {name}: {error}"))?;
    if !parsed.is_finite() {
        return Err(format!("{name} must be finite"));
    }
    Ok(parsed)
}

fn capture_time(value: &str, record: &str) -> Result<i64, String> {
    let parsed = value
        .parse::<i64>()
        .map_err(|error| format!("invalid {record} capture time: {error}"))?;
    if parsed <= 0 {
        return Err(format!("{record} capture time must be positive"));
    }
    Ok(parsed)
}

fn dimension(value: &str, name: &str) -> Result<u32, String> {
    let parsed = value
        .parse::<u32>()
        .map_err(|error| format!("invalid nnTiming {name}: {error}"))?;
    if parsed == 0 {
        return Err(format!("nnTiming {name} must be positive"));
    }
    Ok(parsed)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn detection(capture: i64) -> String {
        format!("Pollen\u{1f}0.75\u{1f}10.5\u{1f}20\u{1f}30\u{1f}40\u{1f}{capture}")
    }

    fn timing(capture: i64) -> String {
        format!("{capture}\u{1f}12.5\u{1f}320\u{1f}320")
    }

    #[test]
    fn parses_real_detection_geometry_and_timing_without_changing_capture() {
        let detection = NeuralDetection::parse(&detection(123_456)).unwrap();
        assert_eq!(detection.label, "Pollen");
        assert_eq!(detection.confidence, 0.75);
        assert_eq!(detection.center_x_px(), 25.5);
        assert_eq!(detection.center_y_px(), 40.0);
        assert_eq!(detection.capture_time_nanos, 123_456);

        let timing = NeuralTiming::parse(&timing(123_456)).unwrap();
        assert_eq!(timing.capture_time_nanos, 123_456);
        assert_eq!(timing.inference_ms, 12.5);
        assert_eq!((timing.input_width, timing.input_height), (320, 320));
    }

    #[test]
    fn rejects_bad_field_counts_nonfinite_values_and_invalid_ranges() {
        for record in [
            "too\u{1f}short",
            "Pollen\u{1f}NaN\u{1f}1\u{1f}2\u{1f}3\u{1f}4\u{1f}5",
            "Pollen\u{1f}1.1\u{1f}1\u{1f}2\u{1f}3\u{1f}4\u{1f}5",
            "Pollen\u{1f}0.5\u{1f}1\u{1f}2\u{1f}0\u{1f}4\u{1f}5",
            "\u{1f}0.5\u{1f}1\u{1f}2\u{1f}3\u{1f}4\u{1f}5",
            "Pollen\u{1f}0.5\u{1f}1\u{1f}2\u{1f}3\u{1f}4\u{1f}0",
        ] {
            assert!(NeuralDetection::parse(record).is_err(), "{record:?}");
        }
        for record in [
            "1\u{1f}2\u{1f}320",
            "0\u{1f}2\u{1f}320\u{1f}320",
            "1\u{1f}inf\u{1f}320\u{1f}320",
            "1\u{1f}-1\u{1f}320\u{1f}320",
            "1\u{1f}2\u{1f}320.0\u{1f}320",
            "1\u{1f}2\u{1f}0\u{1f}320",
        ] {
            assert!(NeuralTiming::parse(record).is_err(), "{record:?}");
        }
    }

    #[test]
    fn complete_empty_result_is_distinct_from_missing_result() {
        assert_eq!(NeuralSnapshot::from_records(&[], &[]).unwrap(), None);
        let empty = NeuralSnapshot::from_records(&[], &[&timing(100)])
            .unwrap()
            .expect("successful zero-detection inference");
        assert!(empty.detections.is_empty());
        assert_eq!(empty.timing.capture_time_nanos, 100);
        assert!(NeuralSnapshot::from_records(&[&detection(100)], &[]).is_err());
    }

    #[test]
    fn rejects_mixed_capture_and_conflicting_duplicate_records() {
        let other = detection(101);
        assert!(NeuralSnapshot::from_records(&[&detection(100), &other], &[&timing(100)]).is_err());
        assert!(NeuralSnapshot::from_records(&[], &[&timing(100), &timing(101)]).is_err());
    }

    #[test]
    fn repeated_snapshots_are_idempotent_and_never_refresh_capture_time() {
        let mut stream = NeuralMeasurementStream::default();
        let snapshot = NeuralSnapshot::from_records(&[&detection(100)], &[&timing(100)])
            .unwrap()
            .unwrap();
        assert_eq!(
            stream.ingest(Some(snapshot.clone())).unwrap(),
            NeuralIngestStatus::Accepted
        );
        assert_eq!(
            stream.ingest(Some(snapshot)).unwrap(),
            NeuralIngestStatus::Duplicate
        );
        assert_eq!(stream.ingest(None).unwrap(), NeuralIngestStatus::NoRecord);
        assert_eq!(stream.latest().unwrap().timing.capture_time_nanos, 100);
        assert!(
            stream
                .latest()
                .unwrap()
                .is_fresh(100 + NEURAL_FRESH_WINDOW_NANOS)
        );
        assert!(
            !stream
                .latest()
                .unwrap()
                .is_fresh(101 + NEURAL_FRESH_WINDOW_NANOS)
        );
        assert!(!stream.latest().unwrap().is_fresh(99));

        let older = NeuralSnapshot::from_records(&[], &[&timing(99)])
            .unwrap()
            .unwrap();
        assert_eq!(
            stream.ingest(Some(older)).unwrap(),
            NeuralIngestStatus::IgnoredOlder
        );
        assert_eq!(stream.latest().unwrap().detections.len(), 1);

        let conflicting = NeuralSnapshot::from_records(&[], &[&timing(100)])
            .unwrap()
            .unwrap();
        assert!(stream.ingest(Some(conflicting)).is_err());
    }

    #[test]
    fn identical_duplicate_timing_is_accepted_but_new_capture_replaces_snapshot() {
        let repeated_timing = timing(100);
        let snapshot = NeuralSnapshot::from_records(&[], &[&repeated_timing, &repeated_timing])
            .unwrap()
            .unwrap();
        let mut stream = NeuralMeasurementStream::default();
        stream.ingest(Some(snapshot)).unwrap();
        let newer = NeuralSnapshot::from_records(&[&detection(200)], &[&timing(200)])
            .unwrap()
            .unwrap();
        assert_eq!(
            stream.ingest(Some(newer)).unwrap(),
            NeuralIngestStatus::Accepted
        );
        assert_eq!(stream.latest().unwrap().timing.capture_time_nanos, 200);
    }
}
