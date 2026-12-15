use crate::batch::Batch;
use crate::blackbox::JsonValue;

const TIMING_WINDOW: usize = 256;
const TIMING_STAGES: [(&str, &str); 7] = [
    ("batch", "timing.batchNanos"),
    ("visionInput", "timing.visionInputNanos"),
    ("native", "timing.nativeNanos"),
    ("apply", "timing.applyNanos"),
    ("visionOutput", "timing.visionOutputNanos"),
    ("telemetry", "timing.telemetryNanos"),
    ("loop", "timing.loopNanos"),
];

pub fn build_label(batch: &Batch) -> String {
    let version = batch.get("build.version").unwrap_or("unknown");
    let commit = batch.get("build.commit").unwrap_or("unknown");
    let short_commit = commit.get(..7).unwrap_or(commit);
    let dirty = if batch.get("build.dirty") == Some("true") {
        "-dirty"
    } else {
        ""
    };
    format!("{version}+{short_commit}{dirty}")
}

pub fn build_json(batch: &Batch) -> JsonValue {
    JsonValue::Object(vec![
        (
            "version".to_owned(),
            JsonValue::from(batch.get("build.version").unwrap_or("unknown")),
        ),
        (
            "commit".to_owned(),
            JsonValue::from(batch.get("build.commit").unwrap_or("unknown")),
        ),
        (
            "branch".to_owned(),
            JsonValue::from(batch.get("build.branch").unwrap_or("unknown")),
        ),
        (
            "dirty".to_owned(),
            JsonValue::from(batch.get("build.dirty") == Some("true")),
        ),
        (
            "buildTime".to_owned(),
            JsonValue::from(batch.get("build.time").unwrap_or("unknown")),
        ),
        (
            "rustCrateVersion".to_owned(),
            JsonValue::from(env!("CARGO_PKG_VERSION")),
        ),
        ("label".to_owned(), JsonValue::from(build_label(batch))),
    ])
}

pub struct LoopTiming {
    total_samples: u64,
    stored_samples: usize,
    next: usize,
    values: [[i64; TIMING_WINDOW]; TIMING_STAGES.len()],
}

impl LoopTiming {
    pub fn new() -> Self {
        Self {
            total_samples: 0,
            stored_samples: 0,
            next: 0,
            values: [[0; TIMING_WINDOW]; TIMING_STAGES.len()],
        }
    }

    pub fn record(&mut self, batch: &Batch) -> Result<(), String> {
        let Some(loop_nanos) = batch.get_i64("timing.loopNanos")? else {
            return Ok(());
        };
        if loop_nanos <= 0 {
            return Ok(());
        }
        for (stage, (_, key)) in TIMING_STAGES.iter().enumerate() {
            self.values[stage][self.next] = batch.get_i64(key)?.unwrap_or(0).max(0);
        }
        self.next = (self.next + 1) % TIMING_WINDOW;
        self.stored_samples = (self.stored_samples + 1).min(TIMING_WINDOW);
        self.total_samples = self.total_samples.saturating_add(1);
        Ok(())
    }

    pub fn snapshot(&self) -> JsonValue {
        let stages = if self.stored_samples == 0 {
            Vec::new()
        } else {
            TIMING_STAGES
                .iter()
                .enumerate()
                .map(|(stage, (name, _))| {
                    (
                        (*name).to_owned(),
                        timing_stats(&self.values[stage][..self.stored_samples], self.next),
                    )
                })
                .collect()
        };
        JsonValue::Object(vec![
            (
                "totalSamples".to_owned(),
                JsonValue::from(self.total_samples),
            ),
            (
                "windowSamples".to_owned(),
                JsonValue::from(self.stored_samples),
            ),
            ("stages".to_owned(), JsonValue::Object(stages)),
        ])
    }
}

fn timing_stats(values: &[i64], next: usize) -> JsonValue {
    if values.is_empty() {
        return JsonValue::Object(vec![]);
    }
    let mut ordered = values.to_vec();
    ordered.sort_unstable();
    let p95_index = (95 * ordered.len() + 99) / 100 - 1;
    let last_index = (next + TIMING_WINDOW - 1) % TIMING_WINDOW;
    let last = if values.len() == TIMING_WINDOW {
        values[last_index]
    } else {
        values[values.len() - 1]
    };
    let mean = values.iter().map(|value| *value as i128).sum::<i128>() as f64 / values.len() as f64;
    JsonValue::Object(vec![
        (
            "lastMs".to_owned(),
            JsonValue::from(last as f64 / 1_000_000.0),
        ),
        ("meanMs".to_owned(), JsonValue::from(mean / 1_000_000.0)),
        (
            "p95Ms".to_owned(),
            JsonValue::from(ordered[p95_index] as f64 / 1_000_000.0),
        ),
        (
            "maxMs".to_owned(),
            JsonValue::from(*ordered.last().expect("nonempty timing window") as f64 / 1_000_000.0),
        ),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::batch::BatchBuilder;
    use crate::blackbox::to_json;

    fn finish(builder: BatchBuilder) -> Batch {
        Batch::parse(&builder.finish()).unwrap()
    }

    #[test]
    fn build_label_exposes_short_commit_and_dirty_state() {
        let mut batch = BatchBuilder::new();
        batch.add("build.version", "0.1.0");
        batch.add("build.commit", "0123456789abcdef");
        batch.add_bool("build.dirty", true);
        assert_eq!(build_label(&finish(batch)), "0.1.0+0123456-dirty");
    }

    #[test]
    fn timing_window_reports_last_mean_p95_and_max() {
        let mut timing = LoopTiming::new();
        for value in 1..=100 {
            let mut batch = BatchBuilder::new();
            batch.add_i64("timing.loopNanos", value * 1_000_000);
            batch.add_i64("timing.nativeNanos", value * 100_000);
            timing.record(&finish(batch)).unwrap();
        }
        let json = to_json(&timing.snapshot()).unwrap();
        assert!(json.contains("\"totalSamples\":100"));
        assert!(json.contains("\"lastMs\":100"));
        assert!(json.contains("\"meanMs\":50.5"));
        assert!(json.contains("\"p95Ms\":95"));
        assert!(json.contains("\"maxMs\":100"));
    }

    #[test]
    fn missing_or_initial_zero_loop_times_are_not_samples() {
        let mut timing = LoopTiming::new();
        timing.record(&finish(BatchBuilder::new())).unwrap();
        let mut batch = BatchBuilder::new();
        batch.add_i64("timing.loopNanos", 0);
        timing.record(&finish(batch)).unwrap();
        assert_eq!(
            to_json(&timing.snapshot()).unwrap(),
            "{\"totalSamples\":0,\"windowSamples\":0,\"stages\":{}}"
        );
    }
}
