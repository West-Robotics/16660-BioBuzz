//! Low-overhead process/thread CPU deltas from Linux procfs.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::time::Instant;

#[derive(Debug, Clone, PartialEq)]
pub struct ThreadCpuSnapshot {
    pub thread_id: i32,
    pub name: String,
    pub cpu_percent: Option<f64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CpuSnapshot {
    pub has_baseline: bool,
    pub process_cpu_percent: Option<f64>,
    pub threads: Vec<ThreadCpuSnapshot>,
    pub java_heap_mb: f64,
    pub native_heap_mb: Option<f64>,
}

/// Runtime values not supplied by procfs.
///
/// The host implementation reports zero Java heap and no native heap. An
/// Android/JNI implementation should supply the JVM heap calculation and may
/// return `None` for native heap on any SDK failure.
pub trait CpuRuntime {
    fn now_nanos(&self) -> i64;
    fn java_heap_bytes(&self) -> i64;
    fn native_heap_bytes(&self) -> Option<i64>;
}

#[derive(Debug, Clone, Copy, Default)]
pub struct HostCpuRuntime;

impl CpuRuntime for HostCpuRuntime {
    fn now_nanos(&self) -> i64 {
        static START: OnceLock<Instant> = OnceLock::new();
        let nanos = START.get_or_init(Instant::now).elapsed().as_nanos();
        i64::try_from(nanos).unwrap_or(i64::MAX)
    }

    fn java_heap_bytes(&self) -> i64 {
        0
    }

    fn native_heap_bytes(&self) -> Option<i64> {
        None
    }
}

#[derive(Debug, Clone)]
struct Stat {
    thread_id: i32,
    name: String,
    ticks: i64,
}

#[derive(Debug, Clone)]
pub struct ProcfsCpuProfiler<R: CpuRuntime = HostCpuRuntime> {
    proc_root: PathBuf,
    runtime: R,
    previous_time_nanos: i64,
    previous_process_ticks: i64,
    previous_threads: BTreeMap<i32, Stat>,
}

impl<R: CpuRuntime> ProcfsCpuProfiler<R> {
    pub fn new(proc_root: impl Into<PathBuf>, runtime: R) -> Self {
        Self {
            proc_root: proc_root.into(),
            runtime,
            previous_time_nanos: 0,
            previous_process_ticks: 0,
            previous_threads: BTreeMap::new(),
        }
    }

    pub fn sample(&mut self) -> Option<CpuSnapshot> {
        let process = read_stat(&self.proc_root.join("stat"))?;
        let task_dir = self.proc_root.join("task");
        let entries = fs::read_dir(task_dir).ok()?;
        // Kotlin's associateBy preserves encounter order in its values view.
        let mut current_threads: Vec<Stat> = Vec::new();
        for entry in entries {
            let Ok(entry) = entry else {
                continue;
            };
            let Some(stat) = read_stat(&entry.path().join("stat")) else {
                continue;
            };
            if let Some(existing) = current_threads
                .iter_mut()
                .find(|existing| existing.thread_id == stat.thread_id)
            {
                *existing = stat;
            } else {
                current_threads.push(stat);
            }
        }

        let now = self.runtime.now_nanos();
        let elapsed = now.wrapping_sub(self.previous_time_nanos);
        let has_baseline = self.previous_time_nanos != 0 && elapsed > 0;
        let process_percent = if has_baseline {
            Some(cpu_percent(
                process.ticks.wrapping_sub(self.previous_process_ticks),
                elapsed,
            ))
        } else {
            None
        };
        let mut threads: Vec<ThreadCpuSnapshot> = current_threads
            .iter()
            .map(|current| {
                let previous_ticks = self
                    .previous_threads
                    .get(&current.thread_id)
                    .map(|previous| previous.ticks);
                ThreadCpuSnapshot {
                    thread_id: current.thread_id,
                    name: current.name.clone(),
                    cpu_percent: if has_baseline {
                        previous_ticks.map(|previous| {
                            cpu_percent(current.ticks.wrapping_sub(previous), elapsed)
                        })
                    } else {
                        None
                    },
                }
            })
            .collect();
        threads.sort_by(|a, b| {
            compare_f64(b.cpu_percent.unwrap_or(-1.0), a.cpu_percent.unwrap_or(-1.0))
        });

        self.previous_time_nanos = now;
        self.previous_process_ticks = process.ticks;
        self.previous_threads = current_threads
            .into_iter()
            .map(|stat| (stat.thread_id, stat))
            .collect();
        let native_mb = self
            .runtime
            .native_heap_bytes()
            .map(|bytes| bytes as f64 / (1024.0 * 1024.0));
        let java_heap_mb = self.runtime.java_heap_bytes() as f64 / (1024.0 * 1024.0);
        Some(CpuSnapshot {
            has_baseline,
            process_cpu_percent: process_percent,
            threads,
            java_heap_mb,
            native_heap_mb: native_mb,
        })
    }
}

impl ProcfsCpuProfiler<HostCpuRuntime> {
    pub fn host() -> Self {
        Self::new("/proc/self", HostCpuRuntime)
    }
}

impl Default for ProcfsCpuProfiler<HostCpuRuntime> {
    fn default() -> Self {
        Self::host()
    }
}

fn cpu_percent(delta_ticks: i64, elapsed_nanos: i64) -> f64 {
    (delta_ticks.max(0) as f64 * 1e9 * 100.0 / (100.0 * elapsed_nanos as f64)).max(0.0)
}

fn read_stat(file: &Path) -> Option<Stat> {
    let text = fs::read_to_string(file).ok()?.trim().to_owned();
    let open = text.find('(')?;
    let close = text.rfind(')')?;
    if close <= open {
        return None;
    }
    let id = text.split(' ').next()?.parse::<i32>().ok()?;
    let name = text.get(open + 1..close)?.to_owned();
    let fields: Vec<&str> = text
        .get(close + 2..)?
        .split(' ')
        .filter(|field| !field.is_empty())
        .collect();
    let user_ticks = fields.get(11)?.parse::<i64>().ok()?;
    let system_ticks = fields.get(12)?.parse::<i64>().ok()?;
    Some(Stat {
        thread_id: id,
        name,
        ticks: user_ticks.wrapping_add(system_ticks),
    })
}

fn compare_f64(a: f64, b: f64) -> std::cmp::Ordering {
    use std::cmp::Ordering;
    if a < b {
        Ordering::Less
    } else if a > b {
        Ordering::Greater
    } else if a.is_nan() {
        if b.is_nan() {
            Ordering::Equal
        } else {
            Ordering::Greater
        }
    } else if b.is_nan() {
        Ordering::Less
    } else if a == 0.0 && b == 0.0 {
        match (a.is_sign_negative(), b.is_sign_negative()) {
            (true, false) => Ordering::Less,
            (false, true) => Ordering::Greater,
            _ => Ordering::Equal,
        }
    } else {
        Ordering::Equal
    }
}

pub fn format_cpu_percent(percent: Option<f64>) -> String {
    match percent {
        Some(percent) => format!("{}%", format_fixed_half_up(percent, 0)),
        None => "warmup".to_owned(),
    }
}

fn format_fixed_half_up(value: f64, digits: usize) -> String {
    if value.is_nan() {
        return "NaN".to_owned();
    }
    if value == f64::INFINITY {
        return "Infinity".to_owned();
    }
    if value == f64::NEG_INFINITY {
        return "-Infinity".to_owned();
    }
    let factor = 10_f64.powi(digits as i32);
    let scaled = value.abs() * factor;
    let rounded = if scaled.is_finite() {
        (scaled + 0.5).floor() / factor
    } else {
        value.abs()
    };
    let body = format!("{rounded:.digits$}");
    if value.is_sign_negative() {
        format!("-{body}")
    } else {
        body
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::sync::atomic::{AtomicU64, Ordering};

    static NEXT_TEMP: AtomicU64 = AtomicU64::new(0);

    struct TempProc {
        root: PathBuf,
    }

    impl TempProc {
        fn new() -> Self {
            let sequence = NEXT_TEMP.fetch_add(1, Ordering::Relaxed);
            let root = std::env::temp_dir().join(format!(
                "biobuzz-cpu-profiler-{}-{sequence}",
                std::process::id()
            ));
            fs::create_dir_all(&root).expect("create temporary proc root");
            Self { root }
        }

        fn install_process(
            &self,
            ticks: i64,
            main_ticks: i64,
            camera_ticks: i64,
            include_camera: bool,
        ) {
            write_stat(&self.root.join("stat"), 123, "robotcontroller", ticks);
            let task = self.root.join("task");
            fs::create_dir_all(task.join("123")).expect("create main task");
            write_stat(&task.join("123/stat"), 123, "main", main_ticks);
            if include_camera {
                fs::create_dir_all(task.join("456")).expect("create camera task");
                write_stat(&task.join("456/stat"), 456, "Vision Portal", camera_ticks);
            }
        }
    }

    impl Drop for TempProc {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.root);
        }
    }

    fn write_stat(file: &Path, pid: i32, name: &str, ticks: i64) {
        let mut fields = vec!["R".to_owned()];
        fields.extend((0..10).map(|_| "0".to_owned()));
        fields.extend([ticks.to_string(), "0".to_owned(), "0".to_owned()]);
        fs::write(file, format!("{pid} ({name}) {}", fields.join(" ")))
            .expect("write proc stat fixture");
    }

    #[derive(Clone)]
    struct FakeRuntime(Rc<RefCell<FakeRuntimeState>>);

    struct FakeRuntimeState {
        now: i64,
        java_heap: i64,
        native_heap: Option<i64>,
    }

    impl FakeRuntime {
        fn new() -> Self {
            Self(Rc::new(RefCell::new(FakeRuntimeState {
                now: 1_000_000_000,
                java_heap: 0,
                native_heap: None,
            })))
        }

        fn advance_second(&self) {
            self.0.borrow_mut().now += 1_000_000_000;
        }
    }

    impl CpuRuntime for FakeRuntime {
        fn now_nanos(&self) -> i64 {
            self.0.borrow().now
        }

        fn java_heap_bytes(&self) -> i64 {
            self.0.borrow().java_heap
        }

        fn native_heap_bytes(&self) -> Option<i64> {
            self.0.borrow().native_heap
        }
    }

    #[test]
    fn process_and_thread_percentages_come_from_procfs_deltas() {
        let temp = TempProc::new();
        temp.install_process(1_000, 500, 300, true);
        let runtime = FakeRuntime::new();
        let mut profiler = ProcfsCpuProfiler::new(&temp.root, runtime.clone());
        let first = profiler.sample().expect("first sample");
        assert!(!first.has_baseline);
        assert_eq!(first.process_cpu_percent, None);
        assert!(
            first
                .threads
                .iter()
                .all(|thread| thread.cpu_percent == None)
        );

        runtime.advance_second();
        temp.install_process(1_100, 550, 350, true);
        let snapshot = profiler.sample().expect("second sample");
        assert!(snapshot.has_baseline);
        assert!((snapshot.process_cpu_percent.expect("process percent") - 100.0).abs() < 0.001);
        assert!((snapshot.threads[0].cpu_percent.expect("thread percent") - 50.0).abs() < 0.001);
        assert!((snapshot.threads[1].cpu_percent.expect("thread percent") - 50.0).abs() < 0.001);
        assert!(
            snapshot
                .threads
                .iter()
                .any(|thread| thread.name == "Vision Portal")
        );
    }

    #[test]
    fn new_threads_warm_up_before_reporting_a_percentage() {
        let temp = TempProc::new();
        temp.install_process(100, 50, 0, false);
        let runtime = FakeRuntime::new();
        let mut profiler = ProcfsCpuProfiler::new(&temp.root, runtime.clone());
        profiler.sample();

        runtime.advance_second();
        temp.install_process(150, 75, 25, true);
        let second = profiler.sample().expect("second sample");
        assert!((second.process_cpu_percent.expect("process percent") - 50.0).abs() < 0.001);
        let main = second
            .threads
            .iter()
            .find(|thread| thread.name == "main")
            .expect("main thread");
        assert!((main.cpu_percent.expect("main percent") - 25.0).abs() < 0.001);
        let camera = second
            .threads
            .iter()
            .find(|thread| thread.name == "Vision Portal")
            .expect("camera thread");
        assert_eq!(camera.cpu_percent, None);

        runtime.advance_second();
        temp.install_process(200, 100, 75, true);
        let third = profiler.sample().expect("third sample");
        let camera = third
            .threads
            .iter()
            .find(|thread| thread.name == "Vision Portal")
            .expect("camera thread");
        assert!((camera.cpu_percent.expect("camera percent") - 50.0).abs() < 0.001);
    }

    #[test]
    fn missing_or_malformed_procfs_data_fails_without_throwing() {
        let temp = TempProc::new();
        let runtime = FakeRuntime::new();
        let mut profiler = ProcfsCpuProfiler::new(&temp.root, runtime);
        assert!(profiler.sample().is_none());
        fs::write(temp.root.join("stat"), "not a stat file").expect("write malformed stat");
        assert!(profiler.sample().is_none());
    }

    #[test]
    fn heap_sources_and_percent_formatting_retain_telemetry_semantics() {
        let temp = TempProc::new();
        temp.install_process(100, 50, 25, true);
        let runtime = FakeRuntime::new();
        runtime.0.borrow_mut().java_heap = 8 * 1024 * 1024;
        runtime.0.borrow_mut().native_heap = Some(3 * 1024 * 1024);
        let mut profiler = ProcfsCpuProfiler::new(&temp.root, runtime);
        let snapshot = profiler.sample().expect("sample");
        assert_eq!(snapshot.java_heap_mb, 8.0);
        assert_eq!(snapshot.native_heap_mb, Some(3.0));
        assert_eq!(format_cpu_percent(None), "warmup");
        assert_eq!(format_cpu_percent(Some(49.5)), "50%");
        assert_eq!(format_cpu_percent(Some(-0.0)), "-0%");
        assert_eq!(format_cpu_percent(Some(f64::INFINITY)), "Infinity%");
    }
}
