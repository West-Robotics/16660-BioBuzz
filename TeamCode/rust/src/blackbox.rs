//! Passive JSON-lines match recording and bounded camera-frame capture.
//!
//! The Android storage chooser and OpenCV/JPEG implementation live at the
//! adapter boundary. This module owns timestamps, JSON formatting, queueing,
//! flush/drop policy, frame naming, rate limiting, and session byte budgets.

use std::collections::{HashMap, VecDeque};
use std::fmt::Write as FmtWrite;
use std::fs::{File, create_dir_all};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, OnceLock, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::globals::{
    BLACKBOX_ENABLED, BLACKBOX_FRAME_CAPTURE_FPS, BLACKBOX_MAX_SESSION_MB, BLACKBOX_STATE_LOG_HZ,
};
use crate::rate_gate::RateGate;

const LOG_QUEUE_CAPACITY: usize = 4096;
const STOP_OFFER_TIMEOUT: Duration = Duration::from_secs(2);
const LOG_JOIN_TIMEOUT: Duration = Duration::from_secs(5);
const FRAME_JOIN_TIMEOUT: Duration = Duration::from_secs(2);

/// JSON-friendly values accepted by state and event records.
#[derive(Debug, Clone, PartialEq)]
pub enum JsonValue {
    Null,
    Bool(bool),
    I64(i64),
    U64(u64),
    F64(f64),
    String(String),
    Array(Vec<JsonValue>),
    Object(Vec<(String, JsonValue)>),
}

impl From<&str> for JsonValue {
    fn from(value: &str) -> Self {
        Self::String(value.to_owned())
    }
}

impl From<String> for JsonValue {
    fn from(value: String) -> Self {
        Self::String(value)
    }
}

impl From<bool> for JsonValue {
    fn from(value: bool) -> Self {
        Self::Bool(value)
    }
}

impl From<i32> for JsonValue {
    fn from(value: i32) -> Self {
        Self::I64(value as i64)
    }
}

impl From<i64> for JsonValue {
    fn from(value: i64) -> Self {
        Self::I64(value)
    }
}

impl From<u64> for JsonValue {
    fn from(value: u64) -> Self {
        Self::U64(value)
    }
}

impl From<usize> for JsonValue {
    fn from(value: usize) -> Self {
        Self::U64(value as u64)
    }
}

impl From<f64> for JsonValue {
    fn from(value: f64) -> Self {
        Self::F64(value)
    }
}

impl<T: Into<JsonValue>> From<Option<T>> for JsonValue {
    fn from(value: Option<T>) -> Self {
        value.map(Into::into).unwrap_or(Self::Null)
    }
}

impl<T: Into<JsonValue>> From<Vec<T>> for JsonValue {
    fn from(value: Vec<T>) -> Self {
        Self::Array(value.into_iter().map(Into::into).collect())
    }
}

/// Serializes one value, rejecting NaN and infinities as `JSONObject` does.
pub fn to_json(value: &JsonValue) -> Result<String, JsonError> {
    let mut output = String::new();
    write_value(value, &mut output)?;
    Ok(output)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JsonError;

fn write_value(value: &JsonValue, output: &mut String) -> Result<(), JsonError> {
    match value {
        JsonValue::Null => output.push_str("null"),
        JsonValue::Bool(value) => output.push_str(if *value { "true" } else { "false" }),
        JsonValue::I64(value) => {
            let _ = write!(output, "{value}");
        }
        JsonValue::U64(value) => {
            let _ = write!(output, "{value}");
        }
        JsonValue::F64(value) => {
            if !value.is_finite() {
                return Err(JsonError);
            }
            let mut number = value.to_string();
            // org.json trims insignificant zeroes from floating-point values.
            if number.contains('.') && !number.contains(['e', 'E']) {
                while number.ends_with('0') {
                    number.pop();
                }
                if number.ends_with('.') {
                    number.pop();
                }
            }
            output.push_str(&number);
        }
        JsonValue::String(value) => write_string(value, output),
        JsonValue::Array(values) => {
            output.push('[');
            for (index, value) in values.iter().enumerate() {
                if index != 0 {
                    output.push(',');
                }
                write_value(value, output)?;
            }
            output.push(']');
        }
        JsonValue::Object(fields) => {
            output.push('{');
            for (index, (key, value)) in fields.iter().enumerate() {
                if index != 0 {
                    output.push(',');
                }
                write_string(key, output);
                output.push(':');
                write_value(value, output)?;
            }
            output.push('}');
        }
    }
    Ok(())
}

fn write_string(value: &str, output: &mut String) {
    output.push('"');
    for character in value.chars() {
        match character {
            '"' => output.push_str("\\\""),
            '\\' => output.push_str("\\\\"),
            '\u{08}' => output.push_str("\\b"),
            '\u{0c}' => output.push_str("\\f"),
            '\n' => output.push_str("\\n"),
            '\r' => output.push_str("\\r"),
            '\t' => output.push_str("\\t"),
            c if c <= '\u{1f}' => {
                let _ = write!(output, "\\u{:04x}", c as u32);
            }
            c => output.push(c),
        }
    }
    output.push('"');
}

#[derive(Debug)]
struct LogLine {
    text: String,
    flush: bool,
    stop: bool,
}

#[derive(Debug)]
struct QueueState<T> {
    items: VecDeque<T>,
    interrupted: bool,
}

/// ArrayBlockingQueue-like operations, including a timed stop-marker offer.
#[derive(Debug)]
struct BoundedQueue<T> {
    capacity: usize,
    state: Mutex<QueueState<T>>,
    not_empty: Condvar,
    not_full: Condvar,
}

impl<T> BoundedQueue<T> {
    fn new(capacity: usize) -> Self {
        Self {
            capacity,
            state: Mutex::new(QueueState {
                items: VecDeque::with_capacity(capacity),
                interrupted: false,
            }),
            not_empty: Condvar::new(),
            not_full: Condvar::new(),
        }
    }

    fn offer(&self, value: T) -> Result<(), T> {
        let mut state = lock(&self.state);
        if state.interrupted || state.items.len() >= self.capacity {
            return Err(value);
        }
        state.items.push_back(value);
        drop(state);
        self.not_empty.notify_one();
        Ok(())
    }

    fn offer_timeout(&self, value: T, timeout: Duration) -> Result<(), T> {
        let deadline = Instant::now() + timeout;
        let mut state = lock(&self.state);
        let mut value = Some(value);
        loop {
            if state.interrupted {
                return Err(value.take().expect("queue value retained"));
            }
            if state.items.len() < self.capacity {
                state
                    .items
                    .push_back(value.take().expect("queue value retained"));
                drop(state);
                self.not_empty.notify_one();
                return Ok(());
            }
            let now = Instant::now();
            if now >= deadline {
                return Err(value.take().expect("queue value retained"));
            }
            let (next, _) = self
                .not_full
                .wait_timeout(state, deadline - now)
                .unwrap_or_else(PoisonError::into_inner);
            state = next;
        }
    }

    fn take(&self) -> Option<T> {
        let mut state = lock(&self.state);
        loop {
            if state.interrupted {
                return None;
            }
            if let Some(value) = state.items.pop_front() {
                drop(state);
                self.not_full.notify_one();
                return Some(value);
            }
            state = self
                .not_empty
                .wait(state)
                .unwrap_or_else(PoisonError::into_inner);
        }
    }

    fn interrupt(&self) {
        let mut state = lock(&self.state);
        state.interrupted = true;
        drop(state);
        self.not_empty.notify_all();
        self.not_full.notify_all();
    }
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

#[derive(Debug)]
struct Worker {
    done: Arc<(Mutex<bool>, Condvar)>,
    handle: Option<JoinHandle<()>>,
}

impl Worker {
    fn spawn(name: String, task: impl FnOnce() + Send + 'static) -> std::io::Result<Self> {
        let done = Arc::new((Mutex::new(false), Condvar::new()));
        let thread_done = Arc::clone(&done);
        let handle = thread::Builder::new().name(name).spawn(move || {
            // Always publish completion, including an adapter panic.
            let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(task));
            let (finished, changed) = &*thread_done;
            *lock(finished) = true;
            changed.notify_all();
        })?;
        Ok(Self {
            done,
            handle: Some(handle),
        })
    }

    fn wait_timeout(&mut self, timeout: Duration) -> bool {
        let (finished, changed) = &*self.done;
        let done = lock(finished);
        let (done, _) = changed
            .wait_timeout_while(done, timeout, |done| !*done)
            .unwrap_or_else(PoisonError::into_inner);
        let finished = *done;
        drop(done);
        if finished {
            if let Some(handle) = self.handle.take() {
                let _ = handle.join();
            }
        }
        finished
    }
}

#[derive(Debug)]
struct LogSession {
    queue: BoundedQueue<LogLine>,
    accepting: AtomicBool,
}

impl LogSession {
    fn new() -> Self {
        Self {
            queue: BoundedQueue::new(LOG_QUEUE_CAPACITY),
            accepting: AtomicBool::new(true),
        }
    }
}

#[derive(Default)]
struct BlackBoxInner {
    session_dir: Option<PathBuf>,
    frame_dirs: HashMap<String, PathBuf>,
    log_session: Option<Arc<LogSession>>,
    log_thread: Option<Worker>,
}

/// Thread-safe recorder. Use [`global`] for the Kotlin-style shared recorder,
/// or construct an independent instance for desktop tools and tests.
#[derive(Default)]
pub struct BlackBox {
    active: AtomicBool,
    frame_bytes_saved: AtomicI64,
    dropped_lines: Arc<AtomicU64>,
    lifecycle: Mutex<()>,
    inner: Mutex<BlackBoxInner>,
}

static GLOBAL_BLACK_BOX: OnceLock<Arc<BlackBox>> = OnceLock::new();

pub fn global_arc() -> &'static Arc<BlackBox> {
    GLOBAL_BLACK_BOX.get_or_init(|| Arc::new(BlackBox::new()))
}

pub fn global() -> &'static BlackBox {
    global_arc().as_ref()
}

impl BlackBox {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn active(&self) -> bool {
        self.active.load(Ordering::Acquire)
    }

    pub fn frame_bytes_saved(&self) -> i64 {
        self.frame_bytes_saved.load(Ordering::Acquire)
    }

    /// Starts `<base_dir>/blackbox/<label>_<wallMillis>/state.jsonl`.
    /// The FTC adapter supplies external app storage, or internal app storage
    /// when external storage is unavailable, as `base_dir`.
    pub fn start(&self, base_dir: impl AsRef<Path>, label: &str) -> bool {
        if !BLACKBOX_ENABLED {
            return false;
        }
        let _lifecycle = lock(&self.lifecycle);
        self.stop_inner();
        let root = base_dir.as_ref().join("blackbox");
        let directory = root.join(format!("{label}_{}", wall_time_millis()));
        let started = (|| -> std::io::Result<(Arc<LogSession>, Worker)> {
            create_dir_all(&root)?;
            create_dir_all(&directory)?;
            let writer = BufWriter::new(File::create(directory.join("state.jsonl"))?);
            let session = Arc::new(LogSession::new());
            let writer_session = Arc::clone(&session);
            let dropped = Arc::clone(&self.dropped_lines);
            let worker = Worker::spawn("BlackBox-state-writer".to_owned(), move || {
                write_log_loop(writer, &writer_session, &dropped);
            })?;
            Ok((session, worker))
        })();
        match started {
            Ok((session, worker)) => {
                {
                    let mut inner = lock(&self.inner);
                    inner.session_dir = Some(directory);
                    inner.log_session = Some(session);
                    inner.log_thread = Some(worker);
                    inner.frame_dirs.clear();
                }
                self.frame_bytes_saved.store(0, Ordering::Release);
                self.active.store(true, Ordering::Release);
                self.event(
                    "session_start",
                    &[
                        ("label", JsonValue::from(label)),
                        ("version", JsonValue::I64(1)),
                    ],
                );
                true
            }
            Err(_) => {
                self.active.store(false, Ordering::Release);
                let mut inner = lock(&self.inner);
                inner.log_session = None;
                inner.log_thread = None;
                false
            }
        }
    }

    pub fn log(&self, fields: &[(&str, JsonValue)]) {
        self.enqueue(
            false,
            fields
                .iter()
                .map(|(key, value)| ((*key).to_owned(), value.clone()))
                .collect(),
        );
    }

    pub fn event(&self, event_type: &str, fields: &[(&str, JsonValue)]) {
        let mut all_fields = Vec::with_capacity(fields.len() + 1);
        all_fields.push(("event".to_owned(), JsonValue::String(event_type.to_owned())));
        all_fields.extend(
            fields
                .iter()
                .map(|(key, value)| ((*key).to_owned(), value.clone())),
        );
        self.enqueue(true, all_fields);
    }

    fn enqueue(&self, flush: bool, mut fields: Vec<(String, JsonValue)>) {
        let inner = lock(&self.inner);
        let Some(session) = inner.log_session.as_ref() else {
            return;
        };
        if !self.active() || !session.accepting.load(Ordering::Acquire) {
            return;
        }
        let mut record = vec![
            ("t".to_owned(), JsonValue::I64(wall_time_millis())),
            ("tn".to_owned(), JsonValue::I64(monotonic_nanos())),
        ];
        for (key, value) in fields.drain(..) {
            put_field(&mut record, &key, value);
        }
        let serialized = to_json(&JsonValue::Object(record));
        match serialized {
            Ok(text) => {
                let line = LogLine {
                    text: text + "\n",
                    flush,
                    stop: false,
                };
                if session.queue.offer(line).is_err() {
                    self.dropped_lines.fetch_add(1, Ordering::Relaxed);
                }
            }
            Err(_) => {
                self.dropped_lines.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    pub fn frames_dir_for(&self, camera: &str) -> Option<PathBuf> {
        if !self.active() {
            return None;
        }
        let mut inner = lock(&self.inner);
        let directory = inner.session_dir.as_ref()?.join("frames").join(camera);
        let path = inner
            .frame_dirs
            .entry(camera.to_owned())
            .or_insert_with(|| {
                let _ = create_dir_all(&directory);
                directory
            })
            .clone();
        Some(path)
    }

    pub fn frame_budget_available(&self) -> bool {
        self.active()
            && (self.frame_bytes_saved() as f64) < BLACKBOX_MAX_SESSION_MB * 1024.0 * 1024.0
    }

    pub fn note_frame(&self, camera: &str, file: &str, capture_nanos: i64, bytes: i32) {
        let _lifecycle = lock(&self.lifecycle);
        self.frame_bytes_saved
            .fetch_add(bytes as i64, Ordering::AcqRel);
        self.log(&[
            ("frame", JsonValue::from(camera)),
            ("file", JsonValue::from(file)),
            ("captureNanos", JsonValue::I64(capture_nanos)),
        ]);
    }

    pub fn session_dir(&self) -> Option<PathBuf> {
        lock(&self.inner).session_dir.clone()
    }

    pub fn stop(&self) {
        let _lifecycle = lock(&self.lifecycle);
        self.stop_inner();
    }

    fn stop_inner(&self) {
        let mut inner = lock(&self.inner);
        if !self.active() && inner.log_session.is_none() {
            inner.session_dir = None;
            inner.frame_dirs.clear();
            return;
        }
        self.active.store(false, Ordering::Release);
        if let Some(session) = inner.log_session.clone() {
            session.accepting.store(false, Ordering::Release);
            let stop_queued = session
                .queue
                .offer_timeout(
                    LogLine {
                        text: String::new(),
                        flush: false,
                        stop: true,
                    },
                    STOP_OFFER_TIMEOUT,
                )
                .is_ok();
            if stop_queued {
                if let Some(worker) = inner.log_thread.as_mut() {
                    let finished = worker.wait_timeout(LOG_JOIN_TIMEOUT);
                    if !finished {
                        session.queue.interrupt();
                    }
                }
            } else {
                session.queue.interrupt();
            }
        }
        inner.log_thread = None;
        inner.log_session = None;
        let dropped = self.dropped_lines.swap(0, Ordering::AcqRel);
        if dropped > 0 {
            if let Some(directory) = inner.session_dir.as_ref() {
                let _ = std::fs::write(directory.join("DROPPED_LINES.txt"), format!("{dropped}\n"));
            }
        }
        inner.session_dir = None;
        inner.frame_dirs.clear();
    }
}

impl Drop for BlackBox {
    fn drop(&mut self) {
        self.stop();
    }
}

fn put_field(fields: &mut Vec<(String, JsonValue)>, key: &str, value: JsonValue) {
    // JSONObject.put(name, null) removes the mapping rather than writing null.
    // Null remains available inside explicitly constructed arrays/objects.
    if value == JsonValue::Null {
        fields.retain(|(name, _)| name != key);
    } else if let Some((_, old_value)) = fields.iter_mut().find(|(name, _)| name == key) {
        *old_value = value;
    } else {
        fields.push((key.to_owned(), value));
    }
}

fn wall_time_millis() -> i64 {
    match SystemTime::now().duration_since(UNIX_EPOCH) {
        Ok(duration) => i64::try_from(duration.as_millis()).unwrap_or(i64::MAX),
        Err(error) => -i64::try_from(error.duration().as_millis()).unwrap_or(i64::MAX),
    }
}

/// Process-wide monotonic clock used by log records. Frame adapters should
/// normalize `captureTimeNanos` to this domain (or use this function directly).
pub fn monotonic_nanos() -> i64 {
    static START: OnceLock<Instant> = OnceLock::new();
    let nanos = START.get_or_init(Instant::now).elapsed().as_nanos();
    i64::try_from(nanos).unwrap_or(i64::MAX)
}

fn write_log_loop(mut writer: BufWriter<File>, session: &LogSession, dropped_lines: &AtomicU64) {
    let mut lines_since_flush = 0_u32;
    while let Some(line) = session.queue.take() {
        if line.stop {
            break;
        }
        let result = (|| -> std::io::Result<()> {
            writer.write_all(line.text.as_bytes())?;
            if line.flush {
                writer.flush()?;
                lines_since_flush = 0;
            } else {
                lines_since_flush += 1;
                if lines_since_flush >= 20 {
                    writer.flush()?;
                    lines_since_flush = 0;
                }
            }
            Ok(())
        })();
        if result.is_err() {
            dropped_lines.fetch_add(1, Ordering::Relaxed);
        }
    }
    let _ = writer.flush();
}

/// Owned RGBA camera image. The adapter copies the exact vision input into
/// this value before calling [`FrameGrabProcessor::process_frame`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RgbaFrame {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

impl RgbaFrame {
    pub fn new(width: usize, height: usize, data: Vec<u8>) -> Self {
        Self {
            width,
            height,
            data,
        }
    }
}

/// Platform boundary for RGBA-to-BGR conversion and JPEG encoding. Keeping
/// this callback explicit avoids an OpenCV/Android dependency in the recorder.
pub trait FrameEncoder: Send {
    fn encode_rgba_to_jpeg(&mut self, frame: &RgbaFrame) -> Result<Vec<u8>, String>;
}

#[derive(Debug)]
struct Capture {
    rgba: RgbaFrame,
    directory: PathBuf,
    name: String,
    capture_nanos: i64,
}

#[derive(Default)]
struct FrameQueue {
    pending: Option<Capture>,
    closed: bool,
    frame_count: i32,
}

struct FrameShared {
    queue: Mutex<FrameQueue>,
    changed: Condvar,
    black_box: Arc<BlackBox>,
}

impl FrameShared {
    fn closed(&self) -> bool {
        lock(&self.queue).closed
    }
}

/// One bounded worker per camera. A pending frame causes newer frames to be
/// dropped rather than blocking the vision thread.
pub struct FrameGrabProcessor {
    camera: String,
    rate_gate: RateGate,
    shared: Arc<FrameShared>,
    encoder: Option<Box<dyn FrameEncoder>>,
    worker: Option<Worker>,
    pub enabled: AtomicBool,
}

impl FrameGrabProcessor {
    pub fn new(camera: impl Into<String>, encoder: Box<dyn FrameEncoder>) -> Self {
        Self::with_black_box(camera, Arc::clone(global_arc()), encoder)
    }

    pub fn with_black_box(
        camera: impl Into<String>,
        black_box: Arc<BlackBox>,
        encoder: Box<dyn FrameEncoder>,
    ) -> Self {
        Self {
            camera: camera.into(),
            rate_gate: RateGate::new((1e9 / BLACKBOX_FRAME_CAPTURE_FPS) as i64),
            shared: Arc::new(FrameShared {
                queue: Mutex::new(FrameQueue::default()),
                changed: Condvar::new(),
                black_box,
            }),
            encoder: Some(encoder),
            worker: None,
            enabled: AtomicBool::new(true),
        }
    }

    /// Starts the camera worker once. No file is opened until a frame arrives.
    pub fn init(&mut self) -> std::io::Result<()> {
        if self.worker.is_some() || self.is_closed() {
            return Ok(());
        }
        let shared = Arc::clone(&self.shared);
        let camera = self.camera.clone();
        let mut encoder = self.encoder.take().ok_or_else(|| {
            std::io::Error::new(std::io::ErrorKind::NotFound, "frame encoder already moved")
        })?;
        self.worker = Some(Worker::spawn(
            format!("BlackBox-{}-JPEG", self.camera),
            move || {
                frame_write_loop(shared, &camera, encoder.as_mut());
            },
        )?);
        Ok(())
    }

    /// Returns true only when this frame was copied into the bounded worker.
    /// Capture time, not processing time, drives the rate gate.
    pub fn process_frame(&self, frame: Option<&RgbaFrame>, capture_time_nanos: i64) -> bool {
        let Some(frame) = frame else {
            return false;
        };
        if lock(&self.shared.queue).closed
            || !self.enabled.load(Ordering::Acquire)
            || !self.shared.black_box.active()
            || !self.rate_gate.is_due(capture_time_nanos)
        {
            return false;
        }
        if lock(&self.shared.queue).pending.is_some() {
            return false;
        }
        let Some(directory) = self.shared.black_box.frames_dir_for(&self.camera) else {
            return false;
        };
        if !self.shared.black_box.frame_budget_available() {
            return false;
        }

        let mut queue = lock(&self.shared.queue);
        if queue.closed || queue.pending.is_some() {
            return false;
        }
        queue.frame_count = queue.frame_count.wrapping_add(1);
        let capture = Capture {
            rgba: frame.clone(),
            directory,
            name: format!("frame_{:06}.jpg", queue.frame_count),
            capture_nanos: capture_time_nanos,
        };
        queue.pending = Some(capture);
        drop(queue);
        self.rate_gate.mark_accepted(capture_time_nanos);
        self.shared.changed.notify_all();
        true
    }

    pub fn is_closed(&self) -> bool {
        self.shared.closed()
    }

    pub fn close(&mut self) {
        {
            let mut queue = lock(&self.shared.queue);
            queue.closed = true;
            queue.pending = None;
            self.shared.changed.notify_all();
        }
        if let Some(worker) = self.worker.as_mut() {
            if worker.wait_timeout(FRAME_JOIN_TIMEOUT) {
                self.worker = None;
            }
        }
    }
}

impl Drop for FrameGrabProcessor {
    fn drop(&mut self) {
        self.close();
    }
}

fn frame_write_loop(shared: Arc<FrameShared>, camera: &str, encoder: &mut dyn FrameEncoder) {
    loop {
        let capture = {
            let mut queue = lock(&shared.queue);
            loop {
                if queue.closed {
                    return;
                }
                if let Some(capture) = queue.pending.take() {
                    break capture;
                }
                queue = shared
                    .changed
                    .wait(queue)
                    .unwrap_or_else(PoisonError::into_inner);
            }
        };

        if let Ok(jpeg) = encoder.encode_rgba_to_jpeg(&capture.rgba) {
            let output = capture.directory.join(&capture.name);
            if std::fs::write(&output, &jpeg).is_ok() && !shared.closed() {
                // Kotlin converts File.length() to Int before accounting.
                shared.black_box.note_frame(
                    camera,
                    &capture.name,
                    capture.capture_nanos,
                    jpeg.len() as i32,
                );
            }
        }
    }
}

/// Read-only payload boundary for the world-model logging extension.
pub trait WorldModelLogPayload {
    fn log_payload(&self) -> Vec<(String, JsonValue)>;
}

static WORLD_MODEL_LOG_GATE: RateGate = RateGate::new((1e9 / BLACKBOX_STATE_LOG_HZ) as i64);

pub fn log_world_model_to_black_box(world_model: &impl WorldModelLogPayload) {
    log_world_model_at(global(), world_model, monotonic_nanos());
}

pub fn log_world_model_at(
    black_box: &BlackBox,
    world_model: &impl WorldModelLogPayload,
    now_nanos: i64,
) {
    if !black_box.active() || !WORLD_MODEL_LOG_GATE.try_acquire(now_nanos) {
        return;
    }
    let mut fields = vec![("record".to_owned(), JsonValue::from("wm"))];
    fields.extend(world_model.log_payload());
    let borrowed: Vec<(&str, JsonValue)> = fields
        .iter()
        .map(|(key, value)| (key.as_str(), value.clone()))
        .collect();
    black_box.log(&borrowed);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU64;

    static NEXT_TEMP_DIRECTORY: AtomicU64 = AtomicU64::new(0);

    struct TestDirectory(PathBuf);

    impl TestDirectory {
        fn new() -> Self {
            let path = std::env::temp_dir().join(format!(
                "biobuzz-blackbox-{}-{}",
                std::process::id(),
                NEXT_TEMP_DIRECTORY.fetch_add(1, Ordering::Relaxed)
            ));
            create_dir_all(&path).expect("create test directory");
            Self(path)
        }
    }

    impl Drop for TestDirectory {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn json_supports_nested_values_escaping_and_nonfinite_rejection() {
        let value = JsonValue::Object(vec![
            ("text".to_owned(), JsonValue::from("a\n\"b\\")),
            ("integer".to_owned(), JsonValue::I64(-4)),
            ("double".to_owned(), JsonValue::F64(1.0)),
            ("nothing".to_owned(), JsonValue::Null),
            (
                "nested".to_owned(),
                JsonValue::Array(vec![JsonValue::Bool(true), JsonValue::F64(2.5)]),
            ),
        ]);
        assert_eq!(
            to_json(&value).expect("JSON"),
            "{\"text\":\"a\\n\\\"b\\\\\",\"integer\":-4,\"double\":1,\"nothing\":null,\"nested\":[true,2.5]}"
        );
        assert_eq!(to_json(&JsonValue::F64(f64::NAN)), Err(JsonError));
        assert_eq!(to_json(&JsonValue::F64(f64::INFINITY)), Err(JsonError));
    }

    #[test]
    fn bounded_queue_drops_instead_of_blocking_and_preserves_fifo() {
        let queue = BoundedQueue::new(1);
        assert!(queue.offer(1).is_ok());
        assert_eq!(queue.offer(2), Err(2));
        assert_eq!(queue.take(), Some(1));
        assert!(queue.offer(2).is_ok());
        queue.interrupt();
        assert_eq!(queue.take(), None);
        assert_eq!(queue.offer(3), Err(3));
    }

    #[test]
    fn recorder_flushes_ordered_jsonl_and_frame_records_on_stop() {
        let directory = TestDirectory::new();
        let black_box = BlackBox::new();
        assert!(black_box.start(&directory.0, "test"));
        assert!(black_box.active());
        let session = black_box.session_dir().expect("session directory");
        black_box.log(&[
            ("record", JsonValue::from("state")),
            ("count", JsonValue::I64(3)),
            ("absent", JsonValue::Null),
        ]);
        black_box.note_frame("front", "frame_000001.jpg", 123_456, 12);
        black_box.event("phase", &[("name", JsonValue::from("collect"))]);
        assert_eq!(black_box.frame_bytes_saved(), 12);
        assert!(black_box.frame_budget_available());
        black_box.stop();
        assert!(!black_box.active());
        assert!(black_box.frames_dir_for("front").is_none());
        assert_eq!(black_box.frame_bytes_saved(), 12);

        let text = std::fs::read_to_string(session.join("state.jsonl")).expect("state log");
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 4, "{text}");
        assert!(lines[0].contains("\"event\":\"session_start\""));
        assert!(lines[0].contains("\"label\":\"test\""));
        assert!(lines[1].contains("\"record\":\"state\""));
        assert!(lines[1].contains("\"count\":3"));
        assert!(!lines[1].contains("absent"));
        assert!(lines[2].contains("\"captureNanos\":123456"));
        assert!(lines[3].contains("\"event\":\"phase\""));
        assert!(lines.iter().all(|line| line.contains("\"t\":")));
        assert!(lines.iter().all(|line| line.contains("\"tn\":")));
    }

    #[test]
    fn invalid_values_are_counted_in_dropped_lines_file() {
        let directory = TestDirectory::new();
        let black_box = BlackBox::new();
        assert!(black_box.start(&directory.0, "drops"));
        let session = black_box.session_dir().expect("session directory");
        black_box.log(&[("bad", JsonValue::F64(f64::NAN))]);
        black_box.stop();
        assert_eq!(
            std::fs::read_to_string(session.join("DROPPED_LINES.txt")).expect("drop report"),
            "1\n"
        );
        let text = std::fs::read_to_string(session.join("state.jsonl")).expect("state log");
        assert!(!text.contains("bad"));
    }

    #[derive(Debug)]
    struct CopyEncoder;

    impl FrameEncoder for CopyEncoder {
        fn encode_rgba_to_jpeg(&mut self, frame: &RgbaFrame) -> Result<Vec<u8>, String> {
            Ok(frame.data.clone())
        }
    }

    fn wait_for_frame_bytes(black_box: &BlackBox, expected: i64) {
        let deadline = Instant::now() + Duration::from_secs(2);
        while black_box.frame_bytes_saved() != expected && Instant::now() < deadline {
            thread::yield_now();
        }
        assert_eq!(black_box.frame_bytes_saved(), expected);
    }

    #[test]
    fn frame_worker_writes_jpegs_and_uses_capture_time_rate_gate() {
        let directory = TestDirectory::new();
        let black_box = Arc::new(BlackBox::new());
        assert!(black_box.start(&directory.0, "frames"));
        let session = black_box.session_dir().expect("session directory");
        let mut processor = FrameGrabProcessor::with_black_box(
            "front",
            Arc::clone(&black_box),
            Box::new(CopyEncoder),
        );
        processor.init().expect("start frame worker");
        let frame = RgbaFrame::new(1, 1, vec![1, 2, 3, 4]);
        assert!(!processor.process_frame(None, 0));
        assert!(processor.process_frame(Some(&frame), 1_000));
        wait_for_frame_bytes(&black_box, 4);
        let interval = (1e9 / BLACKBOX_FRAME_CAPTURE_FPS) as i64;
        assert!(!processor.process_frame(Some(&frame), 1_000 + interval - 1));
        assert!(processor.process_frame(Some(&frame), 1_000 + interval));
        wait_for_frame_bytes(&black_box, 8);
        processor.close();
        assert!(processor.is_closed());
        assert!(!processor.process_frame(Some(&frame), 10_000_000_000));

        let frames = session.join("frames").join("front");
        assert_eq!(
            std::fs::read(frames.join("frame_000001.jpg")).expect("first frame"),
            frame.data
        );
        assert_eq!(
            std::fs::read(frames.join("frame_000002.jpg")).expect("second frame"),
            frame.data
        );
        black_box.stop();
        let log = std::fs::read_to_string(session.join("state.jsonl")).expect("state log");
        assert!(log.contains("\"captureNanos\":1000"));
        assert!(log.contains("\"captureNanos\":200001000"));
    }

    struct TestWorldModel;

    impl WorldModelLogPayload for TestWorldModel {
        fn log_payload(&self) -> Vec<(String, JsonValue)> {
            vec![("tracks".to_owned(), JsonValue::I64(7))]
        }
    }

    #[test]
    fn world_model_logging_is_gated_without_losing_payload() {
        let directory = TestDirectory::new();
        let black_box = BlackBox::new();
        assert!(black_box.start(&directory.0, "world"));
        let session = black_box.session_dir().expect("session directory");
        let now = 1_000_000_000_000_i64;
        log_world_model_at(&black_box, &TestWorldModel, now);
        log_world_model_at(&black_box, &TestWorldModel, now + 1);
        log_world_model_at(
            &black_box,
            &TestWorldModel,
            now + (1e9 / BLACKBOX_STATE_LOG_HZ) as i64,
        );
        black_box.stop();
        let log = std::fs::read_to_string(session.join("state.jsonl")).expect("state log");
        assert_eq!(log.matches("\"record\":\"wm\"").count(), 2);
        assert_eq!(log.matches("\"tracks\":7").count(), 2);
    }
}
