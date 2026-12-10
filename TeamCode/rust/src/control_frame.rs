//! Fixed-rate motor polling and bounded driver-intervention safety helpers.

/// Target motor-controller frame period from the Kotlin controller.
pub const TARGET_FRAME_MS: f64 = 20.0;
pub const TARGET_FRAME_NANOS: i64 = 20_000_000;
pub const DEFAULT_FRAME_DT_SEC: f64 = TARGET_FRAME_MS / 1_000.0;

/// SDK operations needed by [`ControlFrame`].
///
/// A JNI adapter can implement `now_nanos` with `System.nanoTime`, forward
/// `poll_motor_event_loop` to NextFTC, and implement `sleep_millis` with a
/// thread sleep. Tests can supply a deterministic clock.
pub trait ControlFrameIo {
    fn now_nanos(&mut self) -> i64;
    fn poll_motor_event_loop(&mut self);
    fn sleep_millis(&mut self, millis: i64);
}

/// Batches motor polling at the original fixed rate.
#[derive(Debug, Clone)]
pub struct ControlFrame {
    last_poll_nanos: i64,
    /// Seconds since the previous motor poll, measured rather than assumed.
    pub dt_sec: f64,
}

impl ControlFrame {
    pub fn new() -> Self {
        Self {
            last_poll_nanos: 0,
            dt_sec: DEFAULT_FRAME_DT_SEC,
        }
    }

    pub fn last_poll_nanos(&self) -> i64 {
        self.last_poll_nanos
    }

    /// Runs one loop iteration, polling at most once per 20 ms frame.
    pub fn tick<IO: ControlFrameIo + ?Sized>(&mut self, io: &mut IO) -> f64 {
        let now = io.now_nanos();
        if self.last_poll_nanos == 0 {
            self.last_poll_nanos = now;
            self.dt_sec = DEFAULT_FRAME_DT_SEC;
        } else {
            self.dt_sec = now.wrapping_sub(self.last_poll_nanos) as f64 / 1e9;
        }

        if now.wrapping_sub(self.last_poll_nanos) >= TARGET_FRAME_NANOS {
            io.poll_motor_event_loop();
            self.last_poll_nanos = now;
        }
        self.dt_sec
    }

    /// Forces an immediate poll, then starts a fresh frame interval.
    pub fn force_poll<IO: ControlFrameIo + ?Sized>(&mut self, io: &mut IO) {
        io.poll_motor_event_loop();
        self.last_poll_nanos = io.now_nanos();
        self.dt_sec = DEFAULT_FRAME_DT_SEC;
    }

    pub fn reset(&mut self) {
        self.last_poll_nanos = 0;
        self.dt_sec = DEFAULT_FRAME_DT_SEC;
    }

    /// Sleeps for the whole-millisecond portion of the remaining frame, then
    /// performs the same tick as the Kotlin implementation.
    pub fn wait_for_next_frame<IO: ControlFrameIo + ?Sized>(&mut self, io: &mut IO) {
        let target = self.last_poll_nanos.wrapping_add(TARGET_FRAME_NANOS);
        let now = io.now_nanos();
        if now < target {
            io.sleep_millis(target.wrapping_sub(now) / 1_000_000);
        }
        self.tick(io);
    }
}

impl Default for ControlFrame {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Debug, Clone, Default)]
pub struct InterventionLockout {
    driver_was_active: bool,
    pub tripped: bool,
}

impl InterventionLockout {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn update(&mut self, driver_active: bool) {
        if driver_active && !self.driver_was_active {
            self.tripped = false;
        }
        self.driver_was_active = driver_active;
    }

    pub fn trip(&mut self) {
        self.tripped = true;
    }
}

#[derive(Debug, Clone)]
pub struct BoundedIntervention {
    max_duration_nanos: i64,
    started_nanos: Option<i64>,
    exhausted: bool,
}

impl BoundedIntervention {
    pub fn new(max_duration_nanos: i64) -> Self {
        Self {
            max_duration_nanos,
            started_nanos: None,
            exhausted: false,
        }
    }

    pub fn allowed(&mut self, requested: bool, now_nanos: i64) -> bool {
        if !requested {
            self.started_nanos = None;
            self.exhausted = false;
            return false;
        }
        if self.exhausted {
            return false;
        }
        let Some(started) = self.started_nanos else {
            self.started_nanos = Some(now_nanos);
            return true;
        };
        if now_nanos.wrapping_sub(started) >= self.max_duration_nanos {
            self.exhausted = true;
            return false;
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn intervention_expires_and_stays_latched_until_request_clears() {
        let mut intervention = BoundedIntervention::new(1_000);
        assert!(intervention.allowed(true, 0));
        assert!(intervention.allowed(true, 999));
        assert!(!intervention.allowed(true, 1_000));
        assert!(!intervention.allowed(true, 2_000));
        assert!(!intervention.allowed(false, 2_100));
        assert!(intervention.allowed(true, 2_200));
    }

    #[test]
    fn intervention_does_not_restart_while_request_remains_active() {
        let mut intervention = BoundedIntervention::new(100);
        assert!(intervention.allowed(true, 10_000));
        assert!(!intervention.allowed(true, 10_100));
        assert!(!intervention.allowed(true, 50_000));
    }

    #[test]
    fn shared_intervention_lockout_requires_a_fresh_driver_input_edge() {
        let mut lockout = InterventionLockout::new();
        lockout.update(true);
        lockout.trip();
        lockout.update(true);
        assert!(lockout.tripped);
        lockout.update(false);
        assert!(lockout.tripped);
        lockout.update(true);
        assert!(!lockout.tripped);
    }

    #[derive(Default)]
    struct FakeIo {
        now: i64,
        polls: usize,
        sleeps: Vec<i64>,
    }

    impl ControlFrameIo for FakeIo {
        fn now_nanos(&mut self) -> i64 {
            self.now
        }

        fn poll_motor_event_loop(&mut self) {
            self.polls += 1;
        }

        fn sleep_millis(&mut self, millis: i64) {
            self.sleeps.push(millis);
            self.now += millis * 1_000_000;
        }
    }

    #[test]
    fn control_frame_rate_limits_polling_and_reports_measured_poll_delta() {
        let start = 1_000_000_000;
        let mut io = FakeIo {
            now: start,
            ..FakeIo::default()
        };
        let mut frame = ControlFrame::new();
        assert_eq!(frame.tick(&mut io), 0.02);
        assert_eq!(io.polls, 0);

        io.now = start + 10_000_000;
        assert!((frame.tick(&mut io) - 0.01).abs() < 1e-12);
        io.now = start + 19_000_000;
        assert!((frame.tick(&mut io) - 0.019).abs() < 1e-12);
        assert_eq!(io.polls, 0);

        io.now = start + 20_000_000;
        assert!((frame.tick(&mut io) - 0.02).abs() < 1e-12);
        assert_eq!(io.polls, 1);

        io.now += 1_000_000;
        frame.force_poll(&mut io);
        assert_eq!(io.polls, 2);
        assert_eq!(frame.last_poll_nanos(), start + 21_000_000);
        assert_eq!(frame.dt_sec, 0.02);
    }

    #[test]
    fn wait_uses_truncated_milliseconds_and_reset_restores_initial_state() {
        let mut io = FakeIo {
            now: 5_000_000_000,
            ..FakeIo::default()
        };
        let mut frame = ControlFrame::new();
        frame.tick(&mut io);
        io.now += 9_500_000;
        frame.wait_for_next_frame(&mut io);
        assert_eq!(io.sleeps, vec![10]);
        assert_eq!(io.polls, 0);

        frame.reset();
        assert_eq!(frame.last_poll_nanos(), 0);
        assert_eq!(frame.dt_sec, 0.02);
    }
}
