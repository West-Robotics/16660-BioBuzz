//! Capture-time rate gate that advances only when work is accepted.

use std::sync::{Mutex, PoisonError};

#[derive(Debug)]
pub struct RateGate {
    interval_nanos: i64,
    last_accepted_nanos: Mutex<Option<i64>>,
}

impl RateGate {
    pub const fn new(interval_nanos: i64) -> Self {
        Self {
            interval_nanos,
            last_accepted_nanos: Mutex::new(None),
        }
    }

    pub fn is_due(&self, now_nanos: i64) -> bool {
        let last = *self
            .last_accepted_nanos
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        is_due_at(last, now_nanos, self.interval_nanos)
    }

    pub fn mark_accepted(&self, now_nanos: i64) {
        *self
            .last_accepted_nanos
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = Some(now_nanos);
    }

    /// Checks and advances under one lock, matching the synchronized Kotlin
    /// operation when several capture threads share a gate.
    pub fn try_acquire(&self, now_nanos: i64) -> bool {
        let mut last = self
            .last_accepted_nanos
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        if !is_due_at(*last, now_nanos, self.interval_nanos) {
            return false;
        }
        *last = Some(now_nanos);
        true
    }
}

fn is_due_at(last: Option<i64>, now_nanos: i64, interval_nanos: i64) -> bool {
    let Some(last) = last else {
        return true;
    };
    now_nanos >= last && now_nanos.wrapping_sub(last) >= interval_nanos
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn first_frame_and_exact_interval_are_accepted() {
        let gate = RateGate::new(100);
        assert!(gate.is_due(1_000));
        gate.mark_accepted(1_000);
        assert!(!gate.is_due(1_099));
        assert!(gate.is_due(1_100));
    }

    #[test]
    fn rejected_work_does_not_advance_the_gate() {
        let gate = RateGate::new(100);
        gate.mark_accepted(1_000);
        assert!(!gate.try_acquire(1_050));
        assert!(!gate.is_due(1_099));
        assert!(gate.try_acquire(1_100));
        assert!(!gate.is_due(1_150));
    }

    #[test]
    fn older_capture_timestamps_cannot_move_time_backward() {
        let gate = RateGate::new(100);
        gate.mark_accepted(2_000);
        assert!(!gate.is_due(1_000));
        assert!(gate.is_due(2_100));
    }
}
