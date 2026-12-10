//! Non-blocking SelfPlay flower pull state machine.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlowerPullEvent {
    None,
    StartReverse,
    Complete,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlowerPullStage {
    Idle,
    Reversing,
    Complete,
}

#[derive(Debug, Clone)]
pub struct SelfPlayFlowerPull {
    reverse_duration_nanos: i64,
    target_id: Option<i32>,
    stage: FlowerPullStage,
    reverse_until_nanos: i64,
}

impl SelfPlayFlowerPull {
    pub const fn new(reverse_duration_nanos: i64) -> Self {
        Self {
            reverse_duration_nanos,
            target_id: None,
            stage: FlowerPullStage::Idle,
            reverse_until_nanos: 0,
        }
    }

    pub fn target_id(&self) -> Option<i32> {
        self.target_id
    }

    pub fn stage(&self) -> FlowerPullStage {
        self.stage
    }

    pub fn reversing(&self) -> bool {
        self.stage == FlowerPullStage::Reversing
    }

    pub fn reset(&mut self) {
        self.target_id = None;
        self.stage = FlowerPullStage::Idle;
        self.reverse_until_nanos = 0;
    }

    /// Updates without sleeping. Leaving range does not cancel an active pull;
    /// changing targets or calling [`Self::reset`] does.
    pub fn update(
        &mut self,
        new_target_id: i32,
        in_range: bool,
        now_nanos: i64,
    ) -> FlowerPullEvent {
        if self.target_id != Some(new_target_id) {
            self.reset();
            self.target_id = Some(new_target_id);
        }
        match self.stage {
            FlowerPullStage::Idle => {
                if !in_range {
                    return FlowerPullEvent::None;
                }
                self.stage = FlowerPullStage::Reversing;
                self.reverse_until_nanos = now_nanos.wrapping_add(self.reverse_duration_nanos);
                FlowerPullEvent::StartReverse
            }
            FlowerPullStage::Reversing => {
                if now_nanos < self.reverse_until_nanos {
                    return FlowerPullEvent::None;
                }
                self.stage = FlowerPullStage::Complete;
                FlowerPullEvent::Complete
            }
            FlowerPullStage::Complete => FlowerPullEvent::None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flower_pull_advances_without_blocking_and_completes_once() {
        let mut pull = SelfPlayFlowerPull::new(1_000_000_000);
        assert_eq!(pull.update(4, false, 0), FlowerPullEvent::None);
        assert_eq!(pull.update(4, true, 10), FlowerPullEvent::StartReverse);
        assert!(pull.reversing());
        assert_eq!(pull.update(4, false, 500_000_000), FlowerPullEvent::None);
        assert_eq!(
            pull.update(4, false, 1_000_000_010),
            FlowerPullEvent::Complete
        );
        assert_eq!(pull.update(4, true, 2_000_000_000), FlowerPullEvent::None);
    }

    #[test]
    fn deadman_cancellation_permits_a_fresh_flower_pull() {
        let mut pull = SelfPlayFlowerPull::new(1_000_000_000);
        pull.update(4, true, 0);
        pull.reset();
        assert!(!pull.reversing());
        assert_eq!(pull.update(4, true, 10), FlowerPullEvent::StartReverse);
    }

    #[test]
    fn changing_target_restarts_the_per_flower_latch() {
        let mut pull = SelfPlayFlowerPull::new(100);
        assert_eq!(pull.update(4, true, 0), FlowerPullEvent::StartReverse);
        assert_eq!(pull.update(5, false, 50), FlowerPullEvent::None);
        assert_eq!(pull.target_id(), Some(5));
        assert_eq!(pull.stage(), FlowerPullStage::Idle);
        assert_eq!(pull.update(5, true, 60), FlowerPullEvent::StartReverse);
        assert_eq!(pull.update(5, true, 160), FlowerPullEvent::Complete);
    }
}
