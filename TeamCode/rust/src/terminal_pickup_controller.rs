//! Bounded transition from visible pursuit to dead-reckoned intake contact.

pub use crate::globals::{
    CHASE_MAX_SIGMA_CM, DEAD_RECKON_MAX_AGE_SEC, PICKUP_CONFIRM_CM, TERMINAL_HANDOFF_CM,
    TERMINAL_MAX_SIGMA_CM, WM_VISIBLE_FRESH_SEC,
};

pub const TERMINAL_BLIND_TIMEOUT_NANOS: i64 =
    (crate::globals::TERMINAL_BLIND_TIMEOUT_MS * 1e6) as i64;
pub const PICKUP_SETTLE_NANOS: i64 = (crate::globals::PICKUP_SETTLE_MS * 1e6) as i64;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TerminalPickupPhase {
    Approach,
    Blind,
    Confirmed,
    Aborted,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TerminalPickupOutput {
    pub phase: TerminalPickupPhase,
    pub distance_cm: f64,
    pub bearing_deg: f64,
    pub allow_motion: bool,
    pub pickup_confirmed: bool,
    pub reason: String,
}

/// Read-only world-model values consumed by the terminal pickup state machine.
///
/// The world-model or JNI layer can implement this trait directly. The default
/// geometry methods intentionally retain the original bearing and age math.
pub trait TerminalPickupTarget {
    fn id(&self) -> i32;
    fn field_x_cm(&self) -> f64;
    fn field_y_cm(&self) -> f64;
    fn last_seen_nanos(&self) -> i64;
    fn position_sigma_cm(&self) -> f64;
    fn contested(&self) -> bool;
    fn invalidation_reason(&self) -> Option<&str>;

    fn age_sec(&self, now_nanos: i64) -> f64 {
        now_nanos.wrapping_sub(self.last_seen_nanos()) as f64 / 1e9
    }

    fn relative_to_robot(&self, robot_x_cm: f64, robot_y_cm: f64, heading_rad: f64) -> (f64, f64) {
        let dx = self.field_x_cm() - robot_x_cm;
        let dy = self.field_y_cm() - robot_y_cm;
        let bearing = wrap_deg(heading_rad.to_degrees() - dy.atan2(dx).to_degrees());
        (dx.hypot(dy), bearing)
    }
}

/// Small host-side target state useful for tests and adapter boundaries.
#[derive(Debug, Clone, PartialEq)]
pub struct TerminalPickupTargetState {
    pub id: i32,
    pub field_x_cm: f64,
    pub field_y_cm: f64,
    pub last_seen_nanos: i64,
    pub position_sigma_cm: f64,
    pub contested: bool,
    pub invalidation_reason: Option<String>,
}

impl TerminalPickupTarget for TerminalPickupTargetState {
    fn id(&self) -> i32 {
        self.id
    }

    fn field_x_cm(&self) -> f64 {
        self.field_x_cm
    }

    fn field_y_cm(&self) -> f64 {
        self.field_y_cm
    }

    fn last_seen_nanos(&self) -> i64 {
        self.last_seen_nanos
    }

    fn position_sigma_cm(&self) -> f64 {
        self.position_sigma_cm
    }

    fn contested(&self) -> bool {
        self.contested
    }

    fn invalidation_reason(&self) -> Option<&str> {
        self.invalidation_reason.as_deref()
    }
}

fn wrap_deg(angle: f64) -> f64 {
    ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0
}

#[derive(Debug, Clone)]
pub struct TerminalPickupController {
    handoff_distance_cm: f64,
    blind_timeout_nanos: i64,
    maximum_blind_sigma_cm: f64,
    settle_nanos: i64,
    confirmed_target_ids: std::collections::BTreeSet<i32>,
    target_id: Option<i32>,
    phase: TerminalPickupPhase,
    blind_since_nanos: i64,
    contact_since_nanos: i64,
}

impl TerminalPickupController {
    pub fn new() -> Self {
        Self::with_parameters(
            TERMINAL_HANDOFF_CM,
            TERMINAL_BLIND_TIMEOUT_NANOS,
            TERMINAL_MAX_SIGMA_CM,
            PICKUP_SETTLE_NANOS,
        )
    }

    pub fn with_parameters(
        handoff_distance_cm: f64,
        blind_timeout_nanos: i64,
        maximum_blind_sigma_cm: f64,
        settle_nanos: i64,
    ) -> Self {
        Self {
            handoff_distance_cm,
            blind_timeout_nanos,
            maximum_blind_sigma_cm,
            settle_nanos,
            confirmed_target_ids: std::collections::BTreeSet::new(),
            target_id: None,
            phase: TerminalPickupPhase::Approach,
            blind_since_nanos: 0,
            contact_since_nanos: 0,
        }
    }

    /// Starts approaching a new target without forgetting prior confirmations.
    pub fn reset_approach(&mut self) {
        self.target_id = None;
        self.phase = TerminalPickupPhase::Approach;
        self.blind_since_nanos = 0;
        self.contact_since_nanos = 0;
    }

    pub fn update<T: TerminalPickupTarget + ?Sized>(
        &mut self,
        target: &T,
        robot_x_cm: f64,
        robot_y_cm: f64,
        heading_rad: f64,
        current_bump: bool,
        now_nanos: i64,
        confirmation_enabled: bool,
    ) -> TerminalPickupOutput {
        if self.target_id != Some(target.id()) {
            self.reset_approach();
            self.target_id = Some(target.id());
        }
        let (distance_cm, bearing_deg) =
            target.relative_to_robot(robot_x_cm, robot_y_cm, heading_rad);
        if self.confirmed_target_ids.contains(&target.id()) {
            return self.output(distance_cm, bearing_deg, false, false, "already confirmed");
        }

        let fresh = target.age_sec(now_nanos) <= WM_VISIBLE_FRESH_SEC;
        if fresh && self.phase != TerminalPickupPhase::Confirmed {
            self.phase = TerminalPickupPhase::Approach;
            self.blind_since_nanos = 0;
        }
        if self.phase == TerminalPickupPhase::Approach
            && !fresh
            && distance_cm <= self.handoff_distance_cm
        {
            self.phase = TerminalPickupPhase::Blind;
            self.blind_since_nanos = now_nanos;
        }

        let abort_reason = if target.contested() {
            Some(target.invalidation_reason().unwrap_or("ball contested"))
        } else if target.age_sec(now_nanos) > DEAD_RECKON_MAX_AGE_SEC {
            Some("observation expired")
        } else if self.phase == TerminalPickupPhase::Blind
            && target.position_sigma_cm() > self.maximum_blind_sigma_cm
        {
            Some("blind uncertainty too high")
        } else if target.position_sigma_cm() > CHASE_MAX_SIGMA_CM {
            Some("position uncertainty too high")
        } else if self.phase == TerminalPickupPhase::Blind
            && now_nanos.wrapping_sub(self.blind_since_nanos) >= self.blind_timeout_nanos
        {
            Some("blind approach timed out")
        } else {
            None
        };
        if let Some(reason) = abort_reason {
            self.phase = TerminalPickupPhase::Aborted;
            self.contact_since_nanos = 0;
            return self.output(distance_cm, bearing_deg, false, false, reason);
        }

        if confirmation_enabled
            && current_bump
            && (distance_cm <= self.handoff_distance_cm || self.phase == TerminalPickupPhase::Blind)
        {
            return self.confirm(distance_cm, bearing_deg, "intake current bump");
        }

        if confirmation_enabled && distance_cm <= PICKUP_CONFIRM_CM {
            if self.contact_since_nanos == 0 {
                self.contact_since_nanos = now_nanos;
            }
            if now_nanos.wrapping_sub(self.contact_since_nanos) >= self.settle_nanos {
                let reason = if self.phase == TerminalPickupPhase::Blind {
                    "modeled contact dwell"
                } else {
                    "visible contact dwell"
                };
                return self.confirm(distance_cm, bearing_deg, reason);
            }
        } else {
            self.contact_since_nanos = 0;
        }

        let reason = match self.phase {
            TerminalPickupPhase::Blind => "predicted blind approach",
            _ => {
                if fresh {
                    "fresh vision"
                } else {
                    "predicted approach"
                }
            }
        };
        self.output(distance_cm, bearing_deg, true, false, reason)
    }

    pub fn update_with_confirmation<T: TerminalPickupTarget + ?Sized>(
        &mut self,
        target: &T,
        robot_x_cm: f64,
        robot_y_cm: f64,
        heading_rad: f64,
        current_bump: bool,
        now_nanos: i64,
    ) -> TerminalPickupOutput {
        self.update(
            target,
            robot_x_cm,
            robot_y_cm,
            heading_rad,
            current_bump,
            now_nanos,
            true,
        )
    }

    fn confirm(
        &mut self,
        distance_cm: f64,
        bearing_deg: f64,
        reason: &str,
    ) -> TerminalPickupOutput {
        self.phase = TerminalPickupPhase::Confirmed;
        self.confirmed_target_ids.insert(
            self.target_id
                .expect("target id is assigned before pickup confirmation"),
        );
        self.contact_since_nanos = 0;
        self.output(distance_cm, bearing_deg, false, true, reason)
    }

    fn output(
        &self,
        distance_cm: f64,
        bearing_deg: f64,
        allow_motion: bool,
        pickup_confirmed: bool,
        reason: &str,
    ) -> TerminalPickupOutput {
        TerminalPickupOutput {
            phase: self.phase,
            distance_cm,
            bearing_deg,
            allow_motion,
            pickup_confirmed,
            reason: reason.to_owned(),
        }
    }
}

impl Default for TerminalPickupController {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: i64 = 1_000_000_000;

    fn target(
        x_cm: f64,
        last_seen_nanos: i64,
        sigma_cm: f64,
        contested: bool,
        id: i32,
    ) -> TerminalPickupTargetState {
        TerminalPickupTargetState {
            id,
            field_x_cm: x_cm,
            field_y_cm: 0.0,
            last_seen_nanos,
            position_sigma_cm: sigma_cm,
            contested,
            invalidation_reason: None,
        }
    }

    fn default_target() -> TerminalPickupTargetState {
        target(45.0, START, 5.0, false, 7)
    }

    fn update(
        controller: &mut TerminalPickupController,
        target: &TerminalPickupTargetState,
        now: i64,
        bump: bool,
    ) -> TerminalPickupOutput {
        controller.update_with_confirmation(target, 0.0, 0.0, 0.0, bump, now)
    }

    #[test]
    fn close_lost_target_enters_bounded_blind_approach() {
        let mut controller = TerminalPickupController::with_parameters(
            TERMINAL_HANDOFF_CM,
            500_000_000,
            TERMINAL_MAX_SIGMA_CM,
            PICKUP_SETTLE_NANOS,
        );
        let stale = target(45.0, START - 400_000_000, 5.0, false, 7);
        let result = update(&mut controller, &stale, START, false);
        assert_eq!(result.phase, TerminalPickupPhase::Blind);
        assert!(result.allow_motion);
        assert_eq!(result.reason, "predicted blind approach");
    }

    #[test]
    fn blind_approach_times_out_instead_of_chasing_forever() {
        let mut controller = TerminalPickupController::with_parameters(
            TERMINAL_HANDOFF_CM,
            500_000_000,
            TERMINAL_MAX_SIGMA_CM,
            PICKUP_SETTLE_NANOS,
        );
        let stale = target(45.0, START - 400_000_000, 5.0, false, 7);
        update(&mut controller, &stale, START, false);
        let result = update(&mut controller, &stale, START + 500_000_000, false);
        assert_eq!(result.phase, TerminalPickupPhase::Aborted);
        assert!(!result.allow_motion);
    }

    #[test]
    fn fresh_vision_overrides_blind_prediction() {
        let mut controller = TerminalPickupController::new();
        let stale = target(45.0, START - 400_000_000, 5.0, false, 7);
        update(&mut controller, &stale, START, false);
        let fresh = target(80.0, START, 5.0, false, 7);
        let result = update(&mut controller, &fresh, START + 100_000_000, false);
        assert_eq!(result.phase, TerminalPickupPhase::Approach);
        assert!((result.distance_cm - 80.0).abs() < 1e-9);
        assert_eq!(result.reason, "fresh vision");
    }

    #[test]
    fn current_bump_confirms_exactly_once() {
        let mut controller = TerminalPickupController::new();
        let target = default_target();
        let first = update(&mut controller, &target, START, true);
        let second = update(&mut controller, &target, START + 100_000_000, true);
        assert!(first.pickup_confirmed);
        assert_eq!(first.phase, TerminalPickupPhase::Confirmed);
        assert!(!second.pickup_confirmed);
        assert!(!second.allow_motion);
        assert_eq!(second.reason, "already confirmed");
    }

    #[test]
    fn modeled_contact_requires_a_fresh_dwell_interval() {
        let mut controller = TerminalPickupController::with_parameters(
            TERMINAL_HANDOFF_CM,
            TERMINAL_BLIND_TIMEOUT_NANOS,
            TERMINAL_MAX_SIGMA_CM,
            400_000_000,
        );
        let close = target(20.0, START - 400_000_000, 5.0, false, 7);
        assert!(!update(&mut controller, &close, START, false).pickup_confirmed);
        assert!(!update(&mut controller, &close, START + 399_000_000, false).pickup_confirmed);
        assert!(update(&mut controller, &close, START + 400_000_000, false).pickup_confirmed);
    }

    #[test]
    fn uncertain_handoff_is_rejected_before_the_first_blind_command() {
        let mut controller = TerminalPickupController::new();
        let uncertain = target(
            45.0,
            START - 400_000_000,
            TERMINAL_MAX_SIGMA_CM + 1.0,
            false,
            7,
        );
        let result = update(&mut controller, &uncertain, START, false);
        assert_eq!(result.phase, TerminalPickupPhase::Aborted);
        assert!(!result.allow_motion);
        assert_eq!(result.reason, "blind uncertainty too high");
    }

    #[test]
    fn contested_or_uncertain_predictions_stop_motion() {
        let mut controller = TerminalPickupController::new();
        let contested = target(45.0, START, 5.0, true, 7);
        let contested_result = update(&mut controller, &contested, START, false);
        assert_eq!(contested_result.phase, TerminalPickupPhase::Aborted);
        assert!(!contested_result.allow_motion);

        let mut uncertain_controller = TerminalPickupController::new();
        let uncertain = target(45.0, START, 40.0, false, 7);
        let result = update(&mut uncertain_controller, &uncertain, START, false);
        assert_eq!(result.phase, TerminalPickupPhase::Aborted);
        assert!(!result.allow_motion);
        assert_eq!(result.reason, "position uncertainty too high");
    }

    #[test]
    fn disabling_confirmation_clears_contact_dwell() {
        let mut controller = TerminalPickupController::new();
        let close = target(20.0, START, 5.0, false, 7);
        controller.update(&close, 0.0, 0.0, 0.0, false, START, true);
        let disabled = controller.update(&close, 0.0, 0.0, 0.0, true, START + 500_000_000, false);
        assert!(!disabled.pickup_confirmed);
        assert!(disabled.allow_motion);
        let reenabled = controller.update(&close, 0.0, 0.0, 0.0, false, START + 900_000_000, true);
        assert!(!reenabled.pickup_confirmed);
    }
}
