//! Pure state machine for the `Simple 50cm Out-Back` autonomous.
//!
//! The adapter owns NextFTC and the shared `crate::motors::Drivetrain`. This
//! module only decides when a relative position move starts, when its bounded
//! wait expires, and when the drivetrain must be flushed.

use crate::motors::Drivetrain;

/// Driver Station display metadata; keep in sync with the Kotlin @Autonomous.
pub const OPMODE_NAME: &str = "Simple 50cm Out-Back";
pub const OPMODE_GROUP: &str = "Auto";
pub const TRAVEL_CM: f64 = 50.0;
pub const SPEED_SCALE: f64 = 0.5;
pub const MOVE_TIMEOUT_NANOS: i64 = 3_000_000_000;
pub const SETTLE_NANOS: i64 = 400_000_000;
pub const POLL_INTERVAL_MS: i64 = 20;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReentryPhase {
    WaitingForHardware,
    WaitingForStart,
    Forward,
    Settling,
    Backward,
    Complete,
    MissingDriveMotors,
    Stopped,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ReentryDriveCommand {
    /// Leave the current position setpoint untouched while its timed move runs.
    Hold,
    /// Issue a new relative move through the shared drivetrain helper.
    Move { distance_cm: f64, speed: f64 },
    /// Replace any persistent position setpoints with zero velocity.
    Flush,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReentryInput {
    pub now_nanos: i64,
    pub drive_motors_detected: bool,
    pub started: bool,
    pub stop_requested: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ReentryOutput {
    pub drive: ReentryDriveCommand,
    pub poll_motor_event_loop: bool,
    pub sleep_ms: i64,
    pub telemetry: Vec<ReentryTelemetry>,
    pub done: bool,
}

impl ReentryOutput {
    fn idle() -> Self {
        Self {
            drive: ReentryDriveCommand::Hold,
            poll_motor_event_loop: false,
            sleep_ms: 0,
            telemetry: Vec::new(),
            done: false,
        }
    }

    fn polling() -> Self {
        Self {
            poll_motor_event_loop: true,
            sleep_ms: POLL_INTERVAL_MS,
            ..Self::idle()
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReentryTelemetry {
    pub caption: Option<&'static str>,
    pub text: String,
}

impl ReentryTelemetry {
    fn line(text: impl Into<String>) -> Self {
        Self {
            caption: None,
            text: text.into(),
        }
    }
}

/// Operations implemented by the FTC adapter using `crate::motors::Drivetrain`.
/// No motor polarity, encoder conversion, or position-control math is repeated
/// here; those remain in the shared motor module used by TeleOp.
pub trait ReentryHardware {
    fn drive_forward_cm(&mut self, distance_cm: f64, speed: f64);
    fn drive_backward_cm(&mut self, distance_cm: f64, speed: f64);
    fn flush_motors(&mut self);
    fn poll_motor_event_loop(&mut self);
    fn sleep_millis(&mut self, millis: i64);
    fn telemetry(&mut self, lines: &[ReentryTelemetry]);
}

/// FTC lifecycle operations that are independent of the drivetrain model.
pub trait ReentryRuntime {
    fn poll_motor_event_loop(&mut self);
    fn sleep_millis(&mut self, millis: i64);
    fn telemetry(&mut self, lines: &[ReentryTelemetry]);
}

/// Concrete hardware binding. All encoder conversion, polarity, and setpoint
/// behavior is inherited from the same drivetrain used by TeleOp.
pub struct SharedDrivetrainReentry<'a, R: ReentryRuntime + ?Sized> {
    pub drivetrain: &'a mut Drivetrain,
    pub runtime: &'a mut R,
}

impl<'a, R: ReentryRuntime + ?Sized> SharedDrivetrainReentry<'a, R> {
    pub fn new(drivetrain: &'a mut Drivetrain, runtime: &'a mut R) -> Self {
        Self {
            drivetrain,
            runtime,
        }
    }
}

impl<R: ReentryRuntime + ?Sized> ReentryHardware for SharedDrivetrainReentry<'_, R> {
    fn drive_forward_cm(&mut self, distance_cm: f64, speed: f64) {
        self.drivetrain.drive_forward(distance_cm, speed);
    }

    fn drive_backward_cm(&mut self, distance_cm: f64, speed: f64) {
        self.drivetrain.drive_backward(distance_cm, speed);
    }

    fn flush_motors(&mut self) {
        self.drivetrain.flush_motors_default();
    }

    fn poll_motor_event_loop(&mut self) {
        self.runtime.poll_motor_event_loop();
    }

    fn sleep_millis(&mut self, millis: i64) {
        self.runtime.sleep_millis(millis);
    }

    fn telemetry(&mut self, lines: &[ReentryTelemetry]) {
        self.runtime.telemetry(lines);
    }
}

#[derive(Debug, Clone)]
pub struct ReenterStartingAreaAuto {
    phase: ReentryPhase,
    phase_started_nanos: i64,
}

impl ReenterStartingAreaAuto {
    pub fn new() -> Self {
        Self {
            phase: ReentryPhase::WaitingForHardware,
            phase_started_nanos: 0,
        }
    }

    pub fn phase(&self) -> ReentryPhase {
        self.phase
    }

    /// Performs the hardware probe gate and emits the same init telemetry as
    /// the Kotlin opmode. No drivetrain should be constructed in the missing
    /// motor case.
    pub fn initialize(&mut self, input: ReentryInput) -> ReentryOutput {
        if input.stop_requested {
            self.phase = ReentryPhase::Stopped;
            return ReentryOutput {
                done: true,
                ..ReentryOutput::idle()
            };
        }
        if !input.drive_motors_detected {
            self.phase = ReentryPhase::MissingDriveMotors;
            return ReentryOutput {
                sleep_ms: 50,
                telemetry: missing_motor_telemetry(),
                ..ReentryOutput::idle()
            };
        }

        self.phase = if input.started {
            self.phase_started_nanos = input.now_nanos;
            ReentryPhase::Forward
        } else {
            ReentryPhase::WaitingForStart
        };
        let mut output = ReentryOutput {
            telemetry: ready_telemetry(),
            sleep_ms: if input.started { 0 } else { 50 },
            ..ReentryOutput::idle()
        };
        if self.phase == ReentryPhase::Forward {
            output.drive = ReentryDriveCommand::Move {
                distance_cm: TRAVEL_CM,
                speed: SPEED_SCALE,
            };
            output.poll_motor_event_loop = true;
            output.sleep_ms = POLL_INTERVAL_MS;
        }
        output
    }

    /// Advances one nonblocking 20 ms adapter tick.
    pub fn update(&mut self, input: ReentryInput) -> ReentryOutput {
        if input.stop_requested {
            let moving = matches!(
                self.phase,
                ReentryPhase::Forward | ReentryPhase::Settling | ReentryPhase::Backward
            );
            self.phase = ReentryPhase::Stopped;
            return ReentryOutput {
                drive: if moving {
                    ReentryDriveCommand::Flush
                } else {
                    ReentryDriveCommand::Hold
                },
                poll_motor_event_loop: moving,
                done: true,
                ..ReentryOutput::idle()
            };
        }

        match self.phase {
            ReentryPhase::WaitingForHardware => self.initialize(input),
            ReentryPhase::MissingDriveMotors => ReentryOutput {
                sleep_ms: 50,
                telemetry: missing_motor_telemetry(),
                ..ReentryOutput::idle()
            },
            ReentryPhase::WaitingForStart => {
                if !input.started {
                    return ReentryOutput {
                        telemetry: ready_telemetry(),
                        sleep_ms: 50,
                        ..ReentryOutput::idle()
                    };
                }
                self.phase = ReentryPhase::Forward;
                self.phase_started_nanos = input.now_nanos;
                ReentryOutput {
                    drive: ReentryDriveCommand::Move {
                        distance_cm: TRAVEL_CM,
                        speed: SPEED_SCALE,
                    },
                    ..ReentryOutput::polling()
                }
            }
            ReentryPhase::Forward => {
                if elapsed(input.now_nanos, self.phase_started_nanos) < MOVE_TIMEOUT_NANOS {
                    return ReentryOutput::polling();
                }
                self.phase = ReentryPhase::Settling;
                self.phase_started_nanos = input.now_nanos;
                ReentryOutput::polling()
            }
            ReentryPhase::Settling => {
                if elapsed(input.now_nanos, self.phase_started_nanos) < SETTLE_NANOS {
                    return ReentryOutput::polling();
                }
                self.phase = ReentryPhase::Backward;
                self.phase_started_nanos = input.now_nanos;
                ReentryOutput {
                    drive: ReentryDriveCommand::Move {
                        distance_cm: -TRAVEL_CM,
                        speed: SPEED_SCALE,
                    },
                    ..ReentryOutput::polling()
                }
            }
            ReentryPhase::Backward => {
                if elapsed(input.now_nanos, self.phase_started_nanos) < MOVE_TIMEOUT_NANOS {
                    return ReentryOutput::polling();
                }
                self.phase = ReentryPhase::Complete;
                ReentryOutput {
                    drive: ReentryDriveCommand::Flush,
                    poll_motor_event_loop: true,
                    telemetry: vec![ReentryTelemetry::line("Done — back in the starting area.")],
                    done: true,
                    ..ReentryOutput::idle()
                }
            }
            ReentryPhase::Complete => ReentryOutput {
                telemetry: vec![ReentryTelemetry::line("Done — back in the starting area.")],
                done: true,
                ..ReentryOutput::idle()
            },
            ReentryPhase::Stopped => ReentryOutput {
                done: true,
                ..ReentryOutput::idle()
            },
        }
    }

    /// Applies one output frame. In particular, `Hold` does not flush or
    /// reissue a position target: NextFTC retains the original absolute target.
    pub fn apply<H: ReentryHardware + ?Sized>(output: &ReentryOutput, hardware: &mut H) {
        match output.drive {
            ReentryDriveCommand::Hold => {}
            ReentryDriveCommand::Move { distance_cm, speed } => {
                if distance_cm >= 0.0 {
                    hardware.drive_forward_cm(distance_cm, speed);
                } else {
                    hardware.drive_backward_cm(-distance_cm, speed);
                }
            }
            ReentryDriveCommand::Flush => hardware.flush_motors(),
        }
        if output.poll_motor_event_loop {
            hardware.poll_motor_event_loop();
        }
        if !output.telemetry.is_empty() {
            hardware.telemetry(&output.telemetry);
        }
        if output.sleep_ms > 0 && !output.done {
            hardware.sleep_millis(output.sleep_ms);
        }
    }

    /// Runs the complete lifecycle against an adapter. The adapter's drive
    /// implementation must delegate to `crate::motors::Drivetrain`, preserving
    /// DriveConfig polarity and DrivetrainSpec encoder scaling.
    pub fn run<H: ReentryHardware + ?Sized>(
        &mut self,
        hardware: &mut H,
        mut input: impl FnMut() -> ReentryInput,
    ) {
        let mut first = true;
        loop {
            let frame = input();
            let output = if first {
                first = false;
                self.initialize(frame)
            } else {
                self.update(frame)
            };
            let done = output.done;
            Self::apply(&output, hardware);
            if done {
                break;
            }
        }
    }
}

impl Default for ReenterStartingAreaAuto {
    fn default() -> Self {
        Self::new()
    }
}

fn elapsed(now_nanos: i64, started_nanos: i64) -> i64 {
    now_nanos.wrapping_sub(started_nanos).max(0)
}

fn ready_telemetry() -> Vec<ReentryTelemetry> {
    vec![
        ReentryTelemetry::line("Simple 50cm Out-Back Auto"),
        ReentryTelemetry::line("Uses the shared Drivetrain helper (same polarity as teleop)."),
    ]
}

fn missing_motor_telemetry() -> Vec<ReentryTelemetry> {
    vec![
        ReentryTelemetry::line("!! DRIVE MOTORS NOT DETECTED !!"),
        ReentryTelemetry::line("Check the Driver Station configuration."),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn input(now_nanos: i64) -> ReentryInput {
        ReentryInput {
            now_nanos,
            drive_motors_detected: true,
            started: false,
            stop_requested: false,
        }
    }

    fn started_input(now_nanos: i64) -> ReentryInput {
        ReentryInput {
            started: true,
            ..input(now_nanos)
        }
    }

    #[test]
    fn waits_for_start_then_runs_out_settle_back() {
        let mut auto = ReenterStartingAreaAuto::new();
        let init = auto.initialize(input(10));
        assert_eq!(auto.phase(), ReentryPhase::WaitingForStart);
        assert_eq!(init.drive, ReentryDriveCommand::Hold);

        let forward = auto.update(started_input(20));
        assert_eq!(
            forward.drive,
            ReentryDriveCommand::Move {
                distance_cm: 50.0,
                speed: 0.5,
            }
        );
        assert_eq!(auto.phase(), ReentryPhase::Forward);
        assert_eq!(
            auto.update(input(MOVE_TIMEOUT_NANOS + 20)).drive,
            ReentryDriveCommand::Hold
        );
        assert_eq!(auto.phase(), ReentryPhase::Settling);

        let back = auto.update(input(MOVE_TIMEOUT_NANOS + SETTLE_NANOS + 20));
        assert_eq!(
            back.drive,
            ReentryDriveCommand::Move {
                distance_cm: -50.0,
                speed: 0.5,
            }
        );
        let done = auto.update(input(2 * MOVE_TIMEOUT_NANOS + SETTLE_NANOS + 20));
        assert_eq!(done.drive, ReentryDriveCommand::Flush);
        assert!(done.done);
        assert_eq!(auto.phase(), ReentryPhase::Complete);
    }

    #[derive(Default)]
    struct RecordingHardware {
        moves: Vec<(f64, f64)>,
        flushes: i32,
        polls: i32,
        sleeps: i32,
        telemetry_frames: i32,
    }

    impl ReentryHardware for RecordingHardware {
        fn drive_forward_cm(&mut self, distance_cm: f64, speed: f64) {
            self.moves.push((distance_cm, speed));
        }

        fn drive_backward_cm(&mut self, distance_cm: f64, speed: f64) {
            self.moves.push((-distance_cm, speed));
        }

        fn flush_motors(&mut self) {
            self.flushes += 1;
        }

        fn poll_motor_event_loop(&mut self) {
            self.polls += 1;
        }

        fn sleep_millis(&mut self, _millis: i64) {
            self.sleeps += 1;
        }

        fn telemetry(&mut self, _lines: &[ReentryTelemetry]) {
            self.telemetry_frames += 1;
        }
    }

    #[test]
    fn runner_applies_two_moves_and_a_final_flush() {
        let frames = [
            0,
            MOVE_TIMEOUT_NANOS,
            MOVE_TIMEOUT_NANOS + SETTLE_NANOS,
            2 * MOVE_TIMEOUT_NANOS + SETTLE_NANOS,
        ];
        let mut frame = 0;
        let mut hardware = RecordingHardware::default();
        let mut auto = ReenterStartingAreaAuto::new();
        auto.run(&mut hardware, || {
            let now_nanos = frames[frame.min(frames.len() - 1)];
            frame += 1;
            ReentryInput {
                now_nanos,
                drive_motors_detected: true,
                started: true,
                stop_requested: false,
            }
        });

        assert_eq!(hardware.moves, vec![(50.0, 0.5), (-50.0, 0.5)]);
        assert_eq!(hardware.flushes, 1);
        assert_eq!(hardware.polls, 4);
        assert_eq!(hardware.sleeps, 3);
        assert!(hardware.telemetry_frames >= 2);
        assert_eq!(auto.phase(), ReentryPhase::Complete);
    }

    #[test]
    fn shared_drivetrain_adapter_delegates_motion_and_runtime_operations() {
        use crate::motors::{MotorCommand, POSITION_KP};

        #[derive(Default)]
        struct Runtime {
            polls: i32,
            sleeps: Vec<i64>,
            telemetry_frames: i32,
        }

        impl ReentryRuntime for Runtime {
            fn poll_motor_event_loop(&mut self) {
                self.polls += 1;
            }

            fn sleep_millis(&mut self, millis: i64) {
                self.sleeps.push(millis);
            }

            fn telemetry(&mut self, _lines: &[ReentryTelemetry]) {
                self.telemetry_frames += 1;
            }
        }

        let mut drivetrain = Drivetrain::new();
        let mut runtime = Runtime::default();
        let output = ReentryOutput {
            drive: ReentryDriveCommand::Move {
                distance_cm: TRAVEL_CM,
                speed: SPEED_SCALE,
            },
            poll_motor_event_loop: true,
            sleep_ms: POLL_INTERVAL_MS,
            telemetry: vec![ReentryTelemetry::line("moving")],
            done: false,
        };
        {
            let mut adapter = SharedDrivetrainReentry::new(&mut drivetrain, &mut runtime);
            ReenterStartingAreaAuto::apply(&output, &mut adapter);
        }
        assert_eq!(
            drivetrain.front_left.command,
            MotorCommand::PositionRad(Drivetrain::cm_to_rad(TRAVEL_CM))
        );
        assert_eq!(
            drivetrain.front_left.position_constants.k_p,
            POSITION_KP * SPEED_SCALE
        );
        assert_eq!(runtime.polls, 1);
        assert_eq!(runtime.sleeps, vec![POLL_INTERVAL_MS]);
        assert_eq!(runtime.telemetry_frames, 1);

        let flush = ReentryOutput {
            drive: ReentryDriveCommand::Flush,
            ..ReentryOutput::idle()
        };
        let mut adapter = SharedDrivetrainReentry::new(&mut drivetrain, &mut runtime);
        ReenterStartingAreaAuto::apply(&flush, &mut adapter);
        assert_eq!(
            drivetrain.front_left.command,
            MotorCommand::VelocityRpm(0.0)
        );
    }

    #[test]
    fn missing_hardware_never_starts_a_move() {
        let mut auto = ReenterStartingAreaAuto::new();
        let output = auto.initialize(ReentryInput {
            drive_motors_detected: false,
            ..input(0)
        });
        assert_eq!(output.drive, ReentryDriveCommand::Hold);
        assert!(!output.done);
        assert_eq!(auto.phase(), ReentryPhase::MissingDriveMotors);
    }

    #[test]
    fn stopping_mid_move_flushes_persistent_position_targets() {
        let mut auto = ReenterStartingAreaAuto::new();
        auto.initialize(input(0));
        auto.update(started_input(1));
        let output = auto.update(ReentryInput {
            stop_requested: true,
            ..input(2)
        });
        assert_eq!(output.drive, ReentryDriveCommand::Flush);
        assert!(output.done);
    }
}
