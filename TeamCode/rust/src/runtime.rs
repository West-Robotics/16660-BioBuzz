//! Production composition of the Rust OpModes over the versioned JNI batches.

use std::path::PathBuf;

use crate::autonomy::{AutonomyModelAdapter, Sighting};
use crate::batch::{Batch, BatchBuilder};
use crate::blackbox::{self, JsonValue};
use crate::engine::Engine;
use crate::globals;
use crate::hardware::{HardwareProbeReport, IntakeJamGuard, IntakeJamState, IntakeState, TiltGuard, TiltState};
use crate::hive_scoring::{HiveTarget, ShooterModel};
use crate::motors::{FlyWheel, Loader, LoaderPhase, MotorReadError, PickupCurrentSensor, ShotDetector, ZeroPowerBehavior};
use crate::neural::ShotPredictor;
use crate::opmodes::autonomous::{
    AutoInput, AutoLogValue, AutoOutput, BioBuzzAutonomous, CrateHiveModel, CrateShotModel,
    DriveCommand as AutoDriveCommand, DriveVelocity as AutoDriveVelocity,
    GuidanceCommand, IntakeCommand as AutoIntakeCommand, LoaderCommand as AutoLoaderCommand,
    LoaderFrame as AutoLoaderFrame, LoaderStage, RelativeTarget as AutoRelativeTarget,
    ShotModel as AutoShotModel, TrajectoryCommand,
};
use crate::opmodes::teleop::self_play::{
    BioBuzzSelfPlay, SelfPlayInput, SelfPlayOutput,
};
use crate::opmodes::teleop::{
    BioBuzzTeleOp, FlywheelFrame, Gamepad, IntakeCommand, IntakeCommand as SelfPlayIntakeCommand,
    LoaderCommand, LoaderCommand as SelfPlayLoaderCommand, LoaderFrame, LocalizationFrame, LogValue,
    RelativeTarget, RelativeTarget as SelfPlayRelativeTarget, RobotPose, ShotModel, TeleOpInput,
    TeleOpOutput, Telemetry,
};
use crate::roadrunner::mecanum_drive::{
    Action, ActionFrame, MecanumDrive, MotorPower, SequentialAction,
};
use crate::roadrunner::{
    DeadWheelLocalizerSample, DriveLocalizerSample, ImuSample, LocalizerInput, Pose2d,
    PoseVelocity2d, RawEncoderSample, Vector2d,
};

pub fn create_op_mode(name: &str) -> Result<Box<dyn Engine>, String> {
    if let Some(diagnostic) = crate::diagnostic_runtime::try_create_diagnostic_op_mode(name) {
        return diagnostic;
    }
    let mode = match name {
        "BioBuzz TeleOp" => Mode::TeleOp(BioBuzzTeleOp::new()),
        "BioBuzz SelfPlay TeleOp" => Mode::SelfPlay(BioBuzzSelfPlay::new()),
        "BioBuzz Autonomous" => Mode::Autonomous(BioBuzzAutonomous::new()),
        _ => return Err(format!("unknown Rust OpMode {name:?}")),
    };
    Ok(Box::new(Runtime::new(mode)))
}

enum Mode {
    TeleOp(BioBuzzTeleOp),
    SelfPlay(BioBuzzSelfPlay),
    Autonomous(BioBuzzAutonomous),
}

struct RuntimeShot {
    inner: CrateShotModel,
    battery_volts: f64,
}

impl RuntimeShot {
    fn new(battery_volts: f64) -> Self {
        Self {
            inner: CrateShotModel::new(ShooterModel::new(), ShotPredictor::new()),
            battery_volts,
        }
    }
}

impl ShotModel for RuntimeShot {
    fn adjust_rpm(&mut self, rpm: f64, distance_cm: f64, _source: &str) -> f64 {
        self.inner.predictor.adjust_rpm(
            rpm,
            distance_cm,
            self.battery_volts,
            globals::SHOT_PREDICTOR_MODE,
            globals::SHOT_PREDICTOR_MIN_CONFIDENCE,
            globals::SHOT_PREDICTOR_MAX_ADJUST,
        )
    }
}

impl AutoShotModel for RuntimeShot {
    fn effective_max_range_cm(&mut self) -> f64 {
        self.inner.effective_max_range_cm()
    }

    fn summary(&mut self) -> String {
        self.inner.summary()
    }

    fn rpm_for_distance(&mut self, distance_cm: f64) -> f64 {
        self.inner.rpm_for_distance(distance_cm)
    }

    fn adjust_rpm(&mut self, rpm: f64, distance_cm: f64, battery_volts: f64) -> f64 {
        self.battery_volts = battery_volts;
        self.inner.adjust_rpm(rpm, distance_cm, battery_volts)
    }
}

struct Runtime {
    mode: Mode,
    initialized: bool,
    started: bool,
    world: AutonomyModelAdapter,
    hive: CrateHiveModel,
    shot: RuntimeShot,
    drive: Option<MecanumDrive>,
    flywheel: FlyWheel,
    loader: Loader,
    shot_detector: ShotDetector,
    intake_jam: IntakeJamGuard<IntakeState>,
    pickup: PickupCurrentSensor,
    intake_spinning: bool,
    action: Option<SequentialAction>,
    guidance_started_nanos: Option<i64>,
    flower_pull_deadline_nanos: Option<i64>,
    flower_pull_complete: bool,
    blackbox_dir: PathBuf,
    last_battery_volts: f64,
}

impl Runtime {
    fn new(mode: Mode) -> Self {
        Self {
            mode,
            initialized: false,
            started: false,
            world: AutonomyModelAdapter::new(),
            hive: CrateHiveModel,
            shot: RuntimeShot::new(0.0),
            drive: None,
            flywheel: FlyWheel::new(false, false),
            loader: Loader::new(),
            shot_detector: ShotDetector::new(),
            intake_jam: IntakeJamGuard::new(IntakeState::default()),
            pickup: PickupCurrentSensor::new(),
            intake_spinning: false,
            action: None,
            guidance_started_nanos: None,
            flower_pull_deadline_nanos: None,
            flower_pull_complete: false,
            blackbox_dir: PathBuf::new(),
            last_battery_volts: 12.0,
        }
    }

    fn run(&mut self, batch: &Batch) -> Result<Vec<u8>, String> {
        let now = integer(batch, "now", crate::blackbox::monotonic_nanos())?;
        let supplied_blackbox_dir = text(batch, "blackbox.dir", "");
        if !supplied_blackbox_dir.is_empty() {
            self.blackbox_dir = PathBuf::from(supplied_blackbox_dir);
        }
        let battery = optional_number(batch, "battery.volts")?
            .filter(|volts| *volts > 0.0)
            .unwrap_or(self.last_battery_volts);
        self.last_battery_volts = battery;
        self.shot.battery_volts = battery;
        let hardware = hardware(batch)?;
        self.ingest_sensors(batch, &hardware, now)?;
        let localizer_input = localizer_input(batch, &hardware, now)?;
        let localization = if self.action.is_some() {
            self.current_localization()
        } else if let Some(input) = localizer_input.as_ref() {
            self.update_localization(&hardware, input)?
        } else {
            self.current_localization()
        };
        let pose = localization
            .as_ref()
            .map_or_else(RobotPose::default, |frame| frame.pose);
        let started = boolean(batch, "started", self.started)?;
        let active = boolean(batch, "active", true)?;
        let stop_requested = boolean(batch, "stop", false)? || self.started && !active;
        let loader_phase = self.loader.phase_at(now);
        let flywheel = self.flywheel_frame(&hardware);
        let sightings = sightings(batch)?;
        let hive_target = hive_target(batch)?;
        let gamepad = gamepad(batch)?;
        let tipping = tilt(hardware.imu, batch)?;
        let guidance_done = self.guidance_done(now);

        let output = match &mut self.mode {
            Mode::TeleOp(op) => {
                let input = TeleOpInput {
                    now_nanos: now,
                    gamepad1: gamepad,
                    hardware: hardware.clone(),
                    localization,
                    sightings,
                    nearest_ball: relative_target(batch, "nearestBall")?.map(|target| RelativeTarget {
                        label: target.label,
                        distance_cm: target.distance_cm,
                        bearing_deg: target.bearing_deg,
                    }),
                    hive_target,
                    flywheel,
                    loader: LoaderFrame {
                        available: hardware.loader_servo && self.loader.available(),
                        busy: self.loader.busy_at(now),
                        phase: loader_phase,
                        stroke_count: self.loader.stroke_count(),
                    },
                    shot_state: self.shot_detector.state(),
                    tipping,
                    tilt_deg: tilt_degrees(hardware.imu, batch)?,
                    battery_volts: battery,
                    camera_mode: text(batch, "camera.mode", ""),
                    preview_enabled: boolean(batch, "preview.enabled", false)?,
                    cpu: None,
                    vision_telemetry: Vec::new(),
                    escape_random_sample: number(batch, "random", 0.5)?,
                    op_mode_is_active: active,
                    stop_requested,
                };
                if !self.initialized {
                    self.initialized = true;
                    ModeOutput::TeleOp(op.initialize())
                } else if !self.started {
                    let output = op.init_step(&input);
                    if started && !stop_requested {
                        self.started = true;
                        ModeOutput::TeleOp(combine_teleop(output, op.start(now)))
                    } else {
                        ModeOutput::TeleOp(output)
                    }
                } else {
                    ModeOutput::TeleOp(op.update(&input, &mut self.world, &mut self.shot))
                }
            }
            Mode::SelfPlay(op) => {
                let input = SelfPlayInput {
                    now_nanos: now,
                    gamepad1: gamepad,
                    hardware: hardware.clone(),
                    pose,
                    sightings,
                    hive_target,
                    nearest_flower: relative_target(batch, "nearestFlower")?.map(|target| {
                        SelfPlayRelativeTarget {
                            label: target.label,
                            distance_cm: target.distance_cm,
                            bearing_deg: target.bearing_deg,
                        }
                    }),
                    flywheel,
                    loader: LoaderFrame {
                        available: hardware.loader_servo && self.loader.available(),
                        busy: self.loader.busy_at(now),
                        phase: loader_phase,
                        stroke_count: self.loader.stroke_count(),
                    },
                    shot_state: self.shot_detector.state(),
                    pickup_current_bump: self.pickup.update_reading_at(
                        self.intake_spinning,
                        hardware.intake_motor,
                        number(batch, "intake.current", 0.0)?,
                        now,
                    ),
                    intake_jammed: self.intake_jam.state() == IntakeJamState::Jammed,
                    tipping,
                    tilt_deg: tilt_degrees(hardware.imu, batch)?,
                    battery_volts: battery,
                    op_mode_is_active: active,
                    stop_requested,
                };
                if !self.initialized {
                    self.initialized = true;
                    ModeOutput::SelfPlay(op.initialize(&input))
                } else if !self.started {
                    let output = op.init_step(&input, &self.world);
                    if started && !stop_requested {
                        self.started = true;
                        ModeOutput::SelfPlay(combine_self_play(output, op.start(&input)))
                    } else {
                        ModeOutput::SelfPlay(output)
                    }
                } else {
                    ModeOutput::SelfPlay(op.update(&input, &mut self.world, &mut self.shot))
                }
            }
            Mode::Autonomous(op) => {
                let mut input = AutoInput {
                    now_nanos: now,
                    hardware: hardware.clone(),
                    started,
                    stop_requested,
                    op_mode_is_active: active,
                    dpad_left: gamepad.dpad_left,
                    dpad_right: gamepad.dpad_right,
                    pose: crate::opmodes::autonomous::RobotPose {
                        x_in: pose.x_in,
                        y_in: pose.y_in,
                        heading_rad: pose.heading_rad,
                    },
                    sightings,
                    visible_robots: relative_targets(batch, "robot")?,
                    nearest_flower: relative_target(batch, "nearestFlower")?,
                    hive_target,
                    intake_jammed: self.intake_jam.state() == IntakeJamState::Jammed,
                    pickup_current_bump: self.pickup.update_reading_at(
                        self.intake_spinning,
                        hardware.intake_motor,
                        number(batch, "intake.current", 0.0)?,
                        now,
                    ),
                    flywheel: crate::opmodes::autonomous::FlywheelStatus {
                        frame: crate::opmodes::autonomous::FlywheelFrame {
                            left_present: flywheel.left_present,
                            right_present: flywheel.right_present,
                            stalled: flywheel.stalled,
                            left_rpm: flywheel.left_rpm,
                            right_rpm: flywheel.right_rpm,
                        },
                        stall_side: flywheel.stall_side,
                    },
                    loader: AutoLoaderFrame {
                        busy: self.loader.busy_at(now),
                        phase: match loader_phase {
                            LoaderPhase::Home => LoaderStage::Home,
                            LoaderPhase::Stroking => LoaderStage::Stroking,
                            LoaderPhase::Stroked => LoaderStage::Stroked,
                            LoaderPhase::Retracting => LoaderStage::Retracting,
                        },
                    },
                    shot_verdict: self.shot_detector.state().into(),
                    guidance_done,
                    trajectory_running: self.action.is_some(),
                    flower_pull_complete: self.flower_pull_complete,
                    battery_volts: battery,
                    camera_mode: text(batch, "camera.mode", ""),
                    vision_correction_enabled: self.drive.as_ref().is_some_and(|drive| drive.vision_correction_enabled),
                    roadrunner_untuned: self.drive.is_none(),
                    neural_telemetry: Vec::new(),
                    vision_telemetry: Vec::new(),
                };
                if !self.initialized {
                    self.initialized = true;
                    ModeOutput::Autonomous(op.initialize(&input))
                } else if !self.started {
                    let output = op.init_step(&input, &self.hive, &mut self.shot);
                    if started && !stop_requested {
                        self.started = true;
                        ModeOutput::Autonomous(combine_auto(output, op.start(now, &mut self.world)))
                    } else {
                        ModeOutput::Autonomous(output)
                    }
                } else {
                    input.trajectory_running = self.action.is_some();
                    ModeOutput::Autonomous(op.update(&input, &mut self.world, &self.hive, &mut self.shot))
                }
            }
        };
        self.apply(output, localizer_input.as_ref(), battery, now)
    }

    fn ingest_sensors(
        &mut self,
        batch: &Batch,
        hardware: &HardwareProbeReport,
        now: i64,
    ) -> Result<(), String> {
        if self.flywheel.fly_wheel_left.is_some() != hardware.flywheel_left
            || self.flywheel.fly_wheel_right.is_some() != hardware.flywheel_right
        {
            self.flywheel = FlyWheel::new(hardware.flywheel_left, hardware.flywheel_right);
        }
        if let Some(motor) = self.flywheel.fly_wheel_left.as_mut() {
            motor.encoder_velocity_rpm = Ok(number(batch, "fly.leftRpm", 0.0)?);
            motor.current_amps = optional_number(batch, "fly.leftCurrent")?
                .ok_or_else(|| MotorReadError::new("left current unavailable"));
        }
        if let Some(motor) = self.flywheel.fly_wheel_right.as_mut() {
            motor.encoder_velocity_rpm = Ok(number(batch, "fly.rightRpm", 0.0)?);
            motor.current_amps = optional_number(batch, "fly.rightCurrent")?
                .ok_or_else(|| MotorReadError::new("right current unavailable"));
        }
        self.flywheel.update_at(now);
        self.shot_detector.update_at(&self.flywheel, now);
        self.intake_jam.intake_mut().current_amps = optional_number(batch, "intake.current")?;
        Ok(())
    }

    fn flywheel_frame(&self, hardware: &HardwareProbeReport) -> FlywheelFrame {
        FlywheelFrame {
            left_present: hardware.flywheel_left,
            right_present: hardware.flywheel_right,
            stalled: self.flywheel.stalled(),
            stall_side: self.flywheel.stall_side().to_owned(),
            left_rpm: self.flywheel.fly_wheel_left.as_ref().map_or(0.0, |motor| motor.rpm_or_zero()),
            right_rpm: self.flywheel.fly_wheel_right.as_ref().map_or(0.0, |motor| motor.rpm_or_zero()),
            left_current_amps: self.flywheel.left_current_amps(),
            right_current_amps: self.flywheel.right_current_amps(),
        }
    }

    fn current_localization(&self) -> Option<LocalizationFrame> {
        self.drive.as_ref().map(|drive| LocalizationFrame {
            pose: drive.pose().into(),
            last_commanded_velocity: drive.last_commanded_velocity,
            measured_velocity: drive.last_measured_velocity,
            is_being_pushed: drive.is_being_pushed,
            using_dead_wheels: drive.using_dead_wheels,
        })
    }

    fn update_localization(
        &mut self,
        hardware: &HardwareProbeReport,
        input: &LocalizerInput,
    ) -> Result<Option<LocalizationFrame>, String> {
        if !hardware.drive_motors {
            self.drive = None;
            return Ok(None);
        }
        if self.drive.is_none() {
            self.drive = Some(
                MecanumDrive::new(Pose2d::default(), input, hardware.imu)
                    .map_err(|error| error.to_string())?,
            );
        }
        let drive = self.drive.as_mut().unwrap();
        drive
            .update_pose_estimate(input)
            .map_err(|error| error.to_string())?;
        Ok(Some(LocalizationFrame {
            pose: drive.pose().into(),
            last_commanded_velocity: drive.last_commanded_velocity,
            measured_velocity: drive.last_measured_velocity,
            is_being_pushed: drive.is_being_pushed,
            using_dead_wheels: drive.using_dead_wheels,
        }))
    }

    fn guidance_done(&self, now: i64) -> bool {
        self.guidance_started_nanos.is_some_and(|started| {
            now.wrapping_sub(started) >= (crate::vision::config::VisionTuning::GUIDANCE_TIMEOUT_MS * 1e6) as i64
        })
    }

    fn apply(
        &mut self,
        output: ModeOutput,
        localizer_input: Option<&LocalizerInput>,
        battery: f64,
        now: i64,
    ) -> Result<Vec<u8>, String> {
        let mut commands = Commands::default();
        match output {
            ModeOutput::TeleOp(output) => {
                self.start_blackbox(output.start_blackbox, "teleop");
                commands.stop_blackbox = output.stop_blackbox;
                record_teleop(&output.events, &output.logs);
                if let Some(engage) = output.set_anchor_manual {
                    if let Some(drive) = self.drive.as_mut() {
                        drive.set_anchor_manual(engage);
                    }
                }
                if output.flush_drivetrain {
                    self.action = None;
                }
                if output.reset_flywheel_stall {
                    self.flywheel.reset_stall();
                }
                if let Some(rpm) = output.flywheel_rpm {
                    self.flywheel.spin_to_rpm(rpm);
                }
                if output.stop_flywheel {
                    self.flywheel.stop_default();
                }
                if output.update_flywheel {
                    self.flywheel.update_at(now);
                }
                if output.arm_shot_detector {
                    self.shot_detector.arm_at(&self.flywheel, now);
                }
                if output.idle_shot_detector {
                    self.shot_detector.idle();
                }
                commands.motor_power = self.drive_powers(output.drive.roadrunner_velocity());
                commands.commanded_velocity = output.commanded_velocity;
                commands.intake_power = self.apply_teleop_intake(output.intake, now);
                self.apply_loader(match output.loader {
                    LoaderCommand::Hold => CommonLoader::Hold,
                    LoaderCommand::Home => CommonLoader::Home,
                    LoaderCommand::Stroke => CommonLoader::Stroke,
                    LoaderCommand::Retract => CommonLoader::Retract,
                }, now);
                commands.apriltags_enabled = output.set_april_tags_enabled;
                commands.preview_enabled = output.set_preview_enabled;
                commands.close_vision = output.close_vision;
                commands.done = output.done;
                commands.telemetry = output.telemetry;
                commands.event_count = output.events.len() + output.logs.len();
            }
            ModeOutput::SelfPlay(output) => {
                self.start_blackbox(output.start_blackbox, "selfplay");
                commands.stop_blackbox = output.stop_blackbox;
                record_teleop(&output.events, &output.logs);
                if output.reset_flywheel_stall {
                    self.flywheel.reset_stall();
                }
                if let Some(rpm) = output.flywheel_rpm {
                    self.flywheel.spin_to_rpm(rpm);
                }
                if output.stop_flywheel {
                    self.flywheel.stop_default();
                }
                if output.update_flywheel {
                    self.flywheel.update_at(now);
                }
                if output.arm_shot_detector {
                    self.shot_detector.arm_at(&self.flywheel, now);
                }
                if output.idle_shot_detector {
                    self.shot_detector.idle();
                }
                commands.motor_power = self.drive_powers(PoseVelocity2d::new(
                    output.drive.forward,
                    output.drive.strafe_left,
                    output.drive.turn_ccw,
                ));
                match output.intake {
                    SelfPlayIntakeCommand::Hold => {}
                    SelfPlayIntakeCommand::Spin(power) => commands.intake_power = power,
                    SelfPlayIntakeCommand::Stop => commands.intake_power = 0.0,
                    SelfPlayIntakeCommand::JamGuard => {
                        self.intake_jam.update_at(true, now);
                        commands.intake_power = self.intake_jam.intake().commanded_power;
                    }
                    SelfPlayIntakeCommand::StopAndResetJamGuard => {
                        self.intake_jam.update_at(false, now);
                        commands.intake_power = 0.0;
                    }
                }
                self.apply_loader(match output.loader {
                    SelfPlayLoaderCommand::Hold => CommonLoader::Hold,
                    SelfPlayLoaderCommand::Home => CommonLoader::Home,
                    SelfPlayLoaderCommand::Stroke => CommonLoader::Stroke,
                    SelfPlayLoaderCommand::Retract => CommonLoader::Retract,
                }, now);
                commands.apriltags_enabled = output.set_april_tags_enabled;
                commands.close_vision = output.close_vision;
                commands.done = output.done;
                commands.sleep_ms = output.sleep_millis.unwrap_or(0) as i64;
                commands.telemetry = output.telemetry;
                commands.event_count = output.events.len() + output.logs.len();
            }
            ModeOutput::Autonomous(output) => {
                self.start_blackbox(output.start_blackbox, "auto");
                commands.stop_blackbox = output.stop_blackbox;
                for event in &output.events {
                    let fields: Vec<_> = event.fields.iter().map(|(key, value)| {
                        (key.as_str(), auto_json(value))
                    }).collect();
                    blackbox::global().event(&event.name, &fields);
                }
                if let Some(record) = &output.blackbox_record {
                    blackbox::global().log(&[
                        ("poseXcm", JsonValue::F64(record.pose_x_cm)),
                        ("poseYcm", JsonValue::F64(record.pose_y_cm)),
                        ("headingRad", JsonValue::F64(record.heading_rad)),
                        ("hiveCm", JsonValue::from(record.hive_cm)),
                        ("hiveBearingDeg", JsonValue::from(record.hive_bearing_deg)),
                        ("flyLeftRpm", JsonValue::F64(record.flywheel_left_rpm)),
                        ("flyRightRpm", JsonValue::F64(record.flywheel_right_rpm)),
                        ("batteryVolts", JsonValue::F64(record.battery_volts)),
                    ]);
                    if record.include_world_model {
                        blackbox::log_world_model_to_black_box(&self.world.world);
                    }
                }
                let mut flower_pull_commanded = self.flower_pull_deadline_nanos.is_some();
                if let Some(deadline) = self.flower_pull_deadline_nanos {
                    if now < deadline {
                        commands.intake_power = -1.0;
                    } else {
                        self.flower_pull_deadline_nanos = None;
                        self.flower_pull_complete = true;
                        commands.intake_power = 0.0;
                    }
                }
                if output.run_flower_pull {
                    self.flower_pull_deadline_nanos = Some(now.wrapping_add(1_000_000_000));
                    self.flower_pull_complete = false;
                    flower_pull_commanded = true;
                    commands.intake_power = -1.0;
                }
                if let Some(rpm) = output.flywheel_rpm {
                    self.flywheel.spin_to_rpm(rpm);
                }
                if output.stop_flywheel {
                    self.flywheel.stop_default();
                }
                if output.arm_shot_detector {
                    self.shot_detector.arm_at(&self.flywheel, now);
                }
                let mut action_started = false;
                match output.trajectory {
                    TrajectoryCommand::Start(trajectory) => {
                        if let Some(drive) = self.drive.as_ref() {
                            self.action = Some(
                                drive
                                    .action_builder(trajectory.start_pose())
                                    .strafe_to_constant_heading(Vector2d::new(
                                        trajectory.target_x_in,
                                        trajectory.target_y_in,
                                    ))
                                    .build(),
                            );
                            action_started = true;
                        }
                    }
                    TrajectoryCommand::Hold | TrajectoryCommand::Run => {}
                }
                if matches!(output.drive, AutoDriveCommand::RoadRunnerAction) {
                    let mut completed = false;
                    if !action_started {
                        if let (Some(action), Some(drive), Some(input)) = (
                            self.action.as_mut(),
                            self.drive.as_mut(),
                            localizer_input,
                        ) {
                            let action_output = action
                                .run(drive, &ActionFrame::new(*input, battery))
                                .map_err(|error| error.to_string())?;
                            commands.motor_power = action_output.motor_powers;
                            completed = !action_output.run_again;
                        }
                    }
                    if completed {
                        self.action = None;
                    }
                } else {
                    let velocity = match output.drive {
                        AutoDriveCommand::Powers(velocity) => velocity,
                        AutoDriveCommand::VisionGuidance | AutoDriveCommand::RoadRunnerAction => {
                            AutoDriveVelocity::ZERO
                        }
                    };
                    commands.motor_power = self.drive_powers(PoseVelocity2d::new(
                        velocity.forward,
                        velocity.strafe,
                        velocity.turn,
                    ));
                }
                match output.guidance {
                    GuidanceCommand::Start => self.guidance_started_nanos = Some(now),
                    GuidanceCommand::EndNaturally | GuidanceCommand::EndInterrupted => {
                        self.guidance_started_nanos = None;
                        commands.motor_power = MotorPower::zero();
                    }
                    GuidanceCommand::Hold | GuidanceCommand::Execute => {}
                }
                if !flower_pull_commanded {
                    match output.intake {
                        AutoIntakeCommand::Hold => {}
                        AutoIntakeCommand::Spin(power) => commands.intake_power = power,
                        AutoIntakeCommand::Stop => commands.intake_power = 0.0,
                        AutoIntakeCommand::JamGuard => {
                            self.intake_jam.update_at(true, now);
                            commands.intake_power = self.intake_jam.intake().commanded_power;
                        }
                        AutoIntakeCommand::StopAndResetJamGuard => {
                            self.intake_jam.update_at(false, now);
                            commands.intake_power = 0.0;
                        }
                    }
                }
                self.apply_loader(match output.loader {
                    AutoLoaderCommand::Hold => CommonLoader::Hold,
                    AutoLoaderCommand::Home => CommonLoader::Home,
                    AutoLoaderCommand::Stroke => CommonLoader::Stroke,
                    AutoLoaderCommand::Retract => CommonLoader::Retract,
                }, now);
                commands.apriltags_enabled = output.set_april_tags_enabled;
                commands.close_vision = output.close_vision;
                commands.done = output.done;
                commands.sleep_ms = output.sleep_ms;
                commands.telemetry = output.telemetry.into_iter().map(|line| Telemetry {
                    caption: line.caption,
                    text: line.text,
                }).collect();
                commands.event_count = output.events.len();
            }
        }
        if commands.done {
            commands.motor_power = MotorPower::zero();
            self.action = None;
            self.flower_pull_deadline_nanos = None;
            commands.intake_power = 0.0;
            self.flywheel.stop_default();
            self.loader.home_at(now);
            commands.loader_position = Some(globals::LOADER_HOME_POSITION);
        }
        commands.fly_left_rpm = self.flywheel.left_target_rpm();
        commands.fly_right_rpm = self.flywheel.right_target_rpm();
        commands.fly_left_brake = self.flywheel.fly_wheel_left.as_ref().is_some_and(|motor| {
            motor.zero_power_behavior == ZeroPowerBehavior::Brake
        });
        commands.fly_right_brake = self.flywheel.fly_wheel_right.as_ref().is_some_and(|motor| {
            motor.zero_power_behavior == ZeroPowerBehavior::Brake
        });
        if self.flywheel.stalled() {
            commands.fly_left_rpm = 0.0;
            commands.fly_right_rpm = 0.0;
        }
        self.intake_spinning = commands.intake_power > 0.0;
        commands.loader_position = Some(self.loader.servo().position);
        if let Some(velocity) = commands.commanded_velocity {
            if let Some(drive) = self.drive.as_mut() {
                drive.last_commanded_velocity = Some(velocity);
            }
        }
        if commands.stop_blackbox {
            blackbox::global().stop();
        }
        commands.encode()
    }

    fn start_blackbox(&self, requested: bool, label: &str) {
        if requested && !self.blackbox_dir.as_os_str().is_empty() {
            blackbox::global().start(&self.blackbox_dir, label);
        }
    }

    fn drive_powers(&mut self, velocity: PoseVelocity2d) -> MotorPower {
        self.drive
            .as_mut()
            .map_or_else(MotorPower::zero, |drive| drive.set_drive_powers(velocity))
    }

    fn apply_teleop_intake(&mut self, command: IntakeCommand, now: i64) -> f64 {
        match command {
            IntakeCommand::Hold => 0.0,
            IntakeCommand::Spin(power) => power,
            IntakeCommand::Stop | IntakeCommand::StopAndResetJamGuard => {
                if matches!(command, IntakeCommand::StopAndResetJamGuard) {
                    self.intake_jam.update_at(false, now);
                }
                0.0
            }
            IntakeCommand::JamGuard => {
                self.intake_jam.update_at(true, now);
                self.intake_jam.intake().commanded_power
            }
        }
    }

    fn apply_loader(&mut self, command: CommonLoader, now: i64) {
        match command {
            CommonLoader::Hold => {}
            CommonLoader::Home => self.loader.home_at(now),
            CommonLoader::Stroke => {
                self.loader.stroke_at(now);
            }
            CommonLoader::Retract => {
                self.loader.retract_at(now);
            }
        }
    }
}

impl Engine for Runtime {
    fn update(&mut self, input: &[u8]) -> Result<Vec<u8>, String> {
        self.run(&Batch::parse(input)?)
    }
}

enum ModeOutput {
    TeleOp(TeleOpOutput),
    SelfPlay(SelfPlayOutput),
    Autonomous(AutoOutput),
}

#[derive(Clone, Copy)]
enum CommonLoader {
    Hold,
    Home,
    Stroke,
    Retract,
}

struct Commands {
    motor_power: MotorPower,
    commanded_velocity: Option<PoseVelocity2d>,
    intake_power: f64,
    fly_left_rpm: f64,
    fly_right_rpm: f64,
    fly_left_brake: bool,
    fly_right_brake: bool,
    loader_position: Option<f64>,
    apriltags_enabled: Option<bool>,
    preview_enabled: Option<bool>,
    close_vision: bool,
    telemetry: Vec<Telemetry>,
    event_count: usize,
    stop_blackbox: bool,
    sleep_ms: i64,
    done: bool,
}

impl Default for Commands {
    fn default() -> Self {
        Self {
            motor_power: MotorPower::zero(),
            commanded_velocity: None,
            intake_power: 0.0,
            fly_left_rpm: 0.0,
            fly_right_rpm: 0.0,
            fly_left_brake: false,
            fly_right_brake: false,
            loader_position: None,
            apriltags_enabled: None,
            preview_enabled: None,
            close_vision: false,
            telemetry: Vec::new(),
            event_count: 0,
            stop_blackbox: false,
            sleep_ms: 0,
            done: false,
        }
    }
}

impl Commands {
    fn encode(self) -> Result<Vec<u8>, String> {
        let mut output = BatchBuilder::new();
        let [fl, bl, br, fr] = self.motor_power.all();
        output.add_f64("drive.fl", fl)?;
        output.add_f64("drive.bl", bl)?;
        output.add_f64("drive.br", br)?;
        output.add_f64("drive.fr", fr)?;
        output.add_f64("intake.power", self.intake_power)?;
        output.add_f64("fly.leftRpm", self.fly_left_rpm)?;
        output.add_f64("fly.rightRpm", self.fly_right_rpm)?;
        output.add_bool("fly.leftBrake", self.fly_left_brake);
        output.add_bool("fly.rightBrake", self.fly_right_brake);
        if let Some(position) = self.loader_position {
            output.add_f64("loader.position", position)?;
        }
        if let Some(enabled) = self.apriltags_enabled {
            output.add_bool("apriltags.enabled", enabled);
        }
        if let Some(enabled) = self.preview_enabled {
            output.add_bool("preview.enabled", enabled);
        }
        output.add_bool("closeVision", self.close_vision);
        output.add_i64("eventCount", self.event_count as i64);
        output.add_i64("sleepMs", self.sleep_ms);
        output.add_bool("done", self.done);
        for line in self.telemetry {
            output.add(
                "telemetry",
                &format!("{}\u{1f}{}", line.caption.unwrap_or_default(), line.text),
            );
        }
        Ok(output.finish())
    }
}

fn combine_teleop(mut first: TeleOpOutput, second: TeleOpOutput) -> TeleOpOutput {
    first.events.extend(second.events);
    first.logs.extend(second.logs);
    first.telemetry.extend(second.telemetry);
    if second.loader != LoaderCommand::Hold {
        first.loader = second.loader;
    }
    first
}

fn combine_self_play(mut first: SelfPlayOutput, second: SelfPlayOutput) -> SelfPlayOutput {
    first.events.extend(second.events);
    first.logs.extend(second.logs);
    first.telemetry.extend(second.telemetry);
    if second.loader != SelfPlayLoaderCommand::Hold {
        first.loader = second.loader;
    }
    first
}

fn combine_auto(mut first: AutoOutput, second: AutoOutput) -> AutoOutput {
    first.events.extend(second.events);
    first.telemetry.extend(second.telemetry);
    if second.loader != AutoLoaderCommand::Hold {
        first.loader = second.loader;
    }
    first.drive = second.drive;
    first.intake = second.intake;
    first.flywheel_rpm = second.flywheel_rpm.or(first.flywheel_rpm);
    first.stop_flywheel |= second.stop_flywheel;
    first
}

fn hardware(batch: &Batch) -> Result<HardwareProbeReport, String> {
    Ok(HardwareProbeReport {
        drive_motors: boolean(batch, "hw.drive", false)?,
        up_camera: boolean(batch, "hw.upCamera", false)?,
        front_camera: boolean(batch, "hw.frontCamera", false)?,
        imu: boolean(batch, "hw.imu", false)?,
        flywheel_left: boolean(batch, "hw.flyLeft", false)?,
        flywheel_right: boolean(batch, "hw.flyRight", false)?,
        intake_motor: boolean(batch, "hw.intake", false)?,
        loader_servo: boolean(batch, "hw.loader", false)?,
    })
}

fn localizer_input(
    batch: &Batch,
    hardware: &HardwareProbeReport,
    now: i64,
) -> Result<Option<LocalizerInput>, String> {
    let imu = match (
        optional_number(batch, "imu.yaw")?,
        optional_number(batch, "imu.pitch")?,
        optional_number(batch, "imu.roll")?,
    ) {
        (Some(yaw), Some(pitch), Some(roll)) if hardware.imu => {
            Some(ImuSample::new(yaw, pitch, roll))
        }
        _ => None,
    };
    let timestamp_seconds = now as f64 / 1e9;
    if boolean(batch, "hw.deadWheels", false)? {
        let encoders = [
            raw_encoder(batch, "dw.par0", "dwv.par0")?,
            raw_encoder(batch, "dw.par1", "dwv.par1")?,
            raw_encoder(batch, "dw.perp", "dwv.perp")?,
        ];
        if encoders.iter().any(Option::is_none) {
            return Ok(None);
        }
        Ok(Some(LocalizerInput::DeadWheel(DeadWheelLocalizerSample {
            timestamp_seconds,
            timestamp_nanos: now,
            encoders: encoders.map(Option::unwrap),
            imu,
        })))
    } else {
        let encoders = [
            raw_encoder(batch, "enc.fl", "ev.fl")?,
            raw_encoder(batch, "enc.bl", "ev.bl")?,
            raw_encoder(batch, "enc.br", "ev.br")?,
            raw_encoder(batch, "enc.fr", "ev.fr")?,
        ];
        if encoders.iter().any(Option::is_none) {
            return Ok(None);
        }
        Ok(Some(LocalizerInput::Drive(DriveLocalizerSample {
            timestamp_seconds,
            timestamp_nanos: now,
            encoders: encoders.map(Option::unwrap),
            imu,
        })))
    }
}

fn raw_encoder(
    batch: &Batch,
    position: &str,
    velocity: &str,
) -> Result<Option<RawEncoderSample>, String> {
    let Some(raw_position) = optional_integer(batch, position)? else {
        return Ok(None);
    };
    Ok(Some(RawEncoderSample::new(
        i32::try_from(raw_position).map_err(|_| format!("encoder {position} is outside i32"))?,
        optional_integer(batch, velocity)?
            .map(|value| i32::try_from(value).map_err(|_| format!("velocity {velocity} is outside i32")))
            .transpose()?,
    )))
}

fn gamepad(batch: &Batch) -> Result<Gamepad, String> {
    Ok(Gamepad {
        left_stick_x: number(batch, "g1.leftStickX", 0.0)?,
        left_stick_y: number(batch, "g1.leftStickY", 0.0)?,
        right_stick_x: number(batch, "g1.rightStickX", 0.0)?,
        left_trigger: number(batch, "g1.leftTrigger", 0.0)?,
        right_trigger: number(batch, "g1.rightTrigger", 0.0)?,
        a: boolean(batch, "g1.a", false)?,
        b: boolean(batch, "g1.b", false)?,
        x: boolean(batch, "g1.x", false)?,
        y: boolean(batch, "g1.y", false)?,
        back: boolean(batch, "g1.back", false)?,
        dpad_up: boolean(batch, "g1.dpadUp", false)?,
        dpad_left: boolean(batch, "g1.dpadLeft", false)?,
        dpad_right: boolean(batch, "g1.dpadRight", false)?,
        left_bumper: boolean(batch, "g1.leftBumper", false)?,
        right_bumper: boolean(batch, "g1.rightBumper", false)?,
        left_stick_button: boolean(batch, "g1.leftStickButton", false)?,
        right_stick_button: boolean(batch, "g1.rightStickButton", false)?,
    })
}

fn tilt(available: bool, batch: &Batch) -> Result<bool, String> {
    Ok(tilt_guard(available, batch)?.is_tipping())
}

fn tilt_degrees(available: bool, batch: &Batch) -> Result<f64, String> {
    Ok(tilt_guard(available, batch)?.tilt_deg())
}

fn tilt_guard(available: bool, batch: &Batch) -> Result<TiltGuard<TiltState>, String> {
    let pitch_roll_degrees = match (
        optional_number(batch, "imu.pitch")?,
        optional_number(batch, "imu.roll")?,
    ) {
        (Some(pitch), Some(roll)) => Some((pitch.to_degrees(), roll.to_degrees())),
        _ => None,
    };
    Ok(TiltGuard::new(available.then_some(TiltState {
        pitch_roll_degrees,
    })))
}

fn sightings(batch: &Batch) -> Result<Vec<Sighting>, String> {
    batch.get_all("sighting").into_iter().map(|record| {
        let fields: Vec<_> = record.split('\u{1f}').collect();
        if fields.len() != 8 {
            return Err("sighting requires 8 unit-separator fields".to_owned());
        }
        Ok(Sighting {
            label: fields[0].to_owned(),
            distance_cm: parse_float(fields[1], "sighting.distance")?,
            bearing_deg: parse_float(fields[2], "sighting.bearing")?,
            contour_area: parse_float(fields[3], "sighting.area")?,
            is_ball: parse_bool(fields[4], "sighting.isBall")?,
            capture_time_nanos: fields[5].parse().map_err(|_| "invalid sighting capture time".to_owned())?,
            position_sigma_cm: parse_float(fields[6], "sighting.sigma")?,
            clipped: parse_bool(fields[7], "sighting.clipped")?,
        })
    }).collect()
}

fn hive_target(batch: &Batch) -> Result<Option<HiveTarget>, String> {
    let Some(record) = batch.get("hiveTarget") else { return Ok(None) };
    let fields: Vec<_> = record.split('\u{1f}').collect();
    if fields.len() != 5 {
        return Err("hiveTarget requires label/distance/bearing/capture/fromPose".to_owned());
    }
    Ok(Some(HiveTarget {
        tag_id: -1,
        label: fields[0].to_owned(),
        distance_cm: parse_float(fields[1], "hive.distance")?,
        bearing_deg: parse_float(fields[2], "hive.bearing")?,
        timestamp_nanos: fields[3].parse().map_err(|_| "invalid hive capture time".to_owned())?,
        from_ftc_pose: parse_bool(fields[4], "hive.fromPose")?,
        ..HiveTarget::default()
    }))
}

fn relative_targets(batch: &Batch, key: &str) -> Result<Vec<AutoRelativeTarget>, String> {
    batch.get_all(key).into_iter().map(|record| {
        let target = parse_relative(record)?;
        Ok(AutoRelativeTarget {
            label: target.label,
            distance_cm: target.distance_cm,
            bearing_deg: target.bearing_deg,
        })
    }).collect()
}

fn relative_target(batch: &Batch, key: &str) -> Result<Option<AutoRelativeTarget>, String> {
    batch.get(key).map(|record| {
        let target = parse_relative(record)?;
        Ok(AutoRelativeTarget {
            label: target.label,
            distance_cm: target.distance_cm,
            bearing_deg: target.bearing_deg,
        })
    }).transpose()
}

fn parse_relative(record: &str) -> Result<RelativeTarget, String> {
    let fields: Vec<_> = record.split('\u{1f}').collect();
    if fields.len() != 3 {
        return Err("relative target requires label/distance/bearing".to_owned());
    }
    Ok(RelativeTarget {
        label: fields[0].to_owned(),
        distance_cm: parse_float(fields[1], "target.distance")?,
        bearing_deg: parse_float(fields[2], "target.bearing")?,
    })
}

fn record_teleop(
    events: &[crate::opmodes::teleop::BlackBoxRecord],
    logs: &[crate::opmodes::teleop::BlackBoxRecord],
) {
    for event in events {
        let fields: Vec<_> = event.fields.iter().map(|(key, value)| {
            (key.as_str(), teleop_json(value))
        }).collect();
        blackbox::global().event(&event.name, &fields);
    }
    for record in logs {
        let fields: Vec<_> = record.fields.iter().map(|(key, value)| {
            (key.as_str(), teleop_json(value))
        }).collect();
        blackbox::global().log(&fields);
    }
}

fn teleop_json(value: &LogValue) -> JsonValue {
    match value {
        LogValue::Bool(value) => JsonValue::Bool(*value),
        LogValue::Integer(value) => JsonValue::I64(*value),
        LogValue::Float(value) => JsonValue::F64(*value),
        LogValue::Text(value) => JsonValue::String(value.clone()),
        LogValue::List(values) => JsonValue::Array(values.iter().map(teleop_json).collect()),
        LogValue::Object(values) => JsonValue::Object(
            values.iter().map(|(key, value)| (key.clone(), teleop_json(value))).collect(),
        ),
        LogValue::Null => JsonValue::Null,
    }
}

fn auto_json(value: &AutoLogValue) -> JsonValue {
    match value {
        AutoLogValue::Bool(value) => JsonValue::Bool(*value),
        AutoLogValue::Integer(value) => JsonValue::I64(*value),
        AutoLogValue::Float(value) => JsonValue::F64(*value),
        AutoLogValue::Text(value) => JsonValue::String(value.clone()),
        AutoLogValue::Null => JsonValue::Null,
    }
}

fn boolean(batch: &Batch, key: &str, default: bool) -> Result<bool, String> {
    Ok(batch.get_bool(key)?.unwrap_or(default))
}

fn integer(batch: &Batch, key: &str, default: i64) -> Result<i64, String> {
    Ok(batch.get_i64(key)?.unwrap_or(default))
}

fn optional_integer(batch: &Batch, key: &str) -> Result<Option<i64>, String> {
    batch.get_i64(key)
}

fn number(batch: &Batch, key: &str, default: f64) -> Result<f64, String> {
    Ok(batch.get_f64(key)?.unwrap_or(default))
}

fn optional_number(batch: &Batch, key: &str) -> Result<Option<f64>, String> {
    batch.get_f64(key)
}

fn text(batch: &Batch, key: &str, default: &str) -> String {
    batch.get(key).unwrap_or(default).to_owned()
}

fn parse_float(value: &str, name: &str) -> Result<f64, String> {
    let parsed = value.parse::<f64>().map_err(|_| format!("invalid {name}"))?;
    if parsed.is_finite() { Ok(parsed) } else { Err(format!("nonfinite {name}")) }
}

fn parse_bool(value: &str, name: &str) -> Result<bool, String> {
    match value {
        "true" => Ok(true),
        "false" => Ok(false),
        _ => Err(format!("invalid {name}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    static BLACKBOX_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    fn input() -> BatchBuilder {
        let mut input = BatchBuilder::new();
        input.add_i64("now", 1_000_000_000);
        input.add_bool("active", true);
        input.add_bool("hw.drive", true);
        input.add_bool("hw.imu", true);
        input.add_bool("hw.flyLeft", true);
        input.add_bool("hw.flyRight", true);
        input.add_bool("hw.intake", true);
        input.add_bool("hw.loader", true);
        for wheel in ["fl", "bl", "br", "fr"] {
            input.add_i64(&format!("enc.{wheel}"), 0);
            input.add_i64(&format!("ev.{wheel}"), 0);
        }
        input.add_f64("imu.yaw", 0.0).unwrap();
        input.add_f64("imu.pitch", 0.0).unwrap();
        input.add_f64("imu.roll", 0.0).unwrap();
        input
    }

    #[test]
    fn teleop_initializes_starts_and_emits_batched_drive_commands() {
        let mut engine = create_op_mode("BioBuzz TeleOp").unwrap();
        let first = Batch::parse(&engine.update(&input().finish()).unwrap()).unwrap();
        assert_eq!(first.get_double_for_test("loader.position"), Some(globals::LOADER_HOME_POSITION));
        let mut start = input();
        start.add_bool("started", true);
        engine.update(&start.finish()).unwrap();
        let mut drive = input();
        drive.add_bool("started", true);
        drive.add_i64("now", 1_020_000_000);
        drive.add_f64("g1.leftStickY", -1.0).unwrap();
        let output = Batch::parse(&engine.update(&drive.finish()).unwrap()).unwrap();
        assert!(output.get_f64("drive.fl").unwrap().unwrap() > 0.0);
        assert!(output.get_f64("drive.fr").unwrap().unwrap() > 0.0);
    }

    #[test]
    fn stopping_zeroes_motion_and_actuators() {
        let _blackbox_guard = BLACKBOX_TEST_LOCK.lock().unwrap_or_else(|error| error.into_inner());
        let mut engine = create_op_mode("BioBuzz TeleOp").unwrap();
        engine.update(&input().finish()).unwrap();
        let mut start = input();
        start.add_bool("started", true);
        engine.update(&start.finish()).unwrap();
        let mut stop = input();
        stop.add_bool("started", true);
        stop.add_bool("stop", true);
        stop.add_f64("g1.leftStickY", -1.0).unwrap();
        let output = Batch::parse(&engine.update(&stop.finish()).unwrap()).unwrap();
        for key in ["drive.fl", "drive.bl", "drive.br", "drive.fr", "fly.leftRpm", "intake.power"] {
            assert_eq!(output.get_f64(key).unwrap(), Some(0.0), "{key}");
        }
        assert_eq!(output.get_bool("done").unwrap(), Some(true));
    }

    #[test]
    fn missing_encoder_reads_hold_the_last_pose_instead_of_integrating_zero() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        runtime.run(&Batch::parse(&input().finish()).unwrap()).unwrap();
        let mut moved = input();
        for wheel in ["fl", "bl", "br", "fr"] {
            moved.add_i64(&format!("enc.{wheel}"), 1_000);
        }
        moved.add_i64("now", 1_020_000_000);
        runtime.run(&Batch::parse(&moved.finish()).unwrap()).unwrap();
        let expected = runtime.drive.as_ref().unwrap().pose();

        let mut missing = BatchBuilder::new();
        missing.add_i64("now", 1_040_000_000);
        missing.add_bool("hw.drive", true);
        missing.add_bool("hw.imu", true);
        missing.add_f64("imu.yaw", 0.0).unwrap();
        missing.add_f64("imu.pitch", 0.0).unwrap();
        missing.add_f64("imu.roll", 0.0).unwrap();
        runtime.run(&Batch::parse(&missing.finish()).unwrap()).unwrap();
        assert_eq!(runtime.drive.as_ref().unwrap().pose(), expected);

        let mut recovered = input();
        for wheel in ["fl", "bl", "br", "fr"] {
            recovered.add_i64(&format!("enc.{wheel}"), 1_000);
        }
        recovered.add_i64("now", 1_060_000_000);
        runtime.run(&Batch::parse(&recovered.finish()).unwrap()).unwrap();
        assert_eq!(runtime.drive.as_ref().unwrap().pose(), expected);
    }

    #[test]
    fn missing_voltage_uses_a_finite_feedforward_fallback() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        runtime.run(&Batch::parse(&input().finish()).unwrap()).unwrap();
        assert_eq!(runtime.last_battery_volts, 12.0);
        let mut valid = input();
        valid.add_f64("battery.volts", 11.7).unwrap();
        runtime.run(&Batch::parse(&valid.finish()).unwrap()).unwrap();
        runtime.run(&Batch::parse(&input().finish()).unwrap()).unwrap();
        assert_eq!(runtime.last_battery_volts, 11.7);
    }

    #[test]
    fn roadrunner_action_consumes_each_localization_sample_exactly_once() {
        let mut runtime = Runtime::new(Mode::Autonomous(BioBuzzAutonomous::new()));
        let initial_batch = Batch::parse(&input().finish()).unwrap();
        let probe = hardware(&initial_batch).unwrap();
        let initial = localizer_input(&initial_batch, &probe, 1_000_000_000)
            .unwrap()
            .unwrap();
        runtime.update_localization(&probe, &initial).unwrap();
        let mut expected = MecanumDrive::new(Pose2d::default(), &initial, true).unwrap();
        expected.update_pose_estimate(&initial).unwrap();

        let start = AutoOutput {
            drive: AutoDriveCommand::RoadRunnerAction,
            trajectory: TrajectoryCommand::Start(
                crate::opmodes::autonomous::ParkTrajectory {
                    start: crate::opmodes::autonomous::RobotPose::default(),
                    target_x_in: 12.0,
                    target_y_in: 0.0,
                    constant_heading_rad: 0.0,
                },
            ),
            ..AutoOutput::default()
        };
        let started = Batch::parse(
            &runtime
                .apply(ModeOutput::Autonomous(start), None, 12.0, 1_010_000_000)
                .unwrap(),
        )
        .unwrap();
        for key in ["drive.fl", "drive.bl", "drive.br", "drive.fr"] {
            assert_eq!(started.get_f64(key).unwrap(), Some(0.0), "{key}");
        }
        assert!(runtime.action.is_some());

        let mut moved = input();
        moved.add_i64("now", 1_020_000_000);
        for wheel in ["fl", "bl", "br", "fr"] {
            moved.add_i64(&format!("enc.{wheel}"), 1_000);
            moved.add_i64(&format!("ev.{wheel}"), 5_000);
        }
        let moved_batch = Batch::parse(&moved.finish()).unwrap();
        let next = localizer_input(&moved_batch, &probe, 1_020_000_000)
            .unwrap()
            .unwrap();
        expected.update_pose_estimate(&next).unwrap();
        runtime
            .apply(
                ModeOutput::Autonomous(AutoOutput {
                    drive: AutoDriveCommand::RoadRunnerAction,
                    trajectory: TrajectoryCommand::Run,
                    ..AutoOutput::default()
                }),
                Some(&next),
                12.0,
                1_020_000_000,
            )
            .unwrap();
        let actual = runtime.drive.as_ref().unwrap();
        assert_eq!(actual.pose(), expected.pose());
        assert_eq!(actual.last_measured_velocity, expected.last_measured_velocity);
    }

    #[test]
    fn flower_pull_reverses_immediately_and_completes_at_the_deadline() {
        let mut runtime = Runtime::new(Mode::Autonomous(BioBuzzAutonomous::new()));
        let start = AutoOutput {
            run_flower_pull: true,
            ..AutoOutput::default()
        };
        let first = Batch::parse(
            &runtime
                .apply(ModeOutput::Autonomous(start), None, 12.0, 1_000_000_000)
                .unwrap(),
        )
        .unwrap();
        assert_eq!(first.get_f64("intake.power").unwrap(), Some(-1.0));
        assert!(!runtime.flower_pull_complete);

        let ordinary = AutoOutput {
            intake: AutoIntakeCommand::Spin(1.0),
            ..AutoOutput::default()
        };
        let running = Batch::parse(
            &runtime
                .apply(ModeOutput::Autonomous(ordinary.clone()), None, 12.0, 1_500_000_000)
                .unwrap(),
        )
        .unwrap();
        assert_eq!(running.get_f64("intake.power").unwrap(), Some(-1.0));
        assert!(!runtime.flower_pull_complete);

        let complete = Batch::parse(
            &runtime
                .apply(ModeOutput::Autonomous(ordinary), None, 12.0, 2_000_000_000)
                .unwrap(),
        )
        .unwrap();
        assert_eq!(complete.get_f64("intake.power").unwrap(), Some(0.0));
        assert!(runtime.flower_pull_complete);
        assert_eq!(runtime.flower_pull_deadline_nanos, None);
    }

    #[test]
    fn autonomous_blackbox_records_are_persisted_and_flushed() {
        let _blackbox_guard = BLACKBOX_TEST_LOCK.lock().unwrap_or_else(|error| error.into_inner());
        let base = std::env::temp_dir().join(format!(
            "biobuzz-runtime-blackbox-{}-{}",
            std::process::id(),
            crate::blackbox::monotonic_nanos()
        ));
        let mut runtime = Runtime::new(Mode::Autonomous(BioBuzzAutonomous::new()));
        runtime.blackbox_dir = base.clone();
        let record = crate::opmodes::autonomous::AutoBlackBoxRecord {
            pose_x_cm: 12.5,
            pose_y_cm: -4.0,
            heading_rad: 0.25,
            hive_cm: Some(80.0),
            hive_bearing_deg: Some(10.0),
            flywheel_left_rpm: 2_000.0,
            flywheel_right_rpm: 2_010.0,
            battery_volts: 12.4,
            include_world_model: false,
        };
        runtime
            .apply(
                ModeOutput::Autonomous(AutoOutput {
                    start_blackbox: true,
                    blackbox_record: Some(record),
                    ..AutoOutput::default()
                }),
                None,
                12.4,
                1_000_000_000,
            )
            .unwrap();
        let session = blackbox::global().session_dir().expect("BlackBox session");
        runtime
            .apply(
                ModeOutput::Autonomous(AutoOutput {
                    stop_blackbox: true,
                    ..AutoOutput::default()
                }),
                None,
                12.4,
                1_020_000_000,
            )
            .unwrap();
        let log = std::fs::read_to_string(session.join("state.jsonl")).unwrap();
        assert!(log.contains("\"event\":\"session_start\""));
        assert!(log.contains("\"poseXcm\":12.5"));
        assert!(log.contains("\"batteryVolts\":12.4"));
        assert!(!blackbox::global().active());
        let _ = std::fs::remove_dir_all(base);
    }

    #[test]
    fn unknown_opmode_and_malformed_batches_fail_without_a_handle() {
        assert!(create_op_mode("not an OpMode").is_err());
        let mut engine = create_op_mode("BioBuzz Autonomous").unwrap();
        assert!(engine.update(b"bad").is_err());
    }

    trait TestBatch {
        fn get_double_for_test(&self, key: &str) -> Option<f64>;
    }
    impl TestBatch for Batch {
        fn get_double_for_test(&self, key: &str) -> Option<f64> {
            self.get_f64(key).unwrap()
        }
    }
}
