//! Production composition of the Rust OpModes over the versioned JNI batches.

use std::path::PathBuf;

use crate::autonomy::{AutonomyModelAdapter, Sighting};
use crate::batch::{Batch, BatchBuilder};
use crate::blackbox::{self, FrameGrabProcessor, JpegFrameEncoder, JsonValue};
use crate::debug_snapshot::{self, LoopTiming};
use crate::driveconfig;
use crate::engine::Engine;
use crate::globals::{self, NnMode};
use crate::hardware::{
    HardwareProbeReport, IntakeJamGuard, IntakeJamState, IntakeState, TiltGuard, TiltState,
};
use crate::hive_scoring::{HiveTarget, ShooterModel};
use crate::motors::{
    FlyWheel, Loader, LoaderPhase, MotorReadError, PickupCurrentSensor, ShotDetector,
    ZeroPowerBehavior,
};
use crate::neural::{NeuralReferee, ShotPredictor};
use crate::opmodes::autonomous::{
    AutoInput, AutoLogValue, AutoOutput, BioBuzzAutonomous, CrateHiveModel, CrateShotModel,
    DriveCommand as AutoDriveCommand, GuidanceCommand, IntakeCommand as AutoIntakeCommand,
    LoaderCommand as AutoLoaderCommand, LoaderFrame as AutoLoaderFrame, LoaderStage,
    RelativeTarget as AutoRelativeTarget, ShotModel as AutoShotModel, TrajectoryCommand,
};
use crate::opmodes::teleop::self_play::{BioBuzzSelfPlay, SelfPlayInput, SelfPlayOutput};
use crate::opmodes::teleop::{
    BioBuzzTeleOp, DriveCommand, FlywheelFrame, Gamepad, IntakeCommand,
    IntakeCommand as SelfPlayIntakeCommand, LoaderCommand, LoaderCommand as SelfPlayLoaderCommand,
    LoaderFrame, LocalizationFrame, LogValue, RelativeTarget,
    RelativeTarget as SelfPlayRelativeTarget, RobotPose, ShotModel, TeleOpInput, TeleOpOutput,
    Telemetry,
};
use crate::roadrunner::mecanum_drive::{
    Action, ActionFrame, MecanumDrive, MotorPower, SequentialAction,
};
use crate::roadrunner::{
    DeadWheelLocalizerSample, DriveLocalizerSample, ImuSample, LocalizerInput, Pose2d,
    PoseVelocity2d, RawEncoderSample, Vector2d, VisualPoseCorrector,
};
use crate::vision::april_tags::{AprilTagMeasurement, capture_is_fresh, select_hive_target};
use crate::vision::neural_measurements::{NeuralMeasurementStream, NeuralSnapshot};
use crate::vision::subsystem::VisionSubsystem;
use crate::vision_guidance::{
    VisionGuidanceConfig, VisionGuidanceController, VisionSnapshot as GuidanceSnapshot,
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
    visual_corrector: Option<VisualPoseCorrector>,
    flywheel: FlyWheel,
    loader: Loader,
    shot_detector: ShotDetector,
    intake_jam: IntakeJamGuard<IntakeState>,
    pickup: PickupCurrentSensor,
    intake_spinning: bool,
    action: Option<SequentialAction>,
    vision: VisionSubsystem,
    neural_stream: NeuralMeasurementStream,
    neural_referee: NeuralReferee,
    neural_filter_key: (i64, Option<i64>, bool),
    filtered_native_sightings: Vec<Sighting>,
    guidance: VisionGuidanceController,
    guidance_active: bool,
    flower_pull_deadline_nanos: Option<i64>,
    flower_pull_complete: bool,
    blackbox_dir: PathBuf,
    front_frame_grabber: FrameGrabProcessor,
    up_frame_grabber: FrameGrabProcessor,
    last_battery_volts: f64,
    last_debug_hash: Option<String>,
    debug_batch: Option<Batch>,
    loop_timings: LoopTiming,
}

impl Runtime {
    fn new(mode: Mode) -> Self {
        let mut vision = VisionSubsystem::new();
        vision.set_localization_enabled(true);
        Self {
            mode,
            initialized: false,
            started: false,
            world: AutonomyModelAdapter::new(),
            hive: CrateHiveModel,
            shot: RuntimeShot::new(0.0),
            drive: None,
            visual_corrector: None,
            flywheel: FlyWheel::new(false, false),
            loader: Loader::new(),
            shot_detector: ShotDetector::new(),
            intake_jam: IntakeJamGuard::new(IntakeState::default()),
            pickup: PickupCurrentSensor::new(),
            intake_spinning: false,
            action: None,
            vision,
            neural_stream: NeuralMeasurementStream::default(),
            neural_referee: NeuralReferee::new(),
            neural_filter_key: (0, None, false),
            filtered_native_sightings: Vec::new(),
            guidance: VisionGuidanceController::new(),
            guidance_active: false,
            flower_pull_deadline_nanos: None,
            flower_pull_complete: false,
            blackbox_dir: PathBuf::new(),
            front_frame_grabber: FrameGrabProcessor::new(
                "FRONT",
                Box::new(JpegFrameEncoder::new()),
            ),
            up_frame_grabber: FrameGrabProcessor::new("UP", Box::new(JpegFrameEncoder::new())),
            last_battery_volts: 12.0,
            last_debug_hash: None,
            debug_batch: None,
            loop_timings: LoopTiming::new(),
        }
    }

    fn run(&mut self, batch: &Batch) -> Result<Vec<u8>, String> {
        self.loop_timings.record(batch)?;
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
        self.shot.inner.predictor.init_from_batch(batch)?;
        let hardware = hardware(batch)?;
        self.ingest_sensors(batch, &hardware, now)?;
        if !hardware.drive_motors {
            // Drive loss must invalidate the cached pose even when encoder input is
            // absent and the normal localization update would otherwise be skipped.
            self.drive = None;
            self.visual_corrector = None;
            self.action = None;
            self.vision.invalidate_visual_pose();
        }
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
        self.ingest_neural_snapshot(batch)?;
        let mut sightings = sightings(batch)?;
        let native_sightings =
            self.authority_filtered_native_sightings(now, globals::NN_DETECTOR_MODE);
        sightings.extend_from_slice(native_sightings);
        sightings.retain(|sighting| sighting_is_fresh(sighting, now));
        let hive_target = hive_target(batch, now, globals::selected_team())?;
        let nearest_ball =
            nearest_sighting(relative_target(batch, "nearestBall")?, &sightings, false);
        let nearest_flower =
            nearest_sighting(relative_target(batch, "nearestFlower")?, &sightings, true);
        let gamepad = gamepad(batch)?;
        let tipping = tilt(hardware.imu, batch)?;
        let guidance_done = self.guidance_active && self.guidance.done(now);

        let output = match &mut self.mode {
            Mode::TeleOp(op) => {
                let input = TeleOpInput {
                    now_nanos: now,
                    gamepad1: gamepad,
                    hardware: hardware.clone(),
                    localization,
                    sightings,
                    nearest_ball: nearest_ball.map(|target| RelativeTarget {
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
                    build_id: debug_snapshot::build_label(batch),
                    debug_hash: self.last_debug_hash.clone(),
                    camera_mode: text(batch, "camera.mode", ""),
                    preview_enabled: boolean(batch, "preview.enabled", false)?,
                    cpu: None,
                    vision_telemetry: vec![Telemetry {
                        caption: Some("Vision".to_owned()),
                        text: self.vision.telemetry_line(),
                    }],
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
                    nearest_flower: nearest_flower.map(|target| SelfPlayRelativeTarget {
                        label: target.label,
                        distance_cm: target.distance_cm,
                        bearing_deg: target.bearing_deg,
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
                    nearest_flower,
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
                    vision_correction_enabled: self
                        .drive
                        .as_ref()
                        .is_some_and(|drive| drive.vision_correction_enabled),
                    roadrunner_untuned: self.drive.is_none(),
                    neural_telemetry: Vec::new(),
                    vision_telemetry: vec![crate::opmodes::autonomous::AutoTelemetry::line(
                        self.vision.telemetry_line(),
                    )],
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
                    ModeOutput::Autonomous(op.update(
                        &input,
                        &mut self.world,
                        &self.hive,
                        &mut self.shot,
                    ))
                }
            }
        };
        self.debug_batch = match &output {
            ModeOutput::TeleOp(output) if output.capture_debug_snapshot => Some(batch.clone()),
            _ => None,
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

    fn ingest_neural_snapshot(&mut self, batch: &Batch) -> Result<(), String> {
        let detections = batch.get_all("nnDetection");
        let timings = batch.get_all("nnTiming");
        let snapshot = NeuralSnapshot::from_records(&detections, &timings)?;
        self.neural_referee
            .ingest_snapshot(&mut self.neural_stream, snapshot)
            .map(|_| ())
    }

    fn authority_filtered_native_sightings(&mut self, now_nanos: i64, mode: NnMode) -> &[Sighting] {
        let key = (
            self.vision.front_capture_timestamp(),
            self.neural_referee.latest_capture_nanos(),
            self.neural_referee.is_fresh_at(now_nanos),
        );
        if key != self.neural_filter_key {
            let vision = &self.vision;
            let filtered = self.neural_referee.filter_targets_at(
                vision.sighting_targets(),
                mode,
                now_nanos,
                |detection, capture| vision.project_detection(detection, capture),
            );
            self.filtered_native_sightings = filtered
                .into_iter()
                .map(|target| target.into_sighting())
                .collect();
            self.neural_filter_key = key;
        }
        &self.filtered_native_sightings
    }

    fn flywheel_frame(&self, hardware: &HardwareProbeReport) -> FlywheelFrame {
        FlywheelFrame {
            left_present: hardware.flywheel_left,
            right_present: hardware.flywheel_right,
            stalled: self.flywheel.stalled(),
            stall_side: self.flywheel.stall_side().to_owned(),
            left_rpm: self
                .flywheel
                .fly_wheel_left
                .as_ref()
                .map_or(0.0, |motor| motor.rpm_or_zero()),
            right_rpm: self
                .flywheel
                .fly_wheel_right
                .as_ref()
                .map_or(0.0, |motor| motor.rpm_or_zero()),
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
            self.visual_corrector = None;
            self.action = None;
            self.vision.invalidate_visual_pose();
            return Ok(None);
        }
        if self.drive.is_none() {
            self.vision.invalidate_visual_pose();
            let mut drive = MecanumDrive::new(Pose2d::default(), input, hardware.imu)
                .map_err(|error| error.to_string())?;
            let corrector = VisualPoseCorrector::new(drive.pose());
            drive.set_pose_corrector(Box::new(corrector.clone()));
            drive.vision_correction_enabled = true;
            self.visual_corrector = Some(corrector);
            self.drive = Some(drive);
        }
        self.update_visual_correction(input);
        let drive = self.drive.as_mut().unwrap();
        drive
            .update_pose_estimate(input)
            .map_err(|error| error.to_string())?;
        let pose = drive.pose();
        self.vision.set_robot_pose(pose);
        Ok(Some(LocalizationFrame {
            pose: pose.into(),
            last_commanded_velocity: drive.last_commanded_velocity,
            measured_velocity: drive.last_measured_velocity,
            is_being_pushed: drive.is_being_pushed,
            using_dead_wheels: drive.using_dead_wheels,
        }))
    }

    fn update_visual_correction(&mut self, input: &LocalizerInput) {
        let (Some(drive), Some(corrector)) = (self.drive.as_ref(), self.visual_corrector.as_ref())
        else {
            return;
        };
        if !drive.vision_correction_enabled {
            return;
        }
        corrector.set_is_being_pushed(drive.is_being_pushed);
        let observations = self.vision.drain_up_observations();
        if observations.is_empty() {
            // Reuse the latest observation only for freshness/confidence. Its motion
            // timestamp prevents duplicate integration and disarms stale correction.
            corrector.update(
                input.timestamp_nanos(),
                drive.pose(),
                self.vision.up_observation(),
                None,
            );
        } else {
            corrector.update_up_observations(input.timestamp_nanos(), drive.pose(), &observations);
        }
    }

    fn apply(
        &mut self,
        output: ModeOutput,
        localizer_input: Option<&LocalizerInput>,
        battery: f64,
        now: i64,
    ) -> Result<Vec<u8>, String> {
        let capture_debug = matches!(
            &output,
            ModeOutput::TeleOp(output) if output.capture_debug_snapshot
        );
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
                    self.flywheel
                        .spin_to_rpm(rpm.clamp(0.0, globals::FLYWHEEL_OPERATING_MAX_RPM));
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
                commands.motor_power = Self::teleop_drive_powers(output.drive);
                commands.commanded_velocity = output.commanded_velocity;
                commands.intake_power = self.apply_teleop_intake(output.intake, now);
                self.apply_loader(
                    match output.loader {
                        LoaderCommand::Hold => CommonLoader::Hold,
                        LoaderCommand::Home => CommonLoader::Home,
                        LoaderCommand::Stroke => CommonLoader::Stroke,
                        LoaderCommand::Retract => CommonLoader::Retract,
                    },
                    now,
                );
                commands.apriltags_enabled = output.set_april_tags_enabled;
                commands.preview_enabled = output.set_preview_enabled;
                commands.close_vision = output.close_vision;
                commands.reset_imu_yaw = output.reset_imu_yaw;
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
                    self.flywheel
                        .spin_to_rpm(rpm.clamp(0.0, globals::FLYWHEEL_OPERATING_MAX_RPM));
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
                self.apply_loader(
                    match output.loader {
                        SelfPlayLoaderCommand::Hold => CommonLoader::Hold,
                        SelfPlayLoaderCommand::Home => CommonLoader::Home,
                        SelfPlayLoaderCommand::Stroke => CommonLoader::Stroke,
                        SelfPlayLoaderCommand::Retract => CommonLoader::Retract,
                    },
                    now,
                );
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
                    let fields: Vec<_> = event
                        .fields
                        .iter()
                        .map(|(key, value)| (key.as_str(), auto_json(value)))
                        .collect();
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
                    self.flywheel
                        .spin_to_rpm(rpm.clamp(0.0, globals::FLYWHEEL_OPERATING_MAX_RPM));
                }
                if output.stop_flywheel {
                    self.flywheel.stop_default();
                }
                if output.arm_shot_detector {
                    self.shot_detector.arm_at(&self.flywheel, now);
                }
                match output.guidance {
                    GuidanceCommand::Start => {
                        let pose = self
                            .drive
                            .as_ref()
                            .map_or_else(Pose2d::default, |drive| drive.pose());
                        self.guidance
                            .start(pose, &VisionGuidanceConfig::default(), now);
                        self.guidance_active = true;
                    }
                    GuidanceCommand::EndNaturally | GuidanceCommand::EndInterrupted => {
                        self.guidance.end();
                        self.guidance_active = false;
                    }
                    GuidanceCommand::Hold | GuidanceCommand::Execute => {}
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
                        if self.action.is_some() {
                            if let Some(input) = localizer_input {
                                self.update_visual_correction(input);
                            }
                        }
                        if let (Some(action), Some(drive), Some(input)) =
                            (self.action.as_mut(), self.drive.as_mut(), localizer_input)
                        {
                            let action_output = action
                                .run(drive, &ActionFrame::new(*input, battery))
                                .map_err(|error| error.to_string())?;
                            self.vision.set_robot_pose(drive.pose());
                            commands.motor_power = action_output.motor_powers;
                            completed = !action_output.run_again;
                        }
                    }
                    if completed {
                        self.action = None;
                    }
                } else {
                    match output.drive {
                        AutoDriveCommand::Powers(velocity) => {
                            commands.motor_power = self.drive_powers(PoseVelocity2d::new(
                                velocity.forward,
                                velocity.strafe,
                                velocity.turn,
                            ));
                        }
                        AutoDriveCommand::VisionGuidance => {
                            if self.guidance_active {
                                let pose = self
                                    .drive
                                    .as_ref()
                                    .map_or_else(Pose2d::default, |drive| drive.pose());
                                let snapshot =
                                    (self.vision.up_capture_timestamp() > 0).then(|| {
                                        GuidanceSnapshot::new(
                                            self.vision.up_capture_timestamp(),
                                            self.vision.confidence(),
                                        )
                                    });
                                let guided = self.guidance.execute(pose, snapshot.as_ref(), now);
                                commands.motor_power = self.drive_powers(guided.velocity);
                            }
                        }
                        AutoDriveCommand::RoadRunnerAction => {}
                    }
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
                self.apply_loader(
                    match output.loader {
                        AutoLoaderCommand::Hold => CommonLoader::Hold,
                        AutoLoaderCommand::Home => CommonLoader::Home,
                        AutoLoaderCommand::Stroke => CommonLoader::Stroke,
                        AutoLoaderCommand::Retract => CommonLoader::Retract,
                    },
                    now,
                );
                commands.apriltags_enabled = output.set_april_tags_enabled;
                commands.close_vision = output.close_vision;
                commands.done = output.done;
                commands.sleep_ms = output.sleep_ms;
                commands.telemetry = output
                    .telemetry
                    .into_iter()
                    .map(|line| Telemetry {
                        caption: line.caption,
                        text: line.text,
                    })
                    .collect();
                commands.event_count = output.events.len();
            }
        }
        if commands.done {
            commands.motor_power = MotorPower::zero();
            self.action = None;
            self.guidance.end();
            self.guidance_active = false;
            self.flower_pull_deadline_nanos = None;
            commands.intake_power = 0.0;
            self.flywheel.stop_default();
            commands.loader_power = Some(globals::LOADER_STOP_POWER);
        }
        if commands.close_vision {
            self.vision.close();
        }
        commands.fly_left_rpm = self.flywheel.left_target_rpm();
        commands.fly_right_rpm = self.flywheel.right_target_rpm();
        commands.fly_left_brake = self
            .flywheel
            .fly_wheel_left
            .as_ref()
            .is_some_and(|motor| motor.zero_power_behavior == ZeroPowerBehavior::Brake);
        commands.fly_right_brake = self
            .flywheel
            .fly_wheel_right
            .as_ref()
            .is_some_and(|motor| motor.zero_power_behavior == ZeroPowerBehavior::Brake);
        if self.flywheel.stalled() {
            commands.fly_left_rpm = 0.0;
            commands.fly_right_rpm = 0.0;
        }
        self.intake_spinning = commands.intake_power > 0.0;
        if !commands.done {
            commands.loader_power = Some(self.loader.servo().power);
        }
        if let Some(velocity) = commands.commanded_velocity {
            if let Some(drive) = self.drive.as_mut() {
                drive.last_commanded_velocity = Some(velocity);
            }
        }
        if capture_debug {
            let debug_text = match self.capture_debug_snapshot(&commands) {
                Ok(code) => {
                    blackbox::global().event(
                        "debug_snapshot",
                        &[("debugHash", JsonValue::from(code.clone()))],
                    );
                    code
                }
                Err(error) => format!("SAVE FAILED: {error}"),
            };
            if let Some(line) = commands
                .telemetry
                .iter_mut()
                .find(|line| line.caption.as_deref() == Some("Debug hash"))
            {
                line.text = debug_text;
            } else {
                commands
                    .telemetry
                    .push(Telemetry::text("Debug hash", debug_text));
            }
        }
        if commands.stop_blackbox {
            blackbox::global().stop();
        }
        commands.encode()
    }

    fn capture_debug_snapshot(&mut self, commands: &Commands) -> Result<String, String> {
        let batch = self
            .debug_batch
            .take()
            .ok_or_else(|| "debug input batch is unavailable".to_owned())?;
        let session = blackbox::global().session_dir();
        let blackbox_info = JsonValue::Object(vec![
            (
                "sessionDir".to_owned(),
                JsonValue::from(
                    session
                        .as_ref()
                        .map(|path| path.to_string_lossy().into_owned()),
                ),
            ),
            (
                "stateLog".to_owned(),
                JsonValue::from(
                    session
                        .as_ref()
                        .map(|path| path.join("state.jsonl").to_string_lossy().into_owned()),
                ),
            ),
        ]);
        let drivetrain = JsonValue::Object(
            driveconfig::summary()
                .into_iter()
                .map(|(name, value)| (name.to_owned(), JsonValue::from(value)))
                .collect(),
        );
        let code = blackbox::global().debug_snapshot(&[
            ("schemaVersion", JsonValue::I64(1)),
            ("build", debug_snapshot::build_json(&batch)),
            ("input", batch_json(&batch)),
            ("output", commands.debug_json()),
            ("drivetrain", drivetrain),
            ("blackbox", blackbox_info),
            ("loopTiming", self.loop_timings.snapshot()),
        ])?;
        self.last_debug_hash = Some(code.clone());
        Ok(code)
    }

    fn start_blackbox(&self, requested: bool, label: &str) {
        if requested && !self.blackbox_dir.as_os_str().is_empty() {
            blackbox::global().start(&self.blackbox_dir, label);
        }
    }

    fn blackbox_frame_grabber(&mut self, camera: &str) -> Option<&mut FrameGrabProcessor> {
        if camera.eq_ignore_ascii_case("front") || camera.eq_ignore_ascii_case("ground") {
            Some(&mut self.front_frame_grabber)
        } else if camera.eq_ignore_ascii_case("up") || camera.eq_ignore_ascii_case("high") {
            Some(&mut self.up_frame_grabber)
        } else {
            None
        }
    }

    fn record_blackbox_frame(
        &mut self,
        camera: &str,
        width: usize,
        height: usize,
        row_stride: usize,
        capture_nanos: i64,
        rgba: &[u8],
    ) -> Result<(), String> {
        if !blackbox::global().active() {
            return Ok(());
        }
        let Some(processor) = self.blackbox_frame_grabber(camera) else {
            return Ok(());
        };
        processor
            .init()
            .map_err(|error| format!("failed to start {camera} BlackBox worker: {error}"))?;
        processor
            .process_rgba(width, height, row_stride, capture_nanos, rgba)
            .map(|_| ())
    }

    fn teleop_drive_powers(command: DriveCommand) -> MotorPower {
        let [fl, fr, bl, br] = driveconfig::mix(command.forward, command.strafe, command.turn);
        MotorPower::new(fl, bl, br, fr)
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

    fn frame(
        &mut self,
        camera: &str,
        width: i32,
        height: i32,
        row_stride: i32,
        capture_nanos: i64,
        rgba: &[u8],
    ) -> Result<(), String> {
        let width = usize::try_from(width).map_err(|_| "negative frame width".to_owned())?;
        let height = usize::try_from(height).map_err(|_| "negative frame height".to_owned())?;
        let row_stride =
            usize::try_from(row_stride).map_err(|_| "negative frame stride".to_owned())?;
        self.vision
            .process_rgba(camera, width, height, row_stride, capture_nanos, rgba)
            .map_err(|error| error.to_string())?;
        self.record_blackbox_frame(camera, width, height, row_stride, capture_nanos, rgba)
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
    loader_power: Option<f64>,
    apriltags_enabled: Option<bool>,
    preview_enabled: Option<bool>,
    close_vision: bool,
    reset_imu_yaw: bool,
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
            loader_power: None,
            apriltags_enabled: None,
            preview_enabled: None,
            close_vision: false,
            reset_imu_yaw: false,
            telemetry: Vec::new(),
            event_count: 0,
            stop_blackbox: false,
            sleep_ms: 0,
            done: false,
        }
    }
}

impl Commands {
    fn debug_json(&self) -> JsonValue {
        let [fl, bl, br, fr] = self.motor_power.all();
        JsonValue::Object(vec![
            ("motorOrder".to_owned(), JsonValue::from("FL,BL,BR,FR")),
            (
                "drive".to_owned(),
                JsonValue::Object(vec![
                    ("fl".to_owned(), JsonValue::from(fl)),
                    ("bl".to_owned(), JsonValue::from(bl)),
                    ("br".to_owned(), JsonValue::from(br)),
                    ("fr".to_owned(), JsonValue::from(fr)),
                ]),
            ),
            ("intakePower".to_owned(), JsonValue::from(self.intake_power)),
            ("flyLeftRpm".to_owned(), JsonValue::from(self.fly_left_rpm)),
            (
                "flyRightRpm".to_owned(),
                JsonValue::from(self.fly_right_rpm),
            ),
            (
                "flyLeftBrake".to_owned(),
                JsonValue::from(self.fly_left_brake),
            ),
            (
                "flyRightBrake".to_owned(),
                JsonValue::from(self.fly_right_brake),
            ),
            ("loaderPower".to_owned(), JsonValue::from(self.loader_power)),
            (
                "resetImuYaw".to_owned(),
                JsonValue::from(self.reset_imu_yaw),
            ),
            ("done".to_owned(), JsonValue::from(self.done)),
            (
                "telemetry".to_owned(),
                JsonValue::Array(
                    self.telemetry
                        .iter()
                        .map(|line| {
                            JsonValue::from(match line.caption.as_deref() {
                                Some("") | None => line.text.clone(),
                                Some(caption) => format!("{caption}: {}", line.text),
                            })
                        })
                        .collect(),
                ),
            ),
        ])
    }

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
        if let Some(power) = self.loader_power {
            output.add_f64("loader.power", power)?;
        }
        if let Some(enabled) = self.apriltags_enabled {
            output.add_bool("apriltags.enabled", enabled);
        }
        if let Some(enabled) = self.preview_enabled {
            output.add_bool("preview.enabled", enabled);
        }
        output.add_bool("closeVision", self.close_vision);
        output.add_bool("resetImuYaw", self.reset_imu_yaw);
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

fn batch_json(batch: &Batch) -> JsonValue {
    let mut fields: Vec<(String, JsonValue)> = Vec::new();
    for (key, value) in batch.records() {
        if let Some((_, existing)) = fields.iter_mut().find(|(name, _)| name == key) {
            if let JsonValue::Array(values) = existing {
                values.push(JsonValue::from(value.clone()));
            } else {
                let first = std::mem::replace(existing, JsonValue::Null);
                *existing = JsonValue::Array(vec![first, JsonValue::from(value.clone())]);
            }
        } else {
            fields.push((key.clone(), JsonValue::from(value.clone())));
        }
    }
    JsonValue::Object(fields)
}

fn combine_teleop(mut first: TeleOpOutput, second: TeleOpOutput) -> TeleOpOutput {
    first.events.extend(second.events);
    first.logs.extend(second.logs);
    first.telemetry.extend(second.telemetry);
    first.reset_imu_yaw |= second.reset_imu_yaw;
    first.capture_debug_snapshot |= second.capture_debug_snapshot;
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
            .map(|value| {
                i32::try_from(value).map_err(|_| format!("velocity {velocity} is outside i32"))
            })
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
        start: boolean(batch, "g1.start", false)?,
        dpad_up: boolean(batch, "g1.dpadUp", false)?,
        dpad_down: boolean(batch, "g1.dpadDown", false)?,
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
    Ok(TiltGuard::new(
        available.then_some(TiltState { pitch_roll_degrees }),
    ))
}

fn sighting_is_fresh(sighting: &Sighting, now: i64) -> bool {
    sighting.capture_time_nanos == 0 || {
        let age = now.wrapping_sub(sighting.capture_time_nanos);
        age >= 0 && age <= 500_000_000
    }
}

fn sightings(batch: &Batch) -> Result<Vec<Sighting>, String> {
    batch
        .get_all("sighting")
        .into_iter()
        .map(|record| {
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
                capture_time_nanos: fields[5]
                    .parse()
                    .map_err(|_| "invalid sighting capture time".to_owned())?,
                position_sigma_cm: parse_float(fields[6], "sighting.sigma")?,
                clipped: parse_bool(fields[7], "sighting.clipped")?,
            })
        })
        .collect()
}

fn hive_target(
    batch: &Batch,
    now_nanos: i64,
    team: globals::TeamColor,
) -> Result<Option<HiveTarget>, String> {
    let records = batch.get_all("aprilTag");
    if !records.is_empty() {
        let measurements = records
            .into_iter()
            .map(AprilTagMeasurement::parse)
            .collect::<Result<Vec<_>, _>>()?;
        return Ok(select_hive_target(&measurements, team, now_nanos));
    }

    let Some(record) = batch.get("hiveTarget") else {
        return Ok(None);
    };
    let fields: Vec<_> = record.split('\u{1f}').collect();
    if fields.len() != 5 {
        return Err("hiveTarget requires label/distance/bearing/capture/fromPose".to_owned());
    }
    let target = HiveTarget {
        tag_id: -1,
        label: fields[0].to_owned(),
        distance_cm: parse_float(fields[1], "hive.distance")?,
        bearing_deg: parse_float(fields[2], "hive.bearing")?,
        timestamp_nanos: fields[3]
            .parse()
            .map_err(|_| "invalid hive capture time".to_owned())?,
        from_ftc_pose: parse_bool(fields[4], "hive.fromPose")?,
        ..HiveTarget::default()
    };
    Ok(capture_is_fresh(target.timestamp_nanos, now_nanos).then_some(target))
}

fn relative_targets(batch: &Batch, key: &str) -> Result<Vec<AutoRelativeTarget>, String> {
    batch
        .get_all(key)
        .into_iter()
        .map(|record| {
            let target = parse_relative(record)?;
            Ok(AutoRelativeTarget {
                label: target.label,
                distance_cm: target.distance_cm,
                bearing_deg: target.bearing_deg,
            })
        })
        .collect()
}

fn relative_target(batch: &Batch, key: &str) -> Result<Option<AutoRelativeTarget>, String> {
    batch
        .get(key)
        .map(|record| {
            let target = parse_relative(record)?;
            Ok(AutoRelativeTarget {
                label: target.label,
                distance_cm: target.distance_cm,
                bearing_deg: target.bearing_deg,
            })
        })
        .transpose()
}

fn nearest_sighting(
    transported: Option<AutoRelativeTarget>,
    sightings: &[Sighting],
    flower: bool,
) -> Option<AutoRelativeTarget> {
    transported.or_else(|| {
        sightings
            .iter()
            .filter(|sighting| {
                if flower {
                    !sighting.is_ball && sighting.label == "Flower"
                } else {
                    sighting.is_ball
                }
            })
            .min_by(|left, right| left.distance_cm.total_cmp(&right.distance_cm))
            .map(|sighting| AutoRelativeTarget {
                label: sighting.label.clone(),
                distance_cm: sighting.distance_cm,
                bearing_deg: sighting.bearing_deg,
            })
    })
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
        let fields: Vec<_> = event
            .fields
            .iter()
            .map(|(key, value)| (key.as_str(), teleop_json(value)))
            .collect();
        blackbox::global().event(&event.name, &fields);
    }
    for record in logs {
        let fields: Vec<_> = record
            .fields
            .iter()
            .map(|(key, value)| (key.as_str(), teleop_json(value)))
            .collect();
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
            values
                .iter()
                .map(|(key, value)| (key.clone(), teleop_json(value)))
                .collect(),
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
    let parsed = value
        .parse::<f64>()
        .map_err(|_| format!("invalid {name}"))?;
    if parsed.is_finite() {
        Ok(parsed)
    } else {
        Err(format!("nonfinite {name}"))
    }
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
    use crate::vision::neural_measurements::{NeuralDetection, NeuralTiming};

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

    fn neural_snapshot(capture_nanos: i64, detections: Vec<NeuralDetection>) -> NeuralSnapshot {
        NeuralSnapshot {
            timing: NeuralTiming {
                capture_time_nanos: capture_nanos,
                inference_ms: 10.0,
                input_width: 640,
                input_height: 480,
            },
            detections,
        }
    }

    fn neural_detection(capture_nanos: i64, x: f64, y: f64) -> NeuralDetection {
        NeuralDetection {
            label: "Pollen".to_owned(),
            confidence: 0.9,
            left_px: x,
            top_px: y,
            width_px: 40.0,
            height_px: 40.0,
            capture_time_nanos: capture_nanos,
        }
    }

    fn blank_front_frame(runtime: &mut Runtime, capture_nanos: i64) {
        runtime
            .vision
            .process_rgba(
                "FRONT",
                640,
                480,
                640 * 4,
                capture_nanos,
                &vec![128; 640 * 480 * 4],
            )
            .unwrap();
    }

    #[test]
    fn teleop_uses_macaroni_open_loop_powers_in_motor_order() {
        let powers = Runtime::teleop_drive_powers(DriveCommand {
            forward: 0.8,
            strafe: 0.3,
            turn: -0.2,
        })
        .all();
        let expected = [0.9 / 1.3, 0.3 / 1.3, 1.0, 0.7 / 1.3];
        for index in 0..4 {
            assert!((powers[index] - expected[index]).abs() < 1e-12);
        }
    }

    #[test]
    fn teleop_full_stick_inputs_match_macaroni_teleop() {
        let powers = Runtime::teleop_drive_powers(DriveCommand {
            forward: 1.0,
            strafe: 1.0,
            turn: 1.0,
        });
        assert_eq!(powers.all(), [1.0, 1.0 / 3.0, 1.0 / 3.0, -1.0 / 3.0]);
    }

    #[test]
    fn native_neural_filter_tracks_capture_snapshot_and_freshness() {
        let capture_nanos = 1_000_000_000;
        let now_nanos = capture_nanos + 100_000_000;
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        let mut rgba = vec![128; 640 * 480 * 4];
        for y in 200..240 {
            for x in 300..340 {
                let offset = (y * 640 + x) * 4;
                rgba[offset] = 255;
                rgba[offset + 1] = 128;
                rgba[offset + 2] = 0;
                rgba[offset + 3] = 255;
            }
        }
        runtime
            .vision
            .process_rgba("FRONT", 640, 480, 640 * 4, capture_nanos, &rgba)
            .unwrap();
        assert!(!runtime.vision.sighting_targets().is_empty());
        assert!(
            !runtime
                .authority_filtered_native_sightings(now_nanos, NnMode::Referee)
                .is_empty()
        );
        runtime
            .neural_referee
            .ingest_snapshot(
                &mut runtime.neural_stream,
                Some(neural_snapshot(
                    capture_nanos,
                    vec![neural_detection(capture_nanos, 10.0, 10.0)],
                )),
            )
            .unwrap();

        assert!(
            runtime
                .authority_filtered_native_sightings(now_nanos, NnMode::Referee)
                .is_empty()
        );
        let first_ema = runtime.neural_referee.hsv_killed_rate();
        assert!(first_ema > 0.0);
        let _ =
            runtime.authority_filtered_native_sightings(now_nanos + 20_000_000, NnMode::Referee);
        assert_eq!(runtime.neural_referee.hsv_killed_rate(), first_ema);
        let stale_now = now_nanos + (globals::NN_REF_STALE_MS * 1_000_000.0) as i64 + 1;
        assert!(
            !runtime
                .authority_filtered_native_sightings(stale_now, NnMode::Referee)
                .is_empty()
        );
    }

    #[test]
    fn primary_detector_only_targets_use_real_camera_projection() {
        let capture_nanos = 1_000_000_000;
        let now_nanos = capture_nanos + 100_000_000;
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        blank_front_frame(&mut runtime, capture_nanos);
        runtime
            .neural_referee
            .ingest_snapshot(
                &mut runtime.neural_stream,
                Some(neural_snapshot(
                    capture_nanos,
                    vec![neural_detection(capture_nanos, 300.0, 200.0)],
                )),
            )
            .unwrap();

        let filtered = runtime.authority_filtered_native_sightings(now_nanos, NnMode::Primary);
        assert_eq!(filtered.len(), 1);
        assert_eq!(filtered[0].label, "Pollen");
        assert_eq!(filtered[0].capture_time_nanos, capture_nanos);
        assert_eq!(filtered[0].contour_area, 1_600.0);
        assert!(filtered[0].distance_cm > 0.0);
        let expected_sigma = globals::WM_MEASUREMENT_SIGMA_CM + filtered[0].distance_cm * 0.03;
        assert!((filtered[0].position_sigma_cm - expected_sigma).abs() < 1e-12);
        let first_ghost_ema = runtime.neural_referee.ghost_rate();
        let _ =
            runtime.authority_filtered_native_sightings(now_nanos + 20_000_000, NnMode::Primary);
        assert_eq!(runtime.neural_referee.ghost_rate(), first_ghost_ema);
    }

    #[test]
    fn teleop_initializes_starts_and_emits_batched_drive_commands() {
        let mut engine = create_op_mode("BioBuzz TeleOp").unwrap();
        let first = Batch::parse(&engine.update(&input().finish()).unwrap()).unwrap();
        assert_eq!(
            first.get_double_for_test("loader.power"),
            Some(globals::LOADER_RETRACT_POWER)
        );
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
    fn runtime_forwards_camera_frames_and_rejects_negative_dimensions() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        let rgba = vec![0; 640 * 480 * 4];
        runtime
            .frame("front", 640, 480, 640 * 4, 1_000_000_000, &rgba)
            .unwrap();
        assert_eq!(runtime.vision.front_capture_timestamp(), 1_000_000_000);
        assert!(
            runtime
                .frame("front", -1, 480, 640 * 4, 2_000_000_000, &rgba)
                .is_err()
        );
    }

    #[test]
    fn runtime_routes_front_and_up_to_independent_blackbox_grabbers() {
        let base = std::env::temp_dir().join(format!(
            "biobuzz-runtime-frame-routing-{}-{}",
            std::process::id(),
            crate::blackbox::monotonic_nanos()
        ));
        let black_box = std::sync::Arc::new(blackbox::BlackBox::new());
        assert!(black_box.start(&base, "routing"));
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        runtime.front_frame_grabber = FrameGrabProcessor::with_black_box(
            "FRONT",
            std::sync::Arc::clone(&black_box),
            Box::new(JpegFrameEncoder::new()),
        );
        runtime.up_frame_grabber = FrameGrabProcessor::with_black_box(
            "UP",
            std::sync::Arc::clone(&black_box),
            Box::new(JpegFrameEncoder::new()),
        );
        let rgba = [1, 2, 3, 4];
        assert!(
            runtime
                .blackbox_frame_grabber("FRONT")
                .expect("FRONT route")
                .process_rgba(1, 1, 4, 1_000, &rgba)
                .expect("valid FRONT frame")
        );
        assert!(
            runtime
                .blackbox_frame_grabber("high")
                .expect("UP alias route")
                .process_rgba(1, 1, 4, 1_000, &rgba)
                .expect("valid UP frame")
        );
        assert!(
            !runtime
                .blackbox_frame_grabber("ground")
                .expect("FRONT alias route")
                .process_rgba(1, 1, 4, 1_000, &rgba)
                .expect("duplicate FRONT frame")
        );
        assert!(runtime.blackbox_frame_grabber("unknown").is_none());
        drop(runtime);
        black_box.stop();
        let _ = std::fs::remove_dir_all(base);
    }

    #[test]
    fn stale_future_and_negative_sightings_are_not_actionable() {
        let mut sighting = Sighting {
            capture_time_nanos: 400_000_000,
            ..Sighting::default()
        };
        assert!(!sighting_is_fresh(&sighting, 1_000_000_000));
        sighting.capture_time_nanos = 1_001_000_000;
        assert!(!sighting_is_fresh(&sighting, 1_000_000_000));
        sighting.capture_time_nanos = -1;
        assert!(!sighting_is_fresh(&sighting, 1_000_000_000));
        sighting.capture_time_nanos = 0;
        assert!(sighting_is_fresh(&sighting, 1_000_000_000));
        sighting.capture_time_nanos = 900_000_000;
        assert!(sighting_is_fresh(&sighting, 1_000_000_000));
    }

    #[test]
    fn neural_stream_persists_across_batches_without_refreshing_older_captures() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        let detection = "Pollen\u{1f}0.8\u{1f}10\u{1f}20\u{1f}30\u{1f}40\u{1f}900000000";
        let timing = "900000000\u{1f}12.5\u{1f}320\u{1f}320";
        let mut first = input();
        first.add("nnDetection", detection);
        first.add("nnTiming", timing);
        runtime
            .run(&Batch::parse(&first.finish()).unwrap())
            .unwrap();
        assert_eq!(
            runtime.neural_referee.latest_capture_nanos(),
            Some(900_000_000)
        );
        assert_eq!(runtime.neural_referee.latest().len(), 1);

        let mut duplicate = input();
        duplicate.add_i64("now", 1_020_000_000);
        duplicate.add("nnDetection", detection);
        duplicate.add("nnTiming", timing);
        runtime
            .run(&Batch::parse(&duplicate.finish()).unwrap())
            .unwrap();
        assert_eq!(
            runtime.neural_referee.latest_capture_nanos(),
            Some(900_000_000)
        );
        assert_eq!(runtime.neural_referee.inference_ms(), 12.5);

        let mut older = input();
        older.add_i64("now", 1_040_000_000);
        older.add("nnTiming", "800000000\u{1f}99\u{1f}320\u{1f}320");
        runtime
            .run(&Batch::parse(&older.finish()).unwrap())
            .unwrap();
        assert_eq!(
            runtime.neural_referee.latest_capture_nanos(),
            Some(900_000_000)
        );
        assert_eq!(runtime.neural_referee.inference_ms(), 12.5);

        let mut newer_empty = input();
        newer_empty.add_i64("now", 1_120_000_000);
        newer_empty.add("nnTiming", "1100000000\u{1f}8\u{1f}320\u{1f}320");
        runtime
            .run(&Batch::parse(&newer_empty.finish()).unwrap())
            .unwrap();
        assert_eq!(
            runtime.neural_referee.latest_capture_nanos(),
            Some(1_100_000_000)
        );
        assert!(runtime.neural_referee.latest().is_empty());
        assert_eq!(runtime.neural_referee.inference_ms(), 8.0);
    }

    #[test]
    fn repeated_april_tag_records_drive_alliance_filtered_hive_targeting() {
        let cluster = [
            "up",
            "-1",
            "cluster",
            "900000000",
            "",
            "",
            "",
            "true",
            "100",
            "5",
            "-5",
            "0",
            "0",
            "1",
            "2",
            "3",
            "RED SCORING",
            "80",
        ]
        .join("\u{1f}");
        let wrong_alliance = [
            "up",
            "38",
            "single",
            "900000000",
            "400",
            "224",
            "",
            "true",
            "50",
            "0",
            "0",
            "0",
            "0",
            "1",
            "2",
            "3",
            "",
            "",
        ]
        .join("\u{1f}");
        let mut builder = BatchBuilder::new();
        builder.add("aprilTag", &wrong_alliance);
        builder.add("aprilTag", &cluster);
        let batch = Batch::parse(&builder.finish()).unwrap();
        let target = hive_target(&batch, 1_000_000_000, globals::TeamColor::Red)
            .unwrap()
            .unwrap();
        assert_eq!(target.tag_id, -1);
        assert_eq!(target.label, "RED SCORING");
        assert_eq!(target.distance_cm, 100.0);
        assert_eq!(target.percent_cluster_found, 80);
        assert!(
            hive_target(&batch, 1_400_000_001, globals::TeamColor::Red)
                .unwrap()
                .is_none()
        );
        let blue_target = hive_target(&batch, 1_000_000_000, globals::TeamColor::Blue)
            .unwrap()
            .unwrap();
        assert_eq!(blue_target.tag_id, 38);
        assert_eq!(blue_target.label, "Tag 38");
    }

    #[test]
    fn intake_power_uses_open_loop_output_without_legacy_rpm() {
        for power in [-2.0, -0.6, 0.0, 1.0, 2.0] {
            let encoded = Commands {
                intake_power: power,
                ..Commands::default()
            }
            .encode()
            .unwrap();
            let output = Batch::parse(&encoded).unwrap();
            assert_eq!(output.get_f64("intake.power").unwrap(), Some(power));
            assert_eq!(output.get_f64("intake.rpm").unwrap(), None);
        }
    }

    #[test]
    fn imu_reset_flag_is_encoded_for_the_java_adapter() {
        let encoded = Commands {
            reset_imu_yaw: true,
            ..Commands::default()
        }
        .encode()
        .unwrap();
        let output = Batch::parse(&encoded).unwrap();
        assert_eq!(output.get_bool("resetImuYaw").unwrap(), Some(true));
    }

    #[test]
    fn stopping_zeroes_motion_and_actuators() {
        let _blackbox_guard = BLACKBOX_TEST_LOCK
            .lock()
            .unwrap_or_else(|error| error.into_inner());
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
        for key in [
            "drive.fl",
            "drive.bl",
            "drive.br",
            "drive.fr",
            "fly.leftRpm",
            "intake.power",
        ] {
            assert_eq!(output.get_f64(key).unwrap(), Some(0.0), "{key}");
        }
        assert_eq!(output.get_bool("done").unwrap(), Some(true));
        assert_eq!(
            output.get_f64("loader.power").unwrap(),
            Some(globals::LOADER_STOP_POWER)
        );
    }

    #[test]
    fn localization_attaches_and_updates_the_visual_pose_corrector() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        assert!(
            runtime
                .drive
                .as_ref()
                .is_some_and(|drive| drive.vision_correction_enabled)
        );
        let snapshot = runtime
            .visual_corrector
            .as_ref()
            .and_then(VisualPoseCorrector::latest_snapshot)
            .expect("localization update should publish a corrector snapshot");
        assert_eq!(snapshot.timestamp_nanos, 1_000_000_000);
        let drive_pose = runtime.drive.as_ref().unwrap().pose();
        assert_eq!(runtime.vision.robot_pose(), Some(drive_pose));
    }

    #[test]
    fn drive_loss_clears_vision_pose_and_drive_recreation_refreshes_it() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        assert!(runtime.vision.robot_pose().is_some());

        // No encoder records: this exercises drive loss on the path that would
        // otherwise hold the last localization without calling update_localization.
        let mut lost = BatchBuilder::new();
        lost.add_i64("now", 1_020_000_000);
        lost.add_bool("hw.drive", false);
        runtime.run(&Batch::parse(&lost.finish()).unwrap()).unwrap();
        assert!(runtime.drive.is_none());
        assert_eq!(runtime.vision.robot_pose(), None);

        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        let drive_pose = runtime.drive.as_ref().unwrap().pose();
        assert_eq!(runtime.vision.robot_pose(), Some(drive_pose));
    }

    #[test]
    fn drive_loss_cancels_action_and_recovery_recreates_localization() {
        let mut runtime = Runtime::new(Mode::Autonomous(BioBuzzAutonomous::new()));
        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        runtime
            .apply(
                ModeOutput::Autonomous(AutoOutput {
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
                }),
                None,
                12.0,
                1_010_000_000,
            )
            .unwrap();
        assert!(runtime.action.is_some());

        let mut lost = BatchBuilder::new();
        lost.add_i64("now", 1_020_000_000);
        lost.add_bool("hw.drive", false);
        runtime.run(&Batch::parse(&lost.finish()).unwrap()).unwrap();
        assert!(runtime.action.is_none());
        assert!(runtime.drive.is_none());

        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        assert!(runtime.drive.is_some());
        assert!(runtime.action.is_none());
    }

    #[test]
    fn missing_encoder_reads_hold_the_last_pose_instead_of_integrating_zero() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        let mut moved = input();
        for wheel in ["fl", "bl", "br", "fr"] {
            moved.add_i64(&format!("enc.{wheel}"), 1_000);
        }
        moved.add_i64("now", 1_020_000_000);
        runtime
            .run(&Batch::parse(&moved.finish()).unwrap())
            .unwrap();
        let expected = runtime.drive.as_ref().unwrap().pose();

        let mut missing = BatchBuilder::new();
        missing.add_i64("now", 1_040_000_000);
        missing.add_bool("hw.drive", true);
        missing.add_bool("hw.imu", true);
        missing.add_f64("imu.yaw", 0.0).unwrap();
        missing.add_f64("imu.pitch", 0.0).unwrap();
        missing.add_f64("imu.roll", 0.0).unwrap();
        runtime
            .run(&Batch::parse(&missing.finish()).unwrap())
            .unwrap();
        assert_eq!(runtime.drive.as_ref().unwrap().pose(), expected);

        let mut recovered = input();
        for wheel in ["fl", "bl", "br", "fr"] {
            recovered.add_i64(&format!("enc.{wheel}"), 1_000);
        }
        recovered.add_i64("now", 1_060_000_000);
        runtime
            .run(&Batch::parse(&recovered.finish()).unwrap())
            .unwrap();
        assert_eq!(runtime.drive.as_ref().unwrap().pose(), expected);
    }

    #[test]
    fn shot_model_records_initialize_the_persistent_production_predictor() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        assert!(!runtime.shot.inner.predictor.is_available());
        let mut model = input();
        model.add("shotModel.mean", "0\u{1f}0\u{1f}0");
        model.add("shotModel.std", "1\u{1f}1\u{1f}1");
        model.add("shotModel.neuron", "0\u{1f}0\u{1f}0\u{1f}0\u{1f}1");
        model.add("shotModel.b2", "0");
        runtime
            .run(&Batch::parse(&model.finish()).unwrap())
            .unwrap();
        assert!(runtime.shot.inner.predictor.is_available());
        assert_eq!(
            runtime.shot.inner.predictor.p_hit(100.0, 5_000.0, 12.0),
            Some(0.5)
        );

        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        assert!(runtime.shot.inner.predictor.is_available());
    }

    #[test]
    fn missing_voltage_uses_a_finite_feedforward_fallback() {
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        assert_eq!(runtime.last_battery_volts, 12.0);
        let mut valid = input();
        valid.add_f64("battery.volts", 11.7).unwrap();
        runtime
            .run(&Batch::parse(&valid.finish()).unwrap())
            .unwrap();
        runtime
            .run(&Batch::parse(&input().finish()).unwrap())
            .unwrap();
        assert_eq!(runtime.last_battery_volts, 11.7);
    }

    #[test]
    fn dead_wheel_localization_does_not_require_drive_encoder_reads() {
        let mut input = BatchBuilder::new();
        input.add_bool("hw.drive", true);
        input.add_bool("hw.imu", true);
        input.add_bool("hw.deadWheels", true);
        input.add_f64("imu.yaw", 0.0).unwrap();
        input.add_f64("imu.pitch", 0.0).unwrap();
        input.add_f64("imu.roll", 0.0).unwrap();
        for wheel in ["par0", "par1", "perp"] {
            input.add_i64(&format!("dw.{wheel}"), 0);
            input.add_i64(&format!("dwv.{wheel}"), 0);
        }
        let batch = Batch::parse(&input.finish()).unwrap();
        let probe = hardware(&batch).unwrap();
        assert!(matches!(
            localizer_input(&batch, &probe, 1_000_000_000).unwrap(),
            Some(LocalizerInput::DeadWheel(_))
        ));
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
            trajectory: TrajectoryCommand::Start(crate::opmodes::autonomous::ParkTrajectory {
                start: crate::opmodes::autonomous::RobotPose::default(),
                target_x_in: 12.0,
                target_y_in: 0.0,
                constant_heading_rad: 0.0,
            }),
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
        assert_eq!(
            actual.last_measured_velocity,
            expected.last_measured_velocity
        );
        assert_eq!(runtime.vision.robot_pose(), Some(actual.pose()));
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
                .apply(
                    ModeOutput::Autonomous(ordinary.clone()),
                    None,
                    12.0,
                    1_500_000_000,
                )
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
        let _blackbox_guard = BLACKBOX_TEST_LOCK
            .lock()
            .unwrap_or_else(|error| error.into_inner());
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
    fn teleop_debug_capture_persists_build_inputs_outputs_and_timing() {
        let _blackbox_guard = BLACKBOX_TEST_LOCK
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        let base = std::env::temp_dir().join(format!(
            "biobuzz-runtime-debug-snapshot-{}-{}",
            std::process::id(),
            crate::blackbox::monotonic_nanos()
        ));
        let mut runtime = Runtime::new(Mode::TeleOp(BioBuzzTeleOp::new()));
        let mut initialize = input();
        initialize.add("blackbox.dir", &base.to_string_lossy());
        initialize.add_i64("timing.loopNanos", 10_000_000);
        runtime.update(&initialize.finish()).unwrap();

        let mut capture = input();
        capture.add_bool("started", true);
        capture.add_i64("now", 1_020_000_000);
        capture.add_bool("g1.dpadDown", true);
        capture.add("build.version", "0.1.0");
        capture.add("build.commit", "0123456789abcdef");
        capture.add("build.branch", "debug-test");
        capture.add_bool("build.dirty", true);
        capture.add("build.time", "2026-12-15T00:00:00Z");
        capture.add("device.drive.fl", "frontleft | port 0");
        capture.add("adapterError", "first error");
        capture.add("adapterError", "second error");
        capture.add_i64("timing.loopNanos", 20_000_000);
        let output = Batch::parse(&runtime.update(&capture.finish()).unwrap()).unwrap();
        let code = output
            .get_all("telemetry")
            .into_iter()
            .find_map(|line| line.strip_prefix("Debug hash\u{1f}"))
            .expect("debug hash telemetry")
            .to_owned();
        assert_eq!(code.len(), 10, "{code}");
        assert!(!code.starts_with("SAVE FAILED"), "{code}");
        let session = blackbox::global().session_dir().expect("active session");

        let mut stop = input();
        stop.add_bool("started", true);
        stop.add_bool("stop", true);
        stop.add_i64("now", 1_040_000_000);
        runtime.update(&stop.finish()).unwrap();
        let report = std::fs::read_to_string(session.join(format!("debug-{code}.json")))
            .expect("debug report");
        assert!(report.contains("\"commit\":\"0123456789abcdef\""));
        assert!(report.contains("\"label\":\"0.1.0+0123456-dirty\""));
        assert!(report.contains("frontleft | port 0"));
        assert!(report.contains("\"adapterError\":[\"first error\",\"second error\"]"));
        assert!(report.contains("\"motorOrder\":\"FL,BL,BR,FR\""));
        assert!(report.contains("\"p95Ms\""));
        assert!(report.contains("\"stateLog\""));
        let history = std::fs::read_to_string(session.join("state.jsonl")).unwrap();
        assert!(history.contains(&format!("\"debugHash\":\"{code}\"")));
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
