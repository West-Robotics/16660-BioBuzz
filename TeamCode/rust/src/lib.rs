#![forbid(unsafe_op_in_unsafe_fn)]

#[cfg(feature = "android")]
mod android;
pub mod autonomy;
pub mod ball_physics;
pub mod ball_track_filter;
pub mod batch;
pub mod blackbox;
pub mod control_frame;
pub mod cpu_profiler;
pub mod debug;
pub mod debug_snapshot;
pub mod diagnostic_runtime;
pub mod driveconfig;
pub mod drivetrain_spec;
pub mod engine;
pub mod globals;
pub mod hardware;
pub mod hive_scoring;
pub mod hopper_inventory;
pub mod motors;
pub mod neural;
pub mod odometry;
pub mod opmodes;
pub mod pre_flight_check;
pub mod rate_gate;
pub mod roadrunner;
pub mod rolling_deceleration_calibrator;
pub mod runtime;
pub mod safe_format;
pub mod self_play_behaviors;
pub mod telemetry_text;
pub mod terminal_pickup_controller;
pub mod vision;
pub mod vision_guidance;
