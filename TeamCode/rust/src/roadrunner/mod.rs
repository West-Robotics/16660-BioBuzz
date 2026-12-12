//! BioBuzz's Road Runner 1.0 subset in pure standard-library Rust.
//!
//! The crate owns SE(2)/dual-number math, mecanum and three-pod kinematics,
//! overflow-corrected localizers, straight constant-heading trajectories, time
//! turns, sequential actions, drawing, telemetry, and recorder messages. FTC
//! SDK hardware access is deliberately outside this module: adapters provide
//! [`LocalizerInput`] and [`ActionFrame`], then apply [`MotorPower`] and replay
//! dashboard/recorder outputs.

pub mod drawing;
pub mod geometry;
pub mod kinematics;
pub mod localizer;
pub mod mecanum_drive;
pub mod messages;
pub mod visual_pose_corrector;

pub use drawing::*;
pub use geometry::*;
pub use kinematics::*;
pub use localizer::*;
pub use mecanum_drive::*;
pub use messages::*;
pub use visual_pose_corrector::*;
