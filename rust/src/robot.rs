//! Robot models of `src/chrono_models/robot`.
pub mod actuation;
pub mod copter;
pub mod turtlebot;
pub use actuation::{ActuationError, Phase, RobotActuation};
