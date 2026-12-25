//! Robot models of `src/chrono_models/robot`.
pub mod actuation;
pub mod contact;
pub mod copter;
pub mod curiosity;
pub mod industrial;
pub(crate) mod mate;
pub(crate) mod motor;
pub mod part;
pub mod robosimian;
pub mod rover;
pub mod rover_parts;
pub(crate) mod rover_step;
pub mod shapes;
pub mod turtlebot;
pub mod viper;
pub use actuation::{ActuationError, Phase, RobotActuation};
