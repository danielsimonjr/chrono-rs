// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Base classes of Chrono::Vehicle, from the headers directly in
//! `src/chrono_vehicle`: the object tags of `ChSubsysDefs.h`, the inertia
//! composition of `ChPart`, the world frame of `ChWorldFrame`, the default
//! queries of `ChTerrain`, the gear state machine of `ChTransmission` and the
//! kinematic queries of `ChChassis` and `ChVehicle`, and the input state of
//! `ChDriver`. [record] holds the names, output flags, visualization types
//! and component lists of the parts.
//!
//! The derived subsystems live in [crate::chassis], [crate::wheeled],
//! [crate::driveline], [crate::powertrain] and [crate::driver]. The enumerated
//! part tags are [crate::driveline::track::part_tag] and the collision flags
//! [crate::driveline::track::flag].
//!
//! Lengths are in m, masses in kg and inertias in kg m². Rotations are unit
//! quaternions or proper rotation matrices.

mod chassis;
mod clock;
mod driver;
mod part;
pub mod record;
mod tag;
mod terrain;
mod transmission;
mod world_frame;

pub use crate::driveline::track::part_tag;
pub use chassis::ChassisKinematics;
pub use clock::{next_vehicle_tag, StepClock};
pub use driver::{DriverCommands, LOG_HEADER};
pub use part::{transform_inertia_matrix, InertiaSum, PartInertia};
pub use tag::{
    collision_family, extract_part_tag, extract_vehicle_tag, generate_tag, output_information,
};
pub use terrain::{BaseTerrain, TerrainFunctors, DEFAULT_FRICTION};
pub use transmission::{
    GearBox, ShiftEvent, ShiftMode, TransmissionKind, MAX_FORWARD_GEARS, NEUTRAL_GEAR_RATIO,
};
pub use world_frame::WorldFrame;
