//! What the vehicle classes of chrono_models/vehicle print about their suspensions: `GetSpringForce`,
//! `GetShockForce` and their companions, and the parts of `DebugLog`.
use super::{Axle, WheeledVehicle};
use crate::{
    axle::{NamedViolation, TsdaQuery},
    physics::System,
};

/// One block of `ChWheeledVehicle::LogConstraintViolations`.
#[derive(Clone, Debug, PartialEq)]
pub struct ViolationBlock {
    pub part: LoggedPart,
    pub violations: Vec<NamedViolation>,
}

/// The heading of a [ViolationBlock].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoggedPart {
    /// Suspension of axle `axle`, side 0 (left) or 1 (right).
    Suspension { axle: usize, side: usize },
    /// Steering subsystem.
    Steering { index: usize },
}

impl WheeledVehicle {
    /// The suspension of an axle from 0 (front), `ChWheeledVehicle::GetSuspension`.
    pub fn suspension(&self, axle: usize) -> Option<&Axle> {
        self.axles().nth(axle)
    }

    /// `GetSpringForce`, `GetSpringLength` and `GetSpringDeformation(axle, side)` of the vehicle classes, side 0 (left)
    /// or 1 (right), at the current poses. Several classes cast an axle to the suspension class of another one
    /// (Sedan_Vehicle.cpp:130, BMW_E90_Vehicle.cpp:159, G500_Vehicle.cpp:138, CityBus_Vehicle.cpp:138), which is
    /// undefined; this reads each axle through its own template. None for an axle or side out of range or an axle
    /// without a spring.
    pub fn spring_query(&self, world: &System, axle: usize, side: usize) -> Option<TsdaQuery> {
        self.suspension(axle)?.spring_query(world, side)
    }

    /// `GetShockForce`, `GetShockLength` and `GetShockVelocity(axle, side)`, as [Self::spring_query]. None for an axle
    /// without a shock, where Gator_Vehicle.cpp:141 reads a single wishbone that is not there.
    pub fn shock_query(&self, world: &System, axle: usize, side: usize) -> Option<TsdaQuery> {
        self.suspension(axle)?.shock_query(world, side)
    }

    /// `ChWheeledVehicle::LogConstraintViolations`, the part of `DebugLog(OUT_CONSTRAINTS)`: the joints of each
    /// suspension, left and right, then those of each steering. `DebugLog(OUT_SPRINGS)` and `DebugLog(OUT_SHOCKS)` print
    /// [Self::spring_query] and [Self::shock_query] of every wheel.
    pub fn constraint_violations(&self, world: &System) -> Option<Vec<ViolationBlock>> {
        let mut blocks = Vec::new();
        for axle in 0..self.axle_count() {
            for side in 0..2 {
                blocks.push(ViolationBlock {
                    part: LoggedPart::Suspension { axle, side },
                    violations: self.suspension(axle)?.constraint_violations(world, side)?,
                });
            }
        }
        for (index, steering) in self.steerings().enumerate() {
            blocks.push(ViolationBlock {
                part: LoggedPart::Steering { index },
                violations: steering.constraint_violations(world)?,
            });
        }
        Some(blocks)
    }
}
