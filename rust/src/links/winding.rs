// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChLinkRSDA::SaveInternalState` and `LoadInternalState`.
use super::Link;
use crate::{chrono_io::checkpoint::RotSpring, physics::Body};
use std::f64::consts::PI;

impl Link {
    /// The full turns and the angle without them (rad) of the last tracked pose.
    pub fn winding(&self) -> RotSpring {
        RotSpring {
            turns: self.turns,
            last_angle: self.last_angle,
        }
    }

    /// This link with the winding of [Self::winding]. None for an angle outside -π..=π, for more turns than the
    /// C++ `int` holds and for a winding without a finite torque at the pose of `bodies`.
    pub fn with_winding(mut self, winding: RotSpring, bodies: &[Body]) -> Option<Self> {
        i32::try_from(winding.turns).ok()?;
        if !(-PI..=PI).contains(&winding.last_angle) {
            return None;
        }
        (self.turns, self.last_angle) = (winding.turns, winding.last_angle);
        self.loads(bodies)?;
        Some(self)
    }
}
