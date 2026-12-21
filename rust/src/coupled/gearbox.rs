//! Live transmission controls and diagnostics for ChShaftsGearbox and ChShaftsGearboxAngled.
use super::{row::unit, Coupling, Couplings, System, Train, Vec3};

/// Instantaneous powers in W. A satisfied constraint has input = output + housing.
/// This excludes energy lost during a discontinuous shift.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GearboxPower {
    /// Power drawn from the input shaft.
    pub input: f64,
    /// Power supplied to the output shaft.
    pub output: f64,
    /// Power supplied to the housing by its reaction torque.
    pub housing: f64,
}

/// Directions and angular velocity are expressed in the housing frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GearboxState {
    pub a: usize,
    pub b: usize,
    pub body: usize,
    pub ratio: f64,
    pub axis: Vec3,
    /// None for a coaxial gearbox, which uses a distinct Chrono sign convention.
    pub output_axis: Option<Vec3>,
    pub speeds: [f64; 2],
    pub spin: Vec3,
    /// Velocity constraint violation in rad/s.
    pub residual: f64,
    /// Uses the last multiplier with the current geometry. Read immediately
    /// after stepping, before editing parameters. None before the first solve.
    pub power: Option<GearboxPower>,
}

impl Coupling {
    /// Initial Chrono ratio for the specified shafts and local directions.
    /// Use Couplings::add to validate and register the link.
    pub fn gearbox(a: usize, b: usize, body: usize, axis: Vec3, output_axis: Option<Vec3>) -> Self {
        Self::Gearbox {
            a,
            b,
            body,
            ratio: if output_axis.is_some() { 1. } else { 0.5 },
            axis,
            output_axis,
        }
    }
}

impl Couplings {
    fn edit_gearbox(
        &mut self,
        id: usize,
        world: &System,
        train: &Train,
        edit: impl FnOnce(&mut Coupling) -> bool,
    ) -> bool {
        let Some(link) = self.links.get_mut(id) else {
            return false;
        };
        let mut trial = *link;
        if !edit(&mut trial)
            || !trial.valid(world, train)
            || self
                .reactions
                .get(id)
                .is_some_and(|&r| trial.gearbox_torques(r).is_none())
        {
            return false;
        }
        *link = trial;
        true
    }

    /// Change the signed, nonzero speed ratio for the next step without
    /// changing either shaft angle or speed. Retains the last multiplier.
    pub fn set_gearbox_ratio(
        &mut self,
        id: usize,
        ratio: f64,
        world: &System,
        train: &Train,
    ) -> bool {
        self.edit_gearbox(id, world, train, |link| {
            let Coupling::Gearbox { ratio: value, .. } = link else {
                return false;
            };
            *value = ratio;
            true
        })
    }

    /// Normalize a new local direction. Set output only for the second
    /// direction of an angled gearbox. Retains the last multiplier.
    pub fn set_gearbox_axis(
        &mut self,
        id: usize,
        direction: Vec3,
        output: bool,
        world: &System,
        train: &Train,
    ) -> bool {
        let Some(direction) = unit(direction) else {
            return false;
        };
        self.edit_gearbox(id, world, train, |link| {
            let Coupling::Gearbox {
                axis, output_axis, ..
            } = link
            else {
                return false;
            };
            if output {
                let Some(axis) = output_axis else {
                    return false;
                };
                *axis = direction;
            } else {
                *axis = direction;
            }
            true
        })
    }

    pub fn gearbox_state(&self, id: usize, world: &System, train: &Train) -> Option<GearboxState> {
        let link = *self.links.get(id)?;
        let Coupling::Gearbox {
            a,
            b,
            body,
            ratio,
            axis,
            output_axis,
        } = link
        else {
            return None;
        };
        let truss = world.body(body)?;
        let spin = if truss.fixed {
            Vec3::ZERO
        } else {
            let q = truss.orientation;
            if !q.is_finite() || q.norm() < f64::MIN_POSITIVE {
                return None;
            }
            q.normalized().conjugate().rotate(truss.angular_velocity)
        };
        let speed = |i: usize| {
            let shaft = train.shafts.get(i)?;
            Some(if train.shaft_active(i)? {
                shaft.speed
            } else {
                0.
            })
        };
        let speeds = [speed(a)?, speed(b)?];
        let residual = ratio * speeds[0] - speeds[1] + link.gearbox_torques(1.)?.2.dot(spin);
        if !residual.is_finite() {
            return None;
        }
        let power = if let Some(&r) = self.reactions.get(id) {
            let (ta, tb, th) = link.gearbox_torques(r)?;
            let input = -ta * speeds[0];
            let output = tb * speeds[1];
            let housing = th.dot(spin);
            if !(input.is_finite() && output.is_finite() && housing.is_finite()) {
                return None;
            }
            Some(GearboxPower {
                input,
                output,
                housing,
            })
        } else {
            None
        };
        Some(GearboxState {
            a,
            b,
            body,
            ratio,
            axis: unit(axis)?,
            output_axis: output_axis.map(Vec3::normalized),
            speeds,
            spin,
            residual,
            power,
        })
    }
}
