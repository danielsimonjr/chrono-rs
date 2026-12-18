//! Shaft-to-body constraints following ChShaftBodyRotation and ChShaftBodyTranslation.
//! These constrain velocities. They do not align axes or correct position drift.
use crate::{
    math::Vec3,
    physics::{Body, System},
    shaft::{checkpoint::Train, Error, Shaft},
    solver::Constraint,
};

mod checkpoint;
mod row;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Coupling {
    /// Match angular speed about a body-local axis.
    Rotation {
        shaft: usize,
        body: usize,
        axis: Vec3,
    },
    /// Match the velocity of a body-local point along a body-local axis.
    /// Use linear units (kg, m, m/s, N) for this shaft's state and load.
    Translation {
        shaft: usize,
        body: usize,
        axis: Vec3,
        point: Vec3,
    },
}

impl Coupling {
    fn valid(self, world: &System, train: &Train) -> bool {
        self.row(world.bodies(), &train.shafts, 6 * world.bodies().len())
            .is_some()
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Couplings {
    pub links: Vec<Coupling>,
    /// Signed torque or force on each shaft at the last successful step.
    pub reactions: Vec<f64>,
}

impl Couplings {
    pub fn add(&mut self, link: Coupling, world: &System, train: &Train) -> Option<usize> {
        if !link.valid(world, train) {
            return None;
        }
        let id = self.links.len();
        self.links.push(link);
        Some(id)
    }

    /// Advance both systems atomically, including any rigid contact constraints.
    pub fn step(&mut self, world: &mut System, train: &mut Train, dt: f64) -> Result<(), Error> {
        // The shaft integrator can still reject an overflowing angle or a
        // freewheel history update after rigid integration has succeeded.
        let mut trial = world.clone();
        let mut reactions = Vec::with_capacity(self.links.len());
        if self.links.is_empty() {
            trial.step(dt).map_err(Error::World)?;
            train.step(dt)?;
        } else {
            train.step_with(
                dt,
                Some(Driver {
                    world: &mut trial,
                    links: &self.links,
                    reactions: &mut reactions,
                }),
            )?;
        }
        *world = trial;
        self.reactions = reactions;
        Ok(())
    }
}

pub(crate) struct Driver<'a> {
    world: &'a mut System,
    links: &'a [Coupling],
    reactions: &'a mut Vec<f64>,
}

impl Driver<'_> {
    pub(crate) fn solve(
        self,
        shafts: &[Shaft],
        inverse: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        dt: f64,
    ) -> Result<Vec<f64>, Error> {
        let mut extra = ShaftRows {
            shafts,
            inverse,
            free,
            rows,
            links: self.links,
            reactions: self.reactions,
            velocity: Vec::new(),
        };
        self.world
            .step_inner(dt, |_| {}, Some(&mut extra))
            .map_err(Error::World)?;
        Ok(extra.velocity)
    }
}

// DOF order is bodies then shafts. Row order is rigid joints, shaft links,
// shaft-to-body constraints, then Coulomb triples.
pub(crate) struct ShaftRows<'a> {
    shafts: &'a [Shaft],
    inverse: &'a [f64],
    free: &'a [f64],
    rows: &'a mut [Constraint],
    links: &'a [Coupling],
    reactions: &'a mut Vec<f64>,
    velocity: Vec<f64>,
}

impl ShaftRows<'_> {
    pub(crate) fn append(
        &self,
        bodies: &[Body],
        inv: &mut Vec<f64>,
        free: &mut Vec<f64>,
        constraints: &mut Vec<Constraint>,
    ) -> Result<(), ()> {
        let offset = free.len();
        inv.extend_from_slice(self.inverse);
        free.extend_from_slice(self.free);
        constraints.extend(self.rows.iter().map(|r| r.shifted(offset)));
        for link in self.links {
            constraints.push(link.row(bodies, self.shafts, offset).ok_or(())?);
        }
        Ok(())
    }

    pub(crate) fn finish(
        &mut self,
        velocity: &[f64],
        constraints: &[Constraint],
        dt: f64,
    ) -> Result<(), ()> {
        self.velocity.extend_from_slice(velocity);
        let (rows, rest) = constraints.split_at(self.rows.len());
        for (row, solved) in self.rows.iter_mut().zip(rows) {
            row.lambda = solved.lambda;
        }
        for row in &rest[..self.links.len()] {
            let reaction = row.lambda / dt;
            if !reaction.is_finite() {
                return Err(());
            }
            self.reactions.push(reaction);
        }
        Ok(())
    }
}
