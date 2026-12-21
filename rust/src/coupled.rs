//! Shaft-to-body constraints following ChShaftBodyRotation and ChShaftBodyTranslation.
//! These constrain velocities. They do not align axes or correct position drift.
use crate::{
    math::Vec3,
    physics::{Body, System},
    shaft::{checkpoint::Train, Error, Shaft},
    solver::Constraint,
};

mod checkpoint;
mod gearbox;
pub use gearbox::{GearboxPower, GearboxState};
mod row;
mod shaft_body;
pub use shaft_body::{ShaftBodyReaction, ShaftBodyState};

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
    /// Two shafts mounted in a rigid housing. With no output axis this uses
    /// ChShaftsGearbox. Supplying both local axes selects ChShaftsGearboxAngled.
    /// The signed ratio is speed B / speed A with the housing fixed.
    Gearbox {
        a: usize,
        b: usize,
        body: usize,
        ratio: f64,
        axis: Vec3,
        output_axis: Option<Vec3>,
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
    /// Last solved force or torque on each shaft. Gearboxes store the
    /// constraint multiplier (negative output torque).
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

    fn edit(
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
            || (matches!(trial, Coupling::Gearbox { .. })
                && self
                    .reactions
                    .get(id)
                    .is_some_and(|&r| trial.gearbox_torques(r).is_none()))
        {
            return false;
        }
        *link = trial;
        true
    }

    /// Torque on shaft A, torque on shaft B, and housing torque in body
    /// coordinates. Returns None for unsolved links and other coupling types.
    pub fn gearbox_reactions(&self, id: usize) -> Option<(f64, f64, Vec3)> {
        self.links
            .get(id)?
            .gearbox_torques(*self.reactions.get(id)?)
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
            scales: Vec::new(),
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
    scales: Vec<f64>,
}

impl ShaftRows<'_> {
    pub(crate) fn append(
        &mut self,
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
            let (row, scale) = link.row(bodies, self.shafts, offset).ok_or(())?;
            constraints.push(row);
            self.scales.push(scale);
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
        for ((&link, &scale), row) in self.links.iter().zip(&self.scales).zip(rest) {
            let reaction = (row.lambda / dt) / scale;
            if !reaction.is_finite()
                || (row.lambda != 0. && reaction == 0. && scale != 1.)
                || (matches!(link, Coupling::Gearbox { .. })
                    && link.gearbox_torques(reaction).is_none())
            {
                return Err(());
            }
            self.reactions.push(reaction);
        }
        Ok(())
    }
}
