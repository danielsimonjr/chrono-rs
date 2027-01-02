//! Shaft-to-body constraints following ChShaftBodyRotation and ChShaftBodyTranslation.
//! These constrain velocities. They do not align axes or correct position drift.
use crate::{
    math::Vec3,
    physics::{Body, StepFailure, System},
    shaft::{checkpoint::Train, Error, Shaft},
    solver::Constraint,
};

mod checkpoint;
mod driveline;
pub use driveline::{Driveline, DrivelineShaft, Guide, InnerShaft, Spindle};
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
    /// One inner shaft of a driveline motor. [Couplings::add_rotation_driveline] and
    /// [Couplings::add_linear_driveline] add the complete motor.
    Driveline(DrivelineShaft),
}

impl Coupling {
    fn valid(self, world: &System, train: &Train) -> bool {
        let (bodies, shafts) = (world.bodies(), &train.shafts);
        let placed = match self {
            Self::Driveline(inner) => inner.bias(bodies, shafts, 1., 1.).is_some(),
            _ => true,
        };
        placed && self.row(bodies, shafts, 6 * bodies.len()).is_some()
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
    /// [System::step_failure] of `world` names the cause of a constraint failure.
    pub fn step(&mut self, world: &mut System, train: &mut Train, dt: f64) -> Result<(), Error> {
        self.step_impl(world, train, dt, false, &[])
    }

    /// Advance with the last shaft and housing reactions as warm guesses for
    /// Chrono PSOR or projected Jacobi. The incoming timestep converts forces
    /// to impulses. Keep link order stable. Other rigid rows start cold.
    /// At least one shaft-to-body link is required. Automatic transmissions
    /// and direct linear clutch rows have no persistent VI multiplier here.
    pub fn step_warm(
        &mut self,
        world: &mut System,
        train: &mut Train,
        dt: f64,
    ) -> Result<(), Error> {
        use crate::{joints::Solver, solver::SolveError};
        if self.links.is_empty()
            || !matches!(world.joint_solver, Solver::ChronoPsor | Solver::PJacobi)
        {
            return Err(Error::Solve(SolveError::InvalidSettings));
        }
        if !train.transmissions.is_empty() {
            return Err(Error::InvalidTransmission(0));
        }
        self.step_impl(world, train, dt, true, &[])
    }

    pub(crate) fn step_impl(
        &mut self,
        world: &mut System,
        train: &mut Train,
        dt: f64,
        warm: bool,
        held: &[(usize, f64)],
    ) -> Result<(), Error> {
        // The shaft integrator can still reject an overflowing angle or a
        // freewheel history update after rigid integration has succeeded.
        world.step_failure = None;
        let mut trial = world.clone();
        let mut reactions = Vec::with_capacity(self.links.len());
        let result = if self.links.is_empty() {
            trial
                .step(dt)
                .map_err(Error::World)
                .and_then(|()| train.step(dt))
        } else {
            // The callbacks of the system see the coupled step as one of its own.
            let mut failure = None;
            let stepped = trial.with_step_hooks(|world| {
                let driver = Driver {
                    held,
                    world,
                    links: &self.links,
                    reactions: &mut reactions,
                    previous: warm.then(|| (train.reactions.clone(), self.reactions.as_slice())),
                    housings: train.transmissions.iter().map(|t| t.shafts[2]).collect(),
                    user_links: train.links.len(),
                };
                train.step_with(dt, Some(driver)).map_err(|error| {
                    failure = Some(error);
                    crate::physics::Error::InvalidStep
                })
            });
            stepped.map_err(|error| failure.unwrap_or(Error::World(error)))
        };
        // The failed copy goes away. Its cause stays with the caller.
        world.step_failure = trial.step_failure;
        result?;
        *world = trial;
        self.reactions = reactions;
        Ok(())
    }
}

pub(crate) struct Driver<'a> {
    pub(crate) held: &'a [(usize, f64)],
    world: &'a mut System,
    links: &'a [Coupling],
    reactions: &'a mut Vec<f64>,
    previous: Option<(Vec<f64>, &'a [f64])>,
    /// The housing shafts of the transmissions, whose rows follow the `user_links` of the train.
    housings: Vec<usize>,
    user_links: usize,
}

impl Driver<'_> {
    pub(crate) fn tracked_momentum(&self) -> bool {
        self.world.full_marker_rows()
    }

    /// The solver works on the rows of Chrono as they are: a scaled row changes its steps and its stopping test.
    pub(crate) fn raw_rows(&self) -> bool {
        use crate::joints::Solver;
        matches!(
            self.world.joint_solver,
            Solver::ChronoPsor | Solver::PJacobi | Solver::ChronoBb
        )
    }

    pub(crate) fn warm_start(&self) -> bool {
        self.previous.is_some()
    }

    pub(crate) fn solve(
        self,
        shafts: &[Shaft],
        inverse: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        active: &[(usize, f64)],
        dt: f64,
    ) -> Result<Vec<f64>, Error> {
        let normalize = !self.raw_rows();
        // ChAutomaticTransmissionShafts gives its ChShaftsGearbox the chassis as truss, not the transmission block that
        // turns with the chassis. Both agree for a converged solution only.
        let mut carried = Vec::new();
        for (row, _) in active
            .iter()
            .enumerate()
            .filter(|(_, (link, _))| *link >= self.user_links)
        {
            let housing = rows.get(row).and_then(|r| r.jacobian().last().copied());
            if let Some((shaft, _)) = housing.filter(|(shaft, _)| self.housings.contains(shaft)) {
                let body = self.links.iter().find_map(|link| match *link {
                    Coupling::Rotation {
                        shaft: block,
                        body,
                        axis,
                    } if block == shaft => Some((row, body, axis)),
                    _ => None,
                });
                carried.extend(body);
            }
        }
        let previous = self.previous.map(|(shaft_reactions, coupling_reactions)| {
            crate::shaft::seed_rows(rows, active, &shaft_reactions, dt);
            coupling_reactions
        });
        let mut extra = ShaftRows {
            normalize,
            previous,
            dt,
            shafts,
            inverse,
            free,
            rows,
            links: self.links,
            reactions: self.reactions,
            velocity: Vec::new(),
            scales: Vec::new(),
            carried,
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
    normalize: bool,
    previous: Option<&'a [f64]>,
    dt: f64,
    /// Rows whose last entry is a shaft that turns with a body about an axis: (row, body, axis).
    carried: Vec<(usize, usize, Vec3)>,
}

impl ShaftRows<'_> {
    pub(crate) fn warm_start(&self) -> bool {
        self.previous.is_some()
    }

    /// `speed` limits the position recovery of the driveline motors.
    pub(crate) fn append(
        &mut self,
        bodies: &[Body],
        speed: f64,
        inv: &mut Vec<f64>,
        free: &mut Vec<f64>,
        constraints: &mut Vec<Constraint>,
    ) -> Result<(), StepFailure> {
        let offset = free.len();
        inv.extend_from_slice(self.inverse);
        free.extend_from_slice(self.free);
        for (index, rigid) in self.rows.iter().enumerate() {
            let mut row = rigid.shifted(offset);
            if let Some(&(_, body, axis)) = self.carried.iter().find(|c| c.0 == index) {
                let carrier = bodies.get(body).zip(row::unit(axis));
                let (carrier, axis) = carrier.ok_or(StepFailure::Coupling(index))?;
                row.move_last_entry(|v| match carrier.fixed {
                    true => Vec::new(),
                    false => row::components(6 * body + 3, axis * v).to_vec(),
                });
            }
            constraints.push(row);
        }
        for (index, link) in self.links.iter().enumerate() {
            let (mut row, scale) = link
                .row_scaled(bodies, self.shafts, offset, self.normalize)
                .ok_or(StepFailure::Coupling(index))?;
            if let Coupling::Driveline(inner) = *link {
                row.bias = inner
                    .bias(bodies, self.shafts, self.dt, speed)
                    .ok_or(StepFailure::Coupling(index))?;
            }
            // Undo the reaction conversion in finish, including the
            // normalization of the currently mounted gearbox Jacobian.
            if let Some(reaction) = self.previous.and_then(|v| v.get(index)) {
                row.lambda = reaction * self.dt * scale;
            }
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
    ) -> Result<(), StepFailure> {
        self.velocity.extend_from_slice(velocity);
        let (rows, rest) = constraints.split_at(self.rows.len());
        for (row, solved) in self.rows.iter_mut().zip(rows) {
            row.lambda = solved.lambda;
        }
        for (index, ((&link, &scale), row)) in
            self.links.iter().zip(&self.scales).zip(rest).enumerate()
        {
            let reaction = (row.lambda / dt) / scale;
            if !reaction.is_finite()
                || (row.lambda != 0. && reaction == 0. && scale != 1.)
                || (matches!(link, Coupling::Gearbox { .. })
                    && link.gearbox_torques(reaction).is_none())
            {
                return Err(StepFailure::Coupling(index));
            }
            self.reactions.push(reaction);
        }
        Ok(())
    }
}
