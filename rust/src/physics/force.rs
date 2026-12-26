//! `ChForce` (ChForce.h): a force or a torque on a body, of a magnitude times a modulation along a direction plus
//! three component laws, at a point that three laws move; and the force list of `ChBody` (`AddForce`,
//! `RemoveForce`, `RemoveAllForces`, `SearchForce`, `GetForces`, `UpdateForces`).
//!
//! [ForceSetup] holds what does not depend on time and computes `ChForce::UpdateState` from the values of the seven
//! laws: the one implementation that the forces of a [System] and the forces read from a Chrono archive
//! (rust/src/chrono_archive/force.rs) use. The forces of a system act in each step at the state and time of the
//! start of the step, as the C++ evaluates them in the update before the solve. Forces in N, torques in N m,
//! points in m.
use super::{object::ObjectInfo, Body, System};
use crate::{
    loads::Modulation,
    math::{Quat, Vec3},
};

/// Most forces that one system holds.
pub const MAX_FORCES: usize = 16_384;

/// `ChForce::ForceType`: a force at the application point (FORCE, the default) or a torque (TORQUE).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ForceType {
    #[default]
    Force,
    Torque,
}

/// `ChForce::ReferenceFrame`: the frame of the rest position of the application point, BODY (the default) or WORLD.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ReferenceFrame {
    #[default]
    Body,
    World,
}

/// `ChForce::AlignmentFrame`: the frame in which the direction and the component laws are fixed, BODY_DIR (the
/// default) or WORLD_DIR.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AlignmentFrame {
    #[default]
    BodyDir,
    WorldDir,
}

/// The parts of a `ChForce` that do not depend on time: mode, frames, rest position of the point (`restpos`, in
/// the reference frame), unit direction (`vreldir` in body axes for BODY_DIR, `vdir` in world axes for WORLD_DIR)
/// and magnitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ForceSetup {
    pub mode: ForceType,
    pub frame: ReferenceFrame,
    pub align: AlignmentFrame,
    pub rest: Vec3,
    pub direction: Vec3,
    pub magnitude: f64,
}

impl Default for ForceSetup {
    fn default() -> Self {
        Self {
            mode: ForceType::Force,
            frame: ReferenceFrame::Body,
            align: AlignmentFrame::BodyDir,
            rest: Vec3::ZERO,
            direction: Vec3::X,
            magnitude: 0.,
        }
    }
}

/// The state that `ChForce::UpdateState` computes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ForceState {
    /// `GetApplicationPointRel` (body coordinates) and `GetApplicationPointAbs` (world coordinates).
    pub point_rel: Vec3,
    pub point_abs: Vec3,
    /// `GetDirRel` (body axes) and `GetDirAbs` (world axes).
    pub dir_rel: Vec3,
    pub dir_abs: Vec3,
    /// `GetTotalForceAbs` (world axes) and `GetTotalForceRel` (body axes): the force, or the torque of TORQUE.
    pub total_abs: Vec3,
    pub total_rel: Vec3,
    /// `GetBodyForceTorque`: the force on the center of mass in world axes and the torque in body axes.
    pub body_force: Vec3,
    pub body_torque: Vec3,
    /// `GetQf`: the generalized force on the position (3) and the quaternion (4) of the body.
    pub qf: [f64; 7],
}

/// `Glᵀ v` for the quaternion `q` (ChGlMatrix34 transposed times a vector).
fn gl_transpose(q: Quat, v: Vec3) -> [f64; 4] {
    let [e0, e1, e2, e3] = [q.w, q.x, q.y, q.z].map(|e| 2. * e);
    [
        -e1 * v.x - e2 * v.y - e3 * v.z,
        e0 * v.x - e3 * v.y + e2 * v.z,
        e3 * v.x + e0 * v.y - e1 * v.z,
        -e2 * v.x + e1 * v.y + e0 * v.z,
    ]
}

impl ForceSetup {
    /// `ChForce::UpdateState` for a body whose center of mass is at `position` with rotation `q`, with the values of
    /// the laws move_x, move_y, move_z, f_x, f_y, f_z and the modulation, in this order. None when a result is not
    /// finite.
    pub fn evaluate(&self, position: Vec3, q: Quat, laws: [f64; 7]) -> Option<ForceState> {
        let [mx, my, mz, x, y, z, scale] = laws;
        let inv = q.conjugate();
        let point = self.rest + Vec3::new(mx, my, mz);
        let (point_rel, point_abs) = match self.frame {
            ReferenceFrame::World => (inv.rotate(point - position), point),
            ReferenceFrame::Body => (point, position + q.rotate(point)),
        };
        let components = Vec3::new(x, y, z);
        let (dir_rel, dir_abs, extra) = match self.align {
            AlignmentFrame::WorldDir => (inv.rotate(self.direction), self.direction, components),
            AlignmentFrame::BodyDir => (
                self.direction,
                q.rotate(self.direction),
                q.rotate(components),
            ),
        };
        let total_abs = dir_abs * (self.magnitude * scale) + extra;
        let total_rel = inv.rotate(total_abs);
        let (body_force, body_torque, qf) = match self.mode {
            ForceType::Force => {
                let torque = point_rel.cross(total_rel);
                let r = gl_transpose(q, total_rel.cross(point_rel));
                (
                    total_abs,
                    torque,
                    [
                        total_abs.x,
                        total_abs.y,
                        total_abs.z,
                        -r[0],
                        -r[1],
                        -r[2],
                        -r[3],
                    ],
                )
            }
            ForceType::Torque => {
                let r = gl_transpose(q, total_rel);
                (Vec3::ZERO, total_rel, [0., 0., 0., r[0], r[1], r[2], r[3]])
            }
        };
        let state = ForceState {
            point_rel,
            point_abs,
            dir_rel,
            dir_abs,
            total_abs,
            total_rel,
            body_force,
            body_torque,
            qf,
        };
        (point_abs.is_finite()
            && point_rel.is_finite()
            && total_abs.is_finite()
            && body_torque.is_finite()
            && qf.iter().all(|v| v.is_finite()))
        .then_some(state)
    }
}

/// A `ChForce` of a [System]: identity, body, setup, the seven laws and the state of the last update.
#[derive(Debug)]
pub struct Force {
    info: ObjectInfo,
    body: usize,
    setup: ForceSetup,
    laws: [Modulation; 7],
    state: ForceState,
}

impl Clone for Force {
    /// A state snapshot keeps the identity of the force, as the bodies of a cloned system keep theirs.
    fn clone(&self) -> Self {
        Self {
            info: self.info.snapshot(),
            ..*self
        }
    }
}

impl Default for Force {
    fn default() -> Self {
        Self::new()
    }
}

impl Force {
    /// `ChForce()`: a FORCE with BODY frames, rest point at the body center, direction x, magnitude 0, the modulation
    /// constant 1 and the other laws constant 0.
    pub fn new() -> Self {
        let mut laws = [Modulation::Constant(0.); 7];
        laws[6] = Modulation::Constant(1.);
        Self {
            info: ObjectInfo::new(),
            body: 0,
            setup: ForceSetup::default(),
            laws,
            state: ForceState {
                dir_rel: Vec3::X,
                dir_abs: Vec3::X,
                ..ForceState::default()
            },
        }
    }

    /// `ChObj` identity: name, tag and identifier.
    pub fn info(&self) -> &ObjectInfo {
        &self.info
    }

    /// `ChObj::SetName`. False for a name longer than [super::object::MAX_NAME].
    pub fn set_name(&mut self, name: &str) -> bool {
        self.info.set_name(name)
    }

    /// `ChForce::GetBody`: the index of the body.
    pub fn body(&self) -> usize {
        self.body
    }

    /// The parts that do not depend on time.
    pub fn setup(&self) -> ForceSetup {
        self.setup
    }

    /// `ChForce::GetMode`.
    pub fn mode(&self) -> ForceType {
        self.setup.mode
    }

    /// `ChForce::SetMode`.
    pub fn set_mode(&mut self, mode: ForceType) {
        self.setup.mode = mode;
    }

    /// `ChForce::GetAlignment`.
    pub fn alignment(&self) -> AlignmentFrame {
        self.setup.align
    }

    /// `ChForce::SetAlignment`: the stored direction keeps its numbers in the new frame, as the C++ keeps vdir and
    /// vreldir, which the next update maps.
    pub fn set_alignment(&mut self, align: AlignmentFrame) {
        self.setup.direction = match align {
            AlignmentFrame::BodyDir => self.state.dir_rel,
            AlignmentFrame::WorldDir => self.state.dir_abs,
        };
        self.setup.align = align;
    }

    /// `ChForce::GetFrame`.
    pub fn frame(&self) -> ReferenceFrame {
        self.setup.frame
    }

    /// `ChForce::GetForceMagnitude`.
    pub fn magnitude(&self) -> f64 {
        self.setup.magnitude
    }

    /// `ChForce::GetMagnitudeModulation`, `GetForceModulationX`, `Y`, `Z` and `GetApplicationPointModulationX`,
    /// `Y`, `Z`: the laws move_x, move_y, move_z, f_x, f_y, f_z and the modulation, in this order.
    pub fn laws(&self) -> [Modulation; 7] {
        self.laws
    }

    /// `ChForce::SetApplicationPointModulationX` (index 0), `Y` (1), `Z` (2), `SetForceModulationX` (3), `Y` (4),
    /// `Z` (5) and `SetMagnitudeModulation` (6). False for another index or a law with a parameter that is not
    /// finite.
    pub fn set_law(&mut self, index: usize, law: Modulation) -> bool {
        let Some(slot) = self.laws.get_mut(index).filter(|_| law.is_finite()) else {
            return false;
        };
        *slot = law;
        true
    }

    /// The state of the last update: points, directions, total force, body force and torque and `GetQf`.
    pub fn state(&self) -> ForceState {
        self.state
    }

    fn values(&self, time: f64) -> Option<[f64; 7]> {
        let mut out = [0.; 7];
        for (o, law) in out.iter_mut().zip(&self.laws) {
            *o = law.value(time)?;
        }
        Some(out)
    }

    /// `ChForce::Update`: the state for `body` at the time. False with the force unchanged when a value is not
    /// finite.
    pub fn update(&mut self, body: &Body, time: f64) -> bool {
        let Some(state) = self
            .values(time)
            .and_then(|laws| self.setup.evaluate(body.position, body.orientation, laws))
        else {
            return false;
        };
        self.state = state;
        true
    }

    /// The rest position for a point given in body (`point_rel`) or world coordinates, as SetApplicationPointRel and
    /// SetApplicationPointAbs compute it at the time: the displacement of the laws is taken off.
    fn rest_for(&self, body: &Body, point: Vec3, world: bool, time: f64) -> Option<Vec3> {
        let (rel, abs) = if world {
            (
                body.orientation.conjugate().rotate(point - body.position),
                point,
            )
        } else {
            (point, body.position + body.orientation.rotate(point))
        };
        let [mx, my, mz, ..] = self.values(time)?;
        let displace = Vec3::new(mx, my, mz);
        let rest = match self.setup.frame {
            ReferenceFrame::World => abs - displace,
            ReferenceFrame::Body => rel - displace,
        };
        rest.is_finite().then_some(rest)
    }
}

impl System {
    /// `ChBody::AddForce`: attach `force` to body `body`, update it at the current time and return its index in the
    /// system. None, with the system unchanged, for a missing body, a force whose state is not finite or a system
    /// that holds [MAX_FORCES] forces.
    pub fn add_force(&mut self, body: usize, mut force: Force) -> Option<usize> {
        let b = self.body(body)?;
        if self.forces.len() >= MAX_FORCES
            || !self.names_fit(0, force.info.name().len())
            || !force.update(b, self.time)
        {
            return None;
        }
        force.body = body;
        self.forces.push(Some(force));
        // ChBody::AddForce marks the system out of date.
        self.force_update();
        Some(self.forces.len() - 1)
    }

    /// Force `id`, or None for a missing or removed force.
    pub fn force(&self, id: usize) -> Option<&Force> {
        self.forces.get(id)?.as_ref()
    }

    /// Change force `id` through `edit` (name, mode, alignment, magnitude, laws), then update it at the current
    /// time. False, with the force unchanged, for a missing force or a state that is not finite.
    pub fn edit_force(&mut self, id: usize, edit: impl FnOnce(&mut Force)) -> bool {
        let Some(Some(force)) = self.forces.get(id) else {
            return false;
        };
        let Some(body) = self.bodies.get(force.body) else {
            return false;
        };
        let mut trial = force.clone();
        edit(&mut trial);
        trial.body = force.body;
        let names = (force.info.name().len(), trial.info.name().len());
        if !self.names_fit(names.0, names.1) || !trial.update(body, self.time) {
            return false;
        }
        self.forces[id] = Some(trial);
        true
    }

    fn edit_force_with_body(
        &mut self,
        id: usize,
        edit: impl FnOnce(&mut Force, &Body, f64) -> Option<()>,
    ) -> bool {
        let time = self.time;
        let Some(Some(force)) = self.forces.get(id) else {
            return false;
        };
        let Some(body) = self.bodies.get(force.body) else {
            return false;
        };
        let mut trial = force.clone();
        if edit(&mut trial, body, time).is_none() || !trial.update(body, time) {
            return false;
        }
        self.forces[id] = Some(trial);
        true
    }

    /// `ChForce::SetApplicationPointAbs` (`world`) and `SetApplicationPointRel`: the point of force `id`, in world or
    /// body coordinates; the rest position takes off the displacement of the laws at the current time. False with
    /// the force unchanged for a missing force or a point that is not finite.
    pub fn set_force_point(&mut self, id: usize, point: Vec3, world: bool) -> bool {
        self.edit_force_with_body(id, |f, body, time| {
            f.setup.rest = f.rest_for(body, point, world, time)?;
            Some(())
        })
    }

    /// `ChForce::SetFrame`: the frame of the rest position of force `id`; the rest position is computed again from
    /// the current absolute point, as SetFrame calls SetApplicationPointAbs. False for a missing force.
    pub fn set_force_frame(&mut self, id: usize, frame: ReferenceFrame) -> bool {
        self.edit_force_with_body(id, |f, body, time| {
            let point = f.state.point_abs;
            f.setup.frame = frame;
            f.setup.rest = f.rest_for(body, point, true, time)?;
            Some(())
        })
    }

    /// `ChForce::SetDirAbs` (`world`) and `SetDirRel`: the direction of force `id`, normalized; it is stored in the
    /// frame of the alignment. False with the force unchanged for a missing force or a direction without length.
    pub fn set_force_direction(&mut self, id: usize, direction: Vec3, world: bool) -> bool {
        self.edit_force_with_body(id, |f, body, _| {
            let norm = direction.norm();
            if !direction.is_finite() || norm < f64::MIN_POSITIVE {
                return None;
            }
            let unit = direction * (1. / norm);
            let (rel, abs) = if world {
                (body.orientation.conjugate().rotate(unit), unit)
            } else {
                (unit, body.orientation.rotate(unit))
            };
            f.setup.direction = match f.setup.align {
                AlignmentFrame::BodyDir => rel,
                AlignmentFrame::WorldDir => abs,
            };
            Some(())
        })
    }

    /// `ChForce::SetForceMagnitude` of force `id`. False with the force unchanged for a missing force or a value that
    /// is not finite.
    pub fn set_force_magnitude(&mut self, id: usize, magnitude: f64) -> bool {
        magnitude.is_finite() && self.edit_force(id, |f| f.setup.magnitude = magnitude)
    }

    /// `ChForce::SetBody`: move force `id` to body `body` and update it there. False for a missing force or body.
    pub fn set_force_body(&mut self, id: usize, body: usize) -> bool {
        let Some(b) = self.body(body) else {
            return false;
        };
        let Some(Some(force)) = self.forces.get(id) else {
            return false;
        };
        let mut trial = force.clone();
        if !trial.update(b, self.time) {
            return false;
        }
        trial.body = body;
        self.forces[id] = Some(trial);
        true
    }

    /// `ChBody::RemoveForce`: the index stays reserved; the system is out of date. False for a missing or removed
    /// force.
    pub fn remove_force(&mut self, id: usize) -> bool {
        match self.forces.get_mut(id) {
            Some(slot @ Some(_)) => {
                *slot = None;
                self.force_update();
                true
            }
            _ => false,
        }
    }

    /// `ChBody::RemoveAllForces`: remove the forces of body `body` and return their number.
    pub fn remove_all_forces(&mut self, body: usize) -> usize {
        let mut count = 0;
        for slot in &mut self.forces {
            if slot.as_ref().is_some_and(|f| f.body == body) {
                *slot = None;
                count += 1;
            }
        }
        self.force_update();
        count
    }

    /// `ChBody::GetForces`: the indices of the forces of body `body`, in the order they were added.
    pub fn body_forces(&self, body: usize) -> Vec<usize> {
        (0..self.forces.len())
            .filter(|&i| self.force(i).is_some_and(|f| f.body == body))
            .collect()
    }

    /// `ChBody::SearchForce`: the first force of body `body` with this name.
    pub fn search_force(&self, body: usize, name: &str) -> Option<usize> {
        (0..self.forces.len()).find(|&i| {
            self.force(i)
                .is_some_and(|f| f.body == body && f.info.name() == name)
        })
    }

    /// `ChBody::UpdateForces`: update every force at the time and the current body state. False, with no force
    /// changed, when a state is not finite.
    pub fn update_forces(&mut self, time: f64) -> bool {
        let Some(next) = self.next_forces(&self.bodies, time) else {
            return false;
        };
        self.forces = next;
        true
    }

    /// Update the forces of body `body` to the time for its state `state`. False, with no force changed, when one is not
    /// finite.
    pub(super) fn update_body_forces(&mut self, state: &Body, body: usize, time: f64) -> bool {
        let mut next = self.forces.clone();
        let mut own = next.iter_mut().flatten().filter(|f| f.body == body);
        let ok = own.all(|f| f.update(state, time));
        if ok {
            self.forces = next;
        }
        ok
    }

    /// The forces at the time for the body states `bodies`. None when a state is not finite.
    pub(super) fn next_forces(&self, bodies: &[Body], time: f64) -> Option<Vec<Option<Force>>> {
        let mut next = self.forces.clone();
        for force in next.iter_mut().flatten() {
            force.update(bodies.get(force.body)?, time).then_some(())?;
        }
        Some(next)
    }

    /// The body force and torque of each force, in the order of the forces.
    pub(super) fn force_sums(&self) -> Vec<(usize, Vec3, Vec3)> {
        sums(&self.forces)
    }

    /// The sums that a step of the default timestepper applies: the forces at the state and time of its start, as
    /// `ChBody::UpdateForces` sums them before the solve (`ChBody::IntLoadResidual_F`), or those of the last update
    /// with [super::CompiledQuirks::cached_weight]. None when a force is not finite.
    pub(super) fn start_forces(&self) -> Option<Vec<(usize, Vec3, Vec3)>> {
        if let Some(sums) = self.cached_force_sums() {
            return Some(sums);
        }
        Some(sums(&self.next_forces(&self.bodies, self.time)?))
    }
}

fn sums(forces: &[Option<Force>]) -> Vec<(usize, Vec3, Vec3)> {
    let live = forces.iter().flatten();
    live.map(|f| (f.body, f.state.body_force, f.state.body_torque))
        .collect()
}

/// Add force sums (force in world axes, torque in body axes) to the one-step loads of the bodies.
pub(super) fn apply_sums(bodies: &mut [Body], sums: Vec<(usize, Vec3, Vec3)>) {
    for (index, force, torque) in sums {
        if let Some(body) = bodies.get_mut(index) {
            let world = body.orientation.rotate(torque);
            body.apply_force(force);
            body.apply_torque(world);
        }
    }
}
