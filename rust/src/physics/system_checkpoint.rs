// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChCheckpoint::Save(ChSystem*)` and `Load(ChSystem*)`: a [System] as the SYSTEM file of
//! [crate::chrono_io::checkpoint].
//!
//! The file has the layout and the numbers that ChCheckpointASCII writes, so that a C++ system with the same bodies and
//! links loads it, and this one loads the files of C++. C++ stores the derivatives of the quaternion of a body and
//! [Body] the angular velocity and acceleration in world axes, which rounding does not always allow to recover from the
//! derivatives. For such bodies one more line follows with the stored values; ChCheckpointASCII does not read it.
use super::{
    state::parent_acceleration, Body, Error as StateError, ImplicitStepper, LinkKind, System,
};
use crate::{
    archive::{Reader, Writer},
    chrono_checkpoint::BodyState,
    chrono_io::{
        checkpoint::{
            parse_block, read_whole, Checkpoint, Error, History, InternalState, RotSpring,
            SystemState, Type,
        },
        checkpoint_block::{CheckpointError, CheckpointReader, CheckpointWriter},
    },
    joints::{self, DistanceSample, Joint, Mode, Rotation, RowMultipliers},
    math::{Quat, Vec3},
    mbd_matrix::gl,
    quaternion_rate::QuaternionRate,
    timestepper::Type as Timestepper,
};

type Done<T = ()> = Result<T, Error>;

/// The items of ChAssembly::linklist.
#[derive(Clone, Copy)]
enum Item {
    Joint,
    Spring,
    Torsion(usize),
}

fn state_error(_: StateError) -> Error {
    Error::Value
}

fn free(body: &Body) -> Body {
    let mut free = body.clone();
    free.fixed = false;
    free
}

/// The unit quaternion that ChBody stores, its first and its second derivative.
fn derivatives(body: &Body) -> Done<(BodyState, Quat)> {
    let mut body = free(body);
    if body.raw_quaternion().is_none() {
        body.orientation = body.orientation.normalized();
    }
    let state = BodyState::from_body(&body).ok_or(Error::Value)?;
    let second = match body.retained_qddot() {
        Some(second) => second,
        None => {
            let q = body.orientation;
            QuaternionRate::from_parent(q, body.angular_velocity, body.angular_acceleration)
                .ok_or(Error::Value)?
                .dt2()
        }
    };
    Ok((state, second))
}

/// `body` with the state of the file. A fixed body keeps its place and its velocity, which the file does not hold.
fn assign(body: &mut Body, state: &BodyState, second: Quat) -> Done {
    let (position, velocity) = (body.position, body.velocity);
    state.apply(body).ok_or(Error::Value)?;
    if body.fixed {
        (body.position, body.velocity) = (position, velocity);
    }
    body.angular_acceleration = parent_acceleration(body.orientation, second);
    body.scatter_qddot = Some(second);
    body.rate_along = None;
    body.validate().map_err(state_error)
}

/// The values of [Body] that [assign] cannot always recover.
fn exact(body: &Body) -> [Vec3; 3] {
    let q = body.orientation;
    [q.vector(), body.angular_velocity, body.angular_acceleration]
}

fn write_exact(body: &Body, block: &mut CheckpointWriter) -> Option<()> {
    block.write_quat(body.orientation)?;
    block.write_vec3(body.angular_velocity)?;
    block.write_vec3(body.angular_acceleration)?;
    let raw = free(body).rotation_state().is_some();
    block.write(f64::from(u8::from(raw)))?;
    block.write(f64::from(u8::from(body.retained_qddot().is_some())))
}

fn read_exact(body: &mut Body, block: &mut CheckpointReader) -> Result<(), CheckpointError> {
    let orientation = block.read_quat()?;
    let (spin, acceleration) = (block.read_vec3()?, block.read_vec3()?);
    let flags = [block.read()?, block.read()?];
    let near = |a: Vec3, b: Vec3| (a - b).norm() <= 1e-9 * (1. + b.norm());
    let turn = orientation.normalized().conjugate() * body.orientation;
    if flags.iter().any(|&f| f != 0. && f != 1.)
        || !near(turn.vector(), Vec3::ZERO)
        || !near(spin, body.angular_velocity)
        || !near(acceleration, body.angular_acceleration)
    {
        return Err(CheckpointError::Malformed);
    }
    body.orientation = orientation;
    body.angular_velocity = spin;
    body.angular_acceleration = acceleration;
    if flags[0] == 0. {
        body.rotation_state = None;
    }
    if flags[1] == 0. {
        body.scatter_qddot = None;
    }
    body.validate().map_err(|_| CheckpointError::Malformed)
}

/// Whether two bodies have the same state for the next step, to the bit.
fn same(a: &Body, b: &Body) -> bool {
    let bits = |v: &Body| {
        exact(v)
            .map(|v| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()])
            .as_flattened()
            .to_vec()
    };
    bits(a) == bits(b)
        && a.orientation.w.to_bits() == b.orientation.w.to_bits()
        && free(a).rotation_state() == free(b).rotation_state()
        && a.retained_qddot() == b.retained_qddot()
}

/// The internal step size (s) and success count of ChTimestepperImplicit, from the record of the stepper.
fn stepper_history(
    stepper: &ImplicitStepper,
    kind: Timestepper,
    set: Option<(f64, usize)>,
) -> Option<((f64, usize), ImplicitStepper)> {
    const TAG: [u8; 4] = *b"STEP";
    let mut record = Writer::new(TAG);
    stepper.write(&mut record)?;
    let bytes = record.finish();
    let mut r = Reader::new(&bytes, TAG)?;
    let mut w = Writer::new(TAG);
    for _ in 0..8 {
        w.f64(r.f64()?)?;
    }
    let mut history = (r.f64()?, 0);
    w.f64(set.map_or(history.0, |s| s.0))?;
    for _ in 0..4 {
        w.u8(r.u8()?)?;
    }
    for i in 0..12 {
        let mut n = r.usize()?;
        if i == 4 {
            history.1 = n;
            n = set.map_or(n, |s| s.1);
        }
        w.usize(n)?;
    }
    let bytes = w.finish();
    let stepper = ImplicitStepper::read(&mut Reader::new(&bytes, TAG)?, kind)?;
    Some((history, stepper))
}

/// The constraints of a joint class whose checkpoint is supported, as its GetNumConstraints counts them.
fn constraints(joint: &Joint) -> Option<usize> {
    Some(match joint {
        Joint::Distance { .. } | Joint::DistanceAt { .. } => 1,
        Joint::Anchored { rotation, .. } => match rotation {
            Rotation::Free | Rotation::LockSpherical { .. } => 3,
            Rotation::Universal { .. } | Rotation::UniversalMarkers { .. } => 4,
            Rotation::Hinge { .. } | Rotation::LockRevolute { .. } => 5,
            Rotation::Locked(_) | Rotation::LockFixed { .. } => 6,
        },
        Joint::Prismatic { .. } => 5,
        _ => return None,
    })
}

// A distance multiplier has the sign of the tension only for a maximum distance, as in System::state_gather_reactions.
fn signed(joint: &Joint, value: f64) -> f64 {
    match joint {
        Joint::Distance {
            mode: Mode::MaxDistance,
            ..
        }
        | Joint::DistanceAt {
            mode: Mode::MaxDistance,
            ..
        } => value,
        _ => -value,
    }
}

impl System {
    /// The first content without a place in the file, as `ChSystem::SupportsCheckpoint` refuses some items.
    fn checkpoint_obstacle(&self) -> Option<&'static str> {
        let live = |i: &usize| !self.removed_links.joints.contains(i);
        let joints = || (0..self.joints.len()).filter(live).map(|i| &self.joints[i]);
        [
            (joints().any(|j| constraints(j).is_none()), "Joint"),
            (self.sleeping, "Sleeping body"),
            (self.shafts.is_some(), "Shaft"),
            (self.mesh_count() != 0, "Finite element mesh"),
            (!self.hydraulics.is_empty(), "Hydraulic actuator"),
            (!self.wheels.is_empty(), "Wheel"),
            (self.scm.is_some(), "SCM terrain"),
            (!self.external_items().is_empty(), "External dynamics"),
            (!self.feeders.is_empty(), "Feeder"),
            (!self.custom_loads.is_empty(), "Custom load"),
            (
                self.bushings.iter().any(|b| b.yield_force.is_some()),
                "Plastic bushing",
            ),
            (
                self.compiled_quirks != super::CompiledQuirks::default(),
                "Compiled quirk",
            ),
            (
                self.bodies.iter().any(|b| !b.removed && b.sleep.asleep),
                "Sleeping body",
            ),
        ]
        .into_iter()
        .find_map(|(found, name)| found.then_some(name))
    }

    /// The links in the order they were added, as [Self::sleeping_links] visits them.
    fn checkpoint_links(&self) -> Vec<Item> {
        let removed = &self.removed_links;
        let joints = |range: std::ops::Range<usize>| {
            range
                .filter(|i| !removed.joints.contains(i))
                .map(|_| Item::Joint)
        };
        let mut items = Vec::new();
        let (mut joint, mut spring, mut torsion) = (0, 0, 0);
        for mark in &self.link_order {
            let until = mark.joints.min(self.joints.len()).max(joint);
            items.extend(joints(joint..until));
            joint = until;
            match mark.kind {
                LinkKind::Spring => {
                    items.extend((!removed.springs.contains(&spring)).then_some(Item::Spring));
                    spring += 1;
                }
                LinkKind::Torsion => {
                    let item =
                        (!removed.torsion.contains(&torsion)).then_some(Item::Torsion(torsion));
                    items.extend(item);
                    torsion += 1;
                }
                // A system with a mesh has no checkpoint, and the links of a removed mesh are gone.
                LinkKind::Mesh => {}
            }
        }
        items.extend(joints(joint..self.joints.len()));
        let left = (spring..self.springs.len()).filter(|i| !removed.springs.contains(i));
        items.extend(left.map(|_| Item::Spring));
        let left = (torsion..self.torsion.len()).filter(|i| !removed.torsion.contains(i));
        items.extend(left.map(Item::Torsion));
        items
    }

    /// The multipliers of the live joints in the order of the compiled constraints. A joint whose rows differ from the
    /// compiled ones (revolute, universal, prismatic, [Joint::spherical]) gives those of the last file, and zeros after
    /// a step.
    fn checkpoint_multipliers(&self) -> Vec<f64> {
        let live = |i: &usize| !self.removed_links.joints.contains(i);
        let mut out = Vec::new();
        for i in (0..self.joints.len()).filter(live) {
            let joint = &self.joints[i];
            let count = constraints(joint).unwrap_or(0);
            if matches!(joint, Joint::Distance { .. } | Joint::DistanceAt { .. }) {
                out.push(signed(joint, self.distance_reaction(i).unwrap_or(0.)));
            } else if let Some(r) = self
                .link_reaction(i)
                .filter(|r| r.multipliers.len() == count)
            {
                out.extend(&r.multipliers);
            } else if let Some(RowMultipliers::Compiled(values)) = self.multipliers.get(i) {
                out.extend(values);
            } else {
                out.resize(out.len() + count, 0.);
            }
        }
        out
    }

    fn live_bodies(&self) -> Vec<usize> {
        let live = |&i: &usize| !self.bodies[i].removed;
        (0..self.bodies.len()).filter(live).collect()
    }

    /// `ChCheckpoint::Save(ChSystem*)` and `WriteFile`: the text of the SYSTEM file with the time, the states and
    /// accelerations of the bodies that are not fixed, the quaternion derivatives of all bodies, the turns of the torsion
    /// links, the multipliers of the joints and the history of an implicit timestepper.
    ///
    /// Supported are bodies, springs, torsion links, body loads, elastic bushings, and the joints that are distance,
    /// ball, revolute, universal, fixed and prismatic; other content is refused with its name. As in C++, the
    /// file holds no contacts: [Self::checkpoint] keeps their history. The body loads and accumulators belong to the
    /// model.
    pub fn save_checkpoint(&self) -> Done<String> {
        if let Some(what) = self.checkpoint_obstacle() {
            return Err(Error::Unsupported(what.to_owned()));
        }
        let ids = self.live_bodies();
        let mut state = SystemState::default();
        let mut acceleration = Vec::new();
        let mut blocks = Vec::with_capacity(ids.len());
        let mut kept = Vec::new();
        for (index, &id) in ids.iter().enumerate() {
            let body = &self.bodies[id];
            let (motion, second) = derivatives(body)?;
            let (q, first) = (motion.orientation, motion.orientation_rate);
            if !body.fixed {
                let local = |rate: Quat| gl(q) * rate;
                state.x.extend(&motion.fields()[..7]);
                for (out, linear, angular) in [
                    (&mut state.v, body.velocity, local(first)),
                    (&mut acceleration, body.acceleration, local(second)),
                ] {
                    out.extend([linear.x, linear.y, linear.z]);
                    out.extend([angular.x, angular.y, angular.z]);
                }
            }
            blocks.push((first, second));
            let mut read = body.clone();
            assign(&mut read, &motion, second)?;
            if !same(&read, body) {
                kept.push(index);
            }
        }
        // ChLinkTSDA::IntStateGather: the states of an ODE are speeds, with zero positions.
        for (states, rates) in self.spring_ode_states().ok_or(Error::Value)? {
            state.x.resize(state.x.len() + states.len(), 0.);
            state.v.extend(states);
            acceleration.extend(rates);
        }
        let links = self.checkpoint_links();
        let mut items = CheckpointWriter::default();
        items
            .write_indexed_blocks(ids.len() + links.len(), |i, block| {
                if let Some(&(first, second)) = blocks.get(i) {
                    block.write_quat(first)?;
                    return block.write_quat(second);
                }
                if let Item::Torsion(id) = links[i - ids.len()] {
                    let winding = self.torsion[id].winding();
                    block.write_int(winding.turns)?;
                    block.write(winding.last_angle)?;
                }
                Some(())
            })
            .ok_or(Error::Value)?;
        // ChTimestepperEulerImplicitLinearized is a ChTimestepperImplicit too, whose step size stays at its first value.
        let history = match &self.implicit {
            Some(implicit) => {
                let read = stepper_history(implicit, self.timestepper, None);
                Some(read.ok_or(Error::Value)?.0)
            }
            None => (self.timestepper == Timestepper::EulerImplicitLinearized).then_some((1e6, 0)),
        };
        let mut stepper = CheckpointWriter::default();
        if let Some((h, successes)) = history {
            stepper.write(h).ok_or(Error::Value)?;
            stepper.write_int(successes as i64).ok_or(Error::Value)?;
        }
        state.internal = Some(InternalState {
            acceleration,
            items,
            history: Some(History {
                multipliers: self.checkpoint_multipliers(),
                timestepper: self.timestepper.id() as i64,
                stepper,
            }),
        });
        let mut file = Checkpoint::new(Type::System, false);
        file.set_time(self.time)?;
        file.save_state(&state)?;
        let mut text = file.write_file();
        if !kept.is_empty() {
            let mut line = CheckpointWriter::default();
            line.write_indexed_blocks(ids.len(), |i, block| match kept.binary_search(&i) {
                Ok(_) => write_exact(&self.bodies[ids[i]], block),
                Err(_) => Some(()),
            })
            .ok_or(Error::Value)?;
            text += &line.to_text();
            text.push('\n');
        }
        Ok(text)
    }

    /// `ReadFile` and `ChCheckpoint::Load(ChSystem*)` of the text of [Self::save_checkpoint] or of a file that C++ wrote, also in
    /// the two older layouts. The system must be the same model: the same bodies, joints and links in the same order, with
    /// the settings of the timestepper. The history of the timestepper is taken when the file has the type of this system.
    ///
    /// The next steps are then those of the saved system, to the bit; contacts are found again, without their history. A file that does not
    /// fit is refused and the system unchanged.
    pub fn load_checkpoint(&mut self, text: &str) -> Done {
        if let Some(what) = self.checkpoint_obstacle() {
            return Err(Error::Unsupported(what.to_owned()));
        }
        // The meshes of the loads can be large and no load of a file reads them: they stay out of the copy.
        let loads = std::mem::take(&mut self.link_loads);
        let mut next = self.clone();
        let result = next.read_checkpoint(text);
        if result.is_ok() {
            *self = next;
        }
        self.link_loads = loads;
        result
    }

    /// [Self::load_checkpoint] on a copy, which an error leaves half loaded.
    fn read_checkpoint(&mut self, text: &str) -> Done {
        let ids = self.live_bodies();
        let bodies = &self.bodies;
        let active: Vec<usize> = ids.iter().copied().filter(|&i| !bodies[i].fixed).collect();
        let mut file = Checkpoint::new(Type::System, false);
        file.read_file(text)?;
        let (nx, nv) = (7 * active.len(), 6 * active.len());
        let count: usize = self.springs.iter().map(super::SpringLink::num_states).sum();
        let mut state = file.load_state(nx + count, nv + count)?;
        if !super::nonnegative(file.time()) {
            return Err(Error::Value);
        }
        // The states of the ODEs follow the bodies.
        state.x.truncate(nx);
        let states = state.v.split_off(nv.min(state.v.len()));
        self.set_all_spring_states(&states).ok_or(Error::Value)?;
        if let Some(internal) = state.internal {
            self.time = file.time();
            let (x, v) = (state.x.as_chunks::<7>().0, state.v.as_chunks::<6>().0);
            let acceleration = internal.acceleration.as_chunks::<6>().0;
            for (((&id, x), v), a) in active.iter().zip(x).zip(v).zip(acceleration) {
                let body = &mut self.bodies[id];
                body.position = Vec3::new(x[0], x[1], x[2]);
                body.orientation = Quat::new(x[3], x[4], x[5], x[6]);
                body.velocity = Vec3::new(v[0], v[1], v[2]);
                body.acceleration = Vec3::new(a[0], a[1], a[2]);
            }
            self.read_items(&ids, internal.items, file.rest())?;
            if let Some(history) = internal.history {
                self.read_history(history)?;
            }
        } else {
            self.scatter_motion(&state.x, &state.v, file.time())
                .map_err(state_error)?;
        }
        if !(self.update_markers(self.time) && self.update_forces(self.time)) {
            return Err(Error::Value);
        }
        self.prismatic_reactions.clear();
        self.universal_reactions.clear();
        self.force_update();
        Ok(())
    }

    /// The blocks of the bodies and links, then the line with the values that they do not give back.
    fn read_items(&mut self, ids: &[usize], items: CheckpointWriter, rest: Option<&str>) -> Done {
        let links = self.checkpoint_links();
        let mut windings = Vec::new();
        let mut items = CheckpointReader::new(items.entries().to_vec());
        items.read_indexed_blocks(ids.len() + links.len(), |i, block| {
            if let Some(&id) = ids.get(i) {
                let (first, second) = (block.read_quat()?, block.read_quat()?);
                let body = &mut self.bodies[id];
                let motion = BodyState {
                    position: body.position,
                    // The orientation of the file, or that of a fixed body.
                    orientation: if body.fixed {
                        body.raw_quaternion()
                            .unwrap_or(body.orientation.normalized())
                    } else {
                        body.orientation
                    },
                    velocity: body.velocity,
                    orientation_rate: first,
                };
                return assign(body, &motion, second).map_err(|_| CheckpointError::Malformed);
            }
            if let Item::Torsion(id) = links[i - ids.len()] {
                let turns = read_whole(block, false)?;
                let last_angle = block.read()?;
                windings.push((id, RotSpring { turns, last_angle }));
            }
            Ok(())
        })?;
        items.check_at_end()?;
        let mut rest = rest.unwrap_or_default().lines();
        if let Some(line) = rest.next().filter(|l| !l.trim_ascii().is_empty()) {
            let mut line = parse_block(line, false)?;
            line.read_indexed_blocks(ids.len(), |i, block| {
                read_exact(&mut self.bodies[ids[i]], block)
            })?;
            line.check_at_end()?;
        }
        // This line is the last one.
        if rest.any(|l| !l.trim_ascii().is_empty()) {
            return Err(Error::Line);
        }
        for (id, winding) in windings {
            let link = self.torsion[id].with_winding(winding, &self.bodies);
            self.torsion[id] = link.ok_or(Error::Value)?;
        }
        Ok(())
    }

    fn read_history(&mut self, history: History) -> Done {
        self.edited_distance_output.clear();
        self.distance_reactions.clear();
        self.link_reactions.clear();
        self.multipliers = vec![Default::default(); self.joints.len()];
        let mut solved = self.solved_rows(&self.bodies, self.time).ok();
        let l = history.multipliers;
        let mut row = 0;
        for i in (0..self.joints.len()).filter(|i| !self.removed_links.joints.contains(i)) {
            let joint = self.joints[i];
            let count = constraints(&joint).unwrap_or(0);
            if l.len() < row + count {
                return Err(Error::Constraints);
            }
            if matches!(joint, Joint::Distance { .. } | Joint::DistanceAt { .. }) {
                let sample = DistanceSample::new(joint, &self.bodies, signed(&joint, l[row]));
                sample.loads().ok_or(Error::Value)?;
                self.distance_reactions.push((i, sample));
            } else {
                let own = l[row..row + count].to_vec();
                // The rows of a lock joint are the compiled ones, so its reaction follows from the file.
                let loads = solved.as_mut().and_then(|solved| {
                    let mut rows: Vec<_> = solved[i].drain(..).map(|(row, _)| row).collect();
                    (rows.len() == count)
                        .then(|| joints::link_reaction(joint, &mut rows, &own, &self.bodies))?
                });
                self.multipliers[i] = match loads {
                    Some(loads) => {
                        self.link_reactions.push((i, loads));
                        RowMultipliers::Step(own)
                    }
                    None => RowMultipliers::Compiled(own),
                };
            }
            row += count;
        }
        if l.len() != row {
            return Err(Error::Constraints);
        }
        if history.timestepper == self.timestepper.id() as i64 {
            let mut block = CheckpointReader::new(history.stepper.entries().to_vec());
            let linearized = self.timestepper == Timestepper::EulerImplicitLinearized;
            if self.implicit.is_some() || linearized {
                let (h, successes) = (block.read()?, read_whole(&mut block, false)?);
                let successes = usize::try_from(successes).map_err(|_| Error::Value)?;
                if let Some(stepper) = &mut self.implicit {
                    let loaded = stepper_history(stepper, self.timestepper, Some((h, successes)));
                    *stepper = loaded.ok_or(Error::Value)?.1;
                }
            }
            block.check_at_end()?;
        }
        Ok(())
    }
}
