//! Native dynamics for archived rotation motors.

use super::{
    anchor::Anchor,
    auxref::CachedAcceleration,
    force::{Applied, Loads},
    functions::Functions,
    AngleMotor, Link, SystemSolver,
};
use crate::{
    coupled::Spindle,
    drive::Drive,
    joints::Joint,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3, Wrench},
    physics::{Body, System},
    vehicle_json::Object,
};
use std::collections::BTreeMap;

/// The live state supplies bodies and time. Preserve the original object
/// identities, functions and frames in an independent archive template.
#[derive(Clone, Debug)]
struct SaveState {
    source: Object,
    steps: u64,
    last_dt: Option<f64>,
    angles: Vec<f64>,
}

/// ChLinkMotorRotationTorque, whose spindle holds five rows or fewer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorqueMotorState {
    /// Angle of marker 1 relative to marker 2, in radians. For a free spindle, the Z component of the rotation vector.
    pub angle: f64,
    /// Relative angular speed about the Z axis of marker 1, in rad/s.
    pub speed: f64,
    /// Current torque command on body 1, in N m.
    pub torque: f64,
    /// GetReaction2 at the second marker in its local axes. This excludes
    /// the commanded couple and starts at zero on load.
    pub reaction: Wrench,
}

/// Contact-free rotors advanced with the archived solver settings.
#[derive(Clone, Debug)]
pub struct Simulation {
    system: System,
    pub(super) markers: Vec<super::marker::Marker>,
    pub(super) auxiliary: BTreeMap<usize, CachedAcceleration>,
    loads: Loads,
    applied: Vec<Applied>,
    anchors: Option<Vec<Anchor>>,
    drives: Vec<usize>,
    motor_slots: Vec<usize>,
    hinge_slots: Vec<usize>,
    slider_slots: Vec<usize>,
    spherical_slots: Vec<usize>,
    functions: Functions,
    commands: Vec<u32>,
    angle_drives: Vec<(usize, AngleMotor)>,
    recovery_speed: f64,
    torque_scales: Vec<f64>,
    archive: Option<SaveState>,
}

impl AngleMotor {
    // ChLinkMotorRotationAngle::Update adds a shadow frame on the first
    // marker. Keep the sign even when the target changes by a whole turn.
    fn residual(&self, bodies: &[Body], command: f64) -> Option<Quat> {
        let target = command + self.offset;
        if !target.is_finite() {
            return None;
        }
        let a = bodies[self.first].orientation * self.markers[0];
        let b = bodies[self.second].orientation * self.markers[1];
        let q = b.conjugate() * (a * Quat::from_axis_angle(Vec3::Z, -target));
        (q.x.abs() <= 1e-10 && q.y.abs() <= 1e-10).then_some(q)
    }

    // Along the common Z axis, Cq = q.w / 2 and Ct = -slope / 2.
    // Only C/dt is clamped. Reject the singular half-turn row.
    fn speed(q: Quat, slope: f64, dt: f64, recovery_speed: f64) -> Option<f64> {
        if q.w.abs() <= 1e-12 {
            return None;
        }
        let correction = (q.z / dt).clamp(-recovery_speed, recovery_speed);
        let speed = (slope - 2. * correction) / q.w;
        speed.is_finite().then_some(speed)
    }
}

impl Simulation {
    // Visit each constraint tree independently. A floating assembly can
    // translate and spin freely, so only spherical constraints are supported
    // there. Springs are loads and do not add edges to this graph.
    pub(super) fn check_rotors(bodies: &[Body], links: &[Link]) -> Option<()> {
        let mut neighbors = vec![Vec::new(); bodies.len()];
        for (i, link) in links.iter().enumerate() {
            if !link.frame.rotation.norm().is_normal() {
                return None;
            }
            neighbors.get_mut(link.first)?.push((i, link.second));
            neighbors.get_mut(link.second)?.push((i, link.first));
        }
        let mut seen = vec![false; bodies.len()];
        let mut pending = Vec::new();
        for root in 0..bodies.len() {
            if seen[root] {
                continue;
            }
            let mut grounded = false;
            let mut needs_ground = false;
            seen[root] = true;
            pending.push((root, None));
            while let Some((i, incoming)) = pending.pop() {
                if bodies[i].fixed {
                    if grounded {
                        return None;
                    }
                    grounded = true;
                }
                for &(edge, j) in &neighbors[i] {
                    if Some(edge) == incoming {
                        continue;
                    }
                    if seen[j] {
                        return None;
                    }
                    needs_ground |= !links[edge].spherical();
                    seen[j] = true;
                    pending.push((j, Some(edge)));
                }
            }
            if needs_ground && !grounded {
                return None;
            }
        }
        Some(())
    }

    /// Check the saved velocity against the last completed constraint
    /// solve. Its input time and rotor pose belong to the previous step.
    pub(super) fn check_spins(
        bodies: &[Body],
        links: &[Link],
        functions: &Functions,
        time: f64,
        dt: f64,
        recovery_speed: f64,
    ) -> Option<()> {
        let ids: Vec<_> = links.iter().filter_map(|m| m.function).collect();
        let values = functions.commands(&ids, time - dt)?;
        let angle_ids = links
            .iter()
            .filter(|m| m.angle.is_some())
            .filter_map(|m| m.function);
        let mut targets = functions
            .angle_commands(angle_ids, time - dt, time)?
            .into_iter();
        let mut values = values.into_iter();
        for m in links {
            // Spherical links impose no angular constraint. Validate all
            // three translation rows even when the markers are centered.
            if m.spherical() {
                m.check_orbit(bodies, dt, recovery_speed)?;
                continue;
            }
            // Check saved quaternion derivatives against each marker's
            // spin axis, including the unconstrained speed of a passive mate.
            // The markers of a free spindle share no axis.
            let spinning = [m.first, m.second].into_iter().zip(m.local);
            for (id, marker) in spinning.filter(|_| !m.tilting()) {
                let body = &bodies[id];
                let axis = (body.orientation * marker.rotation).rotate(Vec3::Z);
                let w = body.angular_velocity;
                let alpha = body.angular_acceleration;
                let rate_scale = w.norm().max(2.);
                let acceleration_scale = alpha.norm().max(2.).max(0.5 * w.dot(w));
                if !rate_scale.is_finite()
                    || !acceleration_scale.is_finite()
                    || w.cross(axis).norm() > 1e-12 * rate_scale
                    || alpha.cross(axis).norm() > 1e-10 * acceleration_scale
                {
                    return None;
                }
            }
            if m.slider() {
                // The slider locks all relative rotation but allows motion
                // along marker Z even for guides centered on the body COMs.
                let w1 = bodies[m.first].angular_velocity;
                let w2 = bodies[m.second].angular_velocity;
                if (w1 - w2).norm() > 1e-10 * w1.norm().max(w2.norm()).max(1.) {
                    return None;
                }
            }
            if m.spindle != Spindle::Revolute {
                // Only a motor has another spindle.
                let value = values.next()?;
                let mut motor = Anchor::new(*m, SystemSolver::Psor(Default::default()));
                motor.phase = Link::twist(m.relative(bodies), 0.) - dt * value;
                let command = motor.command(value, &mut targets, dt)?;
                m.check_rows(bodies, command, dt, recovery_speed)?;
                continue;
            }
            if m.slider() || Link::displaced(&m.local) {
                m.check_orbit(bodies, dt, recovery_speed)?;
            } else {
                // Centered links on a displaced carrier share its translation.
                let a = &bodies[m.first];
                let b = &bodies[m.second];
                if (a.velocity - b.velocity).norm() > 1e-12
                    || (a.acceleration - b.acceleration).norm() > 1e-10
                {
                    return None;
                }
            }
            if m.function.is_none() {
                continue;
            }
            let command = values.next()?;
            if m.torque_drive {
                // The free spindle speed is an output, not a constraint.
                continue;
            }
            let spin = bodies[m.first].angular_velocity - bodies[m.second].angular_velocity;
            let axis = m.frame.rotation.rotate(Vec3::Z);
            let speed = if let Some(angle) = m.angle {
                let (slope, end_target) = targets.next()?;
                angle.residual(bodies, end_target)?;
                // Both markers rotate about the same axis. Unwind the
                // actual relative increment, including any clamped recovery,
                // before imposing the incoming command and signed Jacobian.
                let delta = spin.dot(axis) * dt;
                if delta.abs() >= std::f64::consts::PI {
                    return None;
                }
                let incoming =
                    angle.residual(bodies, command)? * Quat::from_axis_angle(Vec3::Z, -delta);
                AngleMotor::speed(incoming, slope, dt, recovery_speed)?
            } else {
                command
            };
            if (spin - axis * speed).norm() > 1e-10 * speed.abs().max(1.) {
                return None;
            }
        }
        Some(())
    }

    pub(super) fn new(
        bodies: Vec<Body>,
        gravity: Vec3,
        links: &[Link],
        functions: Functions,
        loads: Loads,
        solver: SystemSolver,
    ) -> Option<Self> {
        if !gravity.is_finite() {
            return None;
        }
        Self::check_rotors(&bodies, links)?;
        let mut system = System::new(gravity);
        for mut body in bodies {
            body.validate().ok()?;
            if body.radius != 0.
                || body.cuboid.is_some()
                || body.capsule.is_some()
                || body.cylinder.is_some()
                || body.mesh.is_some()
                || body.shapes.is_some()
                || body.accumulator_count() != 0
            {
                return None;
            }
            body.clear_loads();
            system.add_body(body);
        }

        // The centered fast path uses the System's built-in solver and
        // cannot honor custom relaxation, sweep counts or warm starts.
        let default_psor = matches!(solver, SystemSolver::Psor(s) if s.solver == crate::solver::ChronoPsor::default());
        // Displaced markers and alternate solvers need the full six-row
        // mate Jacobian, including the factor 1/2 on rotation and the
        // second marker's motion when the rows have a residual gap.
        let anchors = (links.len() < system.bodies().iter().filter(|b| !b.fixed).count()
            || !loads.is_empty()
            || !default_psor
            || links.iter().any(|m| {
                m.function.is_none()
                    || m.torque_drive
                    || m.spindle != Spindle::Revolute
                    || Link::displaced(&m.local)
                    || m.local
                        .iter()
                        .any(|f| (f.rotation.rotate(Vec3::Z) - Vec3::Z).norm() > 1e-12)
                    || (!system.bodies()[m.first].fixed && !system.bodies()[m.second].fixed)
            }))
        .then(|| links.iter().map(|&m| Anchor::new(m, solver)).collect());
        let centered = if anchors.is_some() { &[][..] } else { links };
        let mut drives = Vec::with_capacity(centered.len());
        for &Link {
            first,
            second,
            frame,
            angle,
            ..
        } in centered
        {
            let bodies = system.bodies();
            let frame = Frame::new(frame.position, frame.rotation.normalized());
            if angle.is_none() {
                // ChLinkMotorRotationSpeed with its REVOLUTE spindle: one joint, first body driven relative to the
                // second. Both markers start on the archived frame, so the motor holds the loaded angle, as the
                // anchor path does with the saved angle on the archived markers.
                drives.push(system.joints.len());
                system
                    .joints
                    .push(Joint::rotation_speed(first, second, frame, 0., 0., bodies)?);
                continue;
            }
            let axis = frame.rotation.rotate(Vec3::Z);
            // Drive enforces B relative to A, whereas Chrono drives the first
            // relative to the second. Swapping the pair also gives the correct
            // sign for GetMotorTorque on the first body.
            let hinge = Joint::revolute(second, first, frame.position, axis, bodies)?;
            let drive = Drive::rotation(second, first, axis, 0., None, bodies)?;
            system.joints.push(hinge);
            drives.push(system.joints.len());
            system.joints.push(Joint::Drive(drive));
        }
        let [motor_slots, hinge_slots, slider_slots, spherical_slots] = Link::slots(links);
        Some(Self {
            motor_slots,
            hinge_slots,
            slider_slots,
            spherical_slots,
            applied: vec![Applied::default(); system.bodies().len()],
            auxiliary: BTreeMap::new(),
            markers: Vec::new(),
            system,
            loads,
            anchors,
            drives,
            functions,
            commands: links.iter().filter_map(|m| m.function).collect(),
            angle_drives: links
                .iter()
                .filter(|m| m.function.is_some())
                .enumerate()
                .filter_map(|(i, m)| m.angle.map(|motor| (i, motor)))
                .collect(),
            recovery_speed: 0.6,
            torque_scales: vec![1.; links.len()],
            archive: None,
        })
    }

    fn update_torques(anchors: &mut [Anchor], functions: &Functions, time: f64) -> Option<()> {
        let ids: Vec<_> = anchors.iter().filter_map(Anchor::torque_function).collect();
        let values = functions.commands(&ids, time)?;
        for (anchor, value) in anchors
            .iter_mut()
            .filter(|a| a.torque_function().is_some())
            .zip(values)
        {
            anchor.applied_torque = Some(value);
        }
        Some(())
    }

    /// Start an imported rotor state on its saved clock. System::step then
    /// adds each accepted dt directly to that time, as in Chrono.
    pub(super) fn at_time(mut self, time: f64) -> Option<Self> {
        self.system.initialize_time(time)?;
        if let Some(anchors) = &mut self.anchors {
            Self::update_torques(anchors, &self.functions, time)?;
        }
        self.applied = self.loads.evaluate(self.bodies(), &self.functions, time)?;
        Some(self)
    }

    /// Attach the validated source once, after restoring the clock.
    pub(super) fn with_archive(mut self, source: Object) -> Option<Self> {
        let sys = source.object("sys")?;
        if self.anchors.is_some() || !self.angle_drives.is_empty() {
            self.recovery_speed = sys.number("max_penetration_recovery_speed")?;
        }
        let steps = u64::from(sys.id("stepcount")?);
        let links = sys.object("assembly")?.objects("links")?;

        let angles = links
            .iter()
            .filter(|link| link.contains("m_func"))
            .map(|link| link.number("mrot").filter(|x| x.is_finite()))
            .collect::<Option<Vec<_>>>()?;
        if angles.len() != self.commands.len() {
            return None;
        }
        if let Some(anchors) = &mut self.anchors {
            // The speed integrator starts at zero on C++ reload. Its
            // corrected offset is the saved signed turn count. An angle
            // motor always gets its target from its own command instead.
            for (anchor, &angle) in anchors.iter_mut().filter(|a| a.driven()).zip(&angles) {
                anchor.restore(angle, self.system.bodies());
            }
        }
        self.archive = Some(SaveState {
            source,
            steps,
            last_dt: None,
            angles,
        });
        Some(self)
    }

    /// Serialize the latest accepted state, including the current gap and
    /// velocity of each displaced marker. Requires a successful step since
    /// loading, including when the source was itself a checkpoint. An archive
    /// format limit can prevent export without interrupting the simulation.
    /// In particular, moving an angle motor by at least half a turn in one
    /// step makes the turn count ambiguous for all later exports of this run.
    /// Unconverged solver states outside the checkpoint marker, velocity or
    /// acceleration tolerances cannot be exported.
    pub fn checkpoint_json(&self) -> Option<String> {
        let save = self.archive.as_ref()?;
        super::checkpoint(
            &save.source,
            self,
            self.time(),
            save.last_dt?,
            save.steps.try_into().ok()?,
            &save.angles,
            (&self.applied, &self.loads),
        )
    }

    fn advance(system: &mut System, drives: &[usize], speeds: &[f64], dt: f64) -> Option<()> {
        let mut updates = Vec::with_capacity(drives.len());
        for (&id, &speed) in drives.iter().zip(speeds) {
            let mut joint = system.joints[id];
            let set = match &mut joint {
                Joint::Drive(drive) => drive.set_speed(speed),
                motor => motor.set_rotation_speed(speed),
            };
            if !set {
                return None;
            }
            updates.push(joint);
        }
        // The solver rolls back motion and reactions on failure. Restore the
        // old motor targets too, without cloning bodies or the command graph.
        let swap = |system: &mut System, updates: &mut [Joint]| {
            for (&id, joint) in drives.iter().zip(updates) {
                std::mem::swap(&mut system.joints[id], joint);
            }
        };
        swap(system, &mut updates);
        if system.step(dt).is_err() {
            swap(system, &mut updates);
            return None;
        }
        Some(())
    }

    fn next_markers(&self, bodies: &[Body], time: f64) -> Option<Vec<super::marker::Marker>> {
        self.markers
            .iter()
            .map(|m| {
                m.advance(
                    &self.bodies()[m.body],
                    &bodies[m.body],
                    &self.functions,
                    time,
                )
            })
            .collect()
    }

    fn next_auxiliary(&self, bodies: &[Body]) -> Option<BTreeMap<usize, CachedAcceleration>> {
        self.auxiliary
            .keys()
            .map(|&i| {
                Some((
                    i,
                    CachedAcceleration::advance(&self.bodies()[i], &bodies[i])?,
                ))
            })
            .collect()
    }

    /// Advance the entire system. Failed steps leave time and reactions unchanged.
    pub fn step(&mut self, dt: f64) -> Option<()> {
        self.step_impl::<false>(dt)
    }

    /// Replay historical projected Jacobi motor archives with the pre-#596
    /// reaction accumulation rule. Other solvers retain normal behavior.
    pub fn step_legacy_pjacobi(&mut self, dt: f64) -> Option<()> {
        self.step_impl::<true>(dt)
    }

    fn step_impl<const LEGACY_PJACOBI: bool>(&mut self, dt: f64) -> Option<()> {
        let t = self.time();
        let end = t + dt;
        if !end.is_finite() || end <= t {
            return None;
        }
        let mut speeds = self.functions.commands(&self.commands, t)?;
        if let Some(anchors) = &self.anchors {
            let ids = self.angle_drives.iter().map(|&(i, _)| self.commands[i]);
            let mut targets = self.functions.angle_commands(ids, t, end)?.into_iter();
            let mut trial = anchors.clone();
            let mut bodies: Vec<Body> = self.bodies().iter().map(Body::snapshot).collect();
            let mut values = speeds.iter();
            let commands = trial
                .iter()
                .map(|anchor| {
                    let speed = if anchor.driven() { *values.next()? } else { 0. };
                    anchor.command(speed, &mut targets, dt)
                })
                .collect::<Option<Vec<_>>>()?;
            // Springs apply internal loads without adding solver rows
            // or altering the body force list archived by ChBody.
            let mut loads = self.applied.iter().map(|a| a.load).collect::<Vec<_>>();
            for spring in &self.loads.springs {
                spring.add(&bodies, &mut loads)?;
            }
            for spring in &self.loads.linear_springs {
                spring.add(&bodies, &mut loads)?;
            }
            for anchor in &trial {
                anchor.apply_torque(&bodies, &mut loads)?;
            }
            // GetMotorTorque reports the command at the outgoing clock,
            // while the velocity update uses the incoming load.
            Self::update_torques(&mut trial, &self.functions, end)?;
            Anchor::step_all::<LEGACY_PJACOBI>(
                &mut trial,
                &mut bodies,
                self.system.gravity,
                &loads,
                commands,
                self.recovery_speed,
                dt,
            )?;
            for (motor, speed) in trial.iter().filter(|a| a.driven()).zip(&mut speeds) {
                *speed = motor.relative_speed(&bodies);
            }
            let mut springs = self.loads.springs.clone();
            for spring in &mut springs {
                spring.advance(&bodies, dt)?;
            }
            for spring in &self.loads.linear_springs {
                spring.state(&bodies)?;
            }
            let auxiliary = self.next_auxiliary(&bodies)?;
            let applied = self.loads.evaluate(&bodies, &self.functions, end)?;
            let mut system = System::new(self.system.gravity);
            system.initialize_time(end)?;
            for body in bodies {
                system.add_body(body);
            }
            self.markers = self.next_markers(system.bodies(), end)?;
            self.loads.springs = springs;
            self.auxiliary = auxiliary;
            self.applied = applied;
            self.anchors = Some(trial);
            self.system = system;
        } else if self.angle_drives.is_empty()
            && self.auxiliary.is_empty()
            && self.markers.is_empty()
        {
            Self::advance(&mut self.system, &self.drives, &speeds, dt)?;
        } else {
            let ids = self.angle_drives.iter().map(|&(i, _)| self.commands[i]);
            let targets = self.functions.angle_commands(ids, t, end)?;
            let mut scales = vec![1.; self.drives.len()];
            for (&(i, motor), &(slope, _)) in self.angle_drives.iter().zip(&targets) {
                let q = motor.residual(self.bodies(), speeds[i])?;
                speeds[i] = AngleMotor::speed(q, slope, dt, self.recovery_speed)?;
                scales[i] = q.w;
            }
            // Chrono scatters reactions after updating the marker frames.
            // Stage this solve so a bad outgoing projection cannot commit a
            // partial state. A unit-speed row already includes the incoming
            // projection, so replace it with the outgoing one in the torque.
            let mut trial = self.system.clone();
            Self::advance(&mut trial, &self.drives, &speeds, dt)?;
            for (&(i, motor), (_, target)) in self.angle_drives.iter().zip(targets) {
                let outgoing = motor.residual(trial.bodies(), target)?;
                scales[i] = outgoing.w / scales[i];
                if !(trial.drive_reaction(self.drives[i])? * scales[i]).is_finite() {
                    return None;
                }
            }
            let auxiliary = self.next_auxiliary(trial.bodies())?;
            self.markers = self.next_markers(trial.bodies(), end)?;
            self.auxiliary = auxiliary;
            self.torque_scales = scales;
            self.system = trial;
        }
        // ChLinkMotorRotation tracks the nearest turn. A single step
        // spanning half a revolution or more makes that count ambiguous.
        if self
            .angle_drives
            .iter()
            .any(|&(i, _)| (dt * speeds[i]).abs() >= std::f64::consts::PI)
        {
            self.archive = None;
        }
        if let Some(save) = &mut self.archive {
            // Quaternion orientation alone cannot distinguish complete turns.
            // Integrate the same signed relative speed loaded by the drive.
            for (angle, speed) in save.angles.iter_mut().zip(speeds) {
                *angle += dt * speed;
            }
            // The speed about a tilting axis is not the rate of the angle.
            let motors = self.anchors.iter().flatten().filter(|a| a.driven());
            for (angle, motor) in save.angles.iter_mut().zip(motors) {
                if motor.tilting() {
                    *angle = motor.angle;
                }
            }
            save.steps = save.steps.saturating_add(1);
            save.last_dt = Some(dt);
        }
        Some(())
    }

    pub fn time(&self) -> f64 {
        self.system.time()
    }

    pub fn bodies(&self) -> &[Body] {
        self.system.bodies()
    }

    /// ChMarker motion in local COM axes and world axes, respectively.
    /// The world acceleration follows the same update order as reference_frame.
    pub fn marker_frame(&self, index: usize) -> Option<(MovingFrame, MovingFrame)> {
        let marker = self.markers.get(index)?;
        Some((marker.local, marker.world))
    }

    /// Report GetFrameRefToAbs in body order. ChBodyAuxRef caches its
    /// acceleration before the integrator scatters the new COM acceleration.
    /// Use Body::reference_moving_frame for a fresh calculation instead.
    pub fn reference_frame(&self, index: usize) -> Option<MovingFrame> {
        let body = self.bodies().get(index)?;
        match self.auxiliary.get(&index) {
            Some(cache) => cache.motion(body),
            None => Some(body.moving_frame()),
        }
    }

    /// Current ChLinkRSDA angle, deformation, speed and torque by spring order.
    pub fn spring_state(&self, index: usize) -> Option<super::SpringState> {
        self.loads.springs.get(index)?.state()
    }

    /// Current ChLinkTSDA readings, in translational spring order.
    pub fn linear_spring_state(&self, index: usize) -> Option<super::LinearSpringState> {
        self.loads.linear_springs.get(index)?.state(self.bodies())
    }

    /// Sum of attached ChForce loads at the current pose and time, indexed in
    /// body order. As in GetBodyForceTorque, force is world XYZ and torque is
    /// body XYZ about the center of mass. Excludes gravity and joint reactions.
    pub fn applied_load(&self, index: usize) -> Option<Wrench> {
        Some(self.applied.get(index)?.load)
    }

    /// ChLinkLockPrismatic reaction at marker 2 in its axes. The free Z
    /// component of the force is zero. The torque includes the moment
    /// from the transverse force acting at the displaced first marker.
    pub fn slider_reaction(&self, index: usize) -> Option<Wrench> {
        Some(
            self.anchors
                .as_ref()?
                .get(*self.slider_slots.get(index)?)?
                .reaction,
        )
    }

    /// ChLinkLockSpherical reaction at marker 2 in its axes. No
    /// rotational rows. Only the remaining gap contributes a moment.
    pub fn spherical_reaction(&self, index: usize) -> Option<Wrench> {
        Some(
            self.anchors
                .as_ref()?
                .get(*self.spherical_slots.get(index)?)?
                .reaction,
        )
    }

    /// Passive hinge force and moment on body 2 about its marker, in that
    /// marker's axes. Indexed by passive link order, zero before a step.
    pub fn hinge_reaction(&self, index: usize) -> Option<Wrench> {
        Some(
            self.anchors
                .as_ref()?
                .get(*self.hinge_slots.get(index)?)?
                .reaction,
        )
    }

    /// Torque motor motion and spindle reaction, indexed by motor order.
    /// Other motor kinds return None.
    pub fn torque_motor_state(&self, index: usize) -> Option<TorqueMotorState> {
        let motor = self.anchors.as_ref()?.get(*self.motor_slots.get(index)?)?;
        Some(TorqueMotorState {
            torque: motor.applied_torque?,
            angle: motor.motor_angle(),
            speed: motor.relative_speed(self.bodies()),
            reaction: motor.reaction,
        })
    }

    /// Signed torque on the first body in N m, indexed by archive motor order.
    /// Torque drives report their current command. Speed and angle drives
    /// report a solved reaction, initially zero until a step is taken.
    pub fn torque(&self, index: usize) -> Option<f64> {
        if let Some(anchors) = &self.anchors {
            let mate = anchors.get(*self.motor_slots.get(index)?)?;
            if let Some(value) = mate.applied_torque {
                return Some(value);
            }
            // Report the opposite reaction on body 1 while retaining +0
            // on a fresh load or reset, also observable through WebAssembly.
            return Some(0. - mate.reaction.torque.z);
        }
        let joint = *self.drives.get(index)?;
        // The archive clock may already be positive when this simulation
        // starts. No solved reaction exists until its first successful step.
        if let Joint::RotationSpeed(_) = self.system.joints[joint] {
            let reaction = self.system.link_reaction(joint);
            let torque = reaction
                .and_then(|r| self.system.joints[joint].rotation_speed_torque(&r, self.bodies()));
            return Some(torque.unwrap_or_default());
        }
        Some(self.system.drive_reaction(joint).unwrap_or_default() * self.torque_scales[index])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{chrono_archive::SystemArchive, math::Quat};
    use std::f64::consts::{FRAC_PI_2, PI};

    fn fixture() -> (Vec<Body>, [Link; 2]) {
        let rotor = Body::new(1., Vec3::ZERO).unwrap();
        let mut ground = rotor.clone();
        ground.fixed = true;
        let mut tilted = rotor.clone();
        tilted.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
        tilted.inertia = Vec3::new(3., 4., 5.);
        let motors = [
            Link {
                formulation: crate::chrono_archive::Formulation::Mate,
                local: [Frame::IDENTITY; 2],
                first: 0,
                second: 1,
                frame: Frame::IDENTITY,
                id: 1,
                function: Some(3),
                angle: None,
                torque_drive: false,
                spindle: Spindle::Revolute,
            },
            Link {
                formulation: crate::chrono_archive::Formulation::Mate,
                local: [Frame::IDENTITY; 2],
                first: 2,
                second: 0,
                frame: Frame::new(tilted.position, tilted.orientation),
                id: 2,
                function: Some(4),
                angle: None,
                torque_drive: false,
                spindle: Spindle::Revolute,
            },
        ];
        (vec![ground, rotor, tilted], motors)
    }

    fn graph(a: &str, b: &str) -> Functions {
        let mut graph = Functions::default();
        for record in [a, b] {
            graph.read(&Object::parse_archive(record).unwrap()).unwrap();
        }
        graph
    }

    #[test]
    fn live_checkpoint_counts_only_accepted_steps_and_retains_turns() {
        let model =
            SystemArchive::from_checkpoint(include_str!("../../tests/core-resume-2.json")).unwrap();
        let mut sim = model.simulation().unwrap();
        assert!(sim.step(-1.).is_none());
        assert!(sim.checkpoint_json().is_none());
        for _ in 0..10 {
            sim.step(0.25).unwrap();
            sim.step(0.375).unwrap();
        }
        let saved = sim.checkpoint_json().unwrap();
        assert!(sim.step(f64::NAN).is_none());
        assert_eq!(sim.checkpoint_json().unwrap(), saved);
        let restored = SystemArchive::from_checkpoint(&saved)
            .unwrap()
            .simulation()
            .unwrap();
        assert_eq!(restored.time(), sim.time());
        assert!(restored.checkpoint_json().is_none());
        let parsed = Object::parse_archive(&saved).unwrap();
        let sys = parsed.object("sys").unwrap();
        assert_eq!(sys.id("stepcount"), Some(24));
        assert_eq!(sys.number("step"), Some(0.375));
        for link in sys.object("assembly").unwrap().objects("links").unwrap() {
            let angle = link.number("mrot").unwrap();
            assert!(angle > 4. * PI);
            assert!((angle - 2.25 * sim.time()).abs() < 1e-12);
        }
    }

    #[test]
    fn export_counter_overflow_does_not_block_dynamics() {
        let (bodies, motors) = fixture();
        let functions = graph(
            r#"{"_type":"ChFunctionConst","_object_ID":3,"m_constant":1}"#,
            r#"{"_type":"ChFunctionConst","_object_ID":4,"m_constant":-2}"#,
        );
        let source = Object::parse_archive(
            r#"{"sys":{"stepcount":4294967295,"assembly":{"links":[
                {"_type":"ChLinkMotorRotationSpeed","m_func":{"_reference_ID":3},"mrot":2},
                {"_type":"ChLinkMotorRotationSpeed","m_func":{"_reference_ID":4},"mrot":-4}
            ]}}}"#,
        )
        .unwrap();
        let mut sim = Simulation::new(
            bodies,
            Vec3::ZERO,
            &motors,
            functions,
            Loads::default(),
            SystemSolver::Psor(Default::default()),
        )
        .unwrap()
        .at_time(2.)
        .unwrap()
        .with_archive(source)
        .unwrap();
        sim.step(0.125).unwrap();
        assert_eq!(sim.time(), 2.125);
        assert_eq!(sim.archive.as_ref().unwrap().angles, [2.125, -4.25]);
        assert!(sim.checkpoint_json().is_none());
    }

    #[test]
    fn restart_preserves_axial_twist_spin_and_absolute_clock() {
        let (mut bodies, motors) = fixture();
        let functions = graph(
            r#"{"_type":"ChFunctionRamp","_object_ID":3,"m_y0":1,"m_ang_coeff":-8}"#,
            r#"{"_type":"ChFunctionRamp","_object_ID":4,"m_y0":1,"m_ang_coeff":4}"#,
        );
        bodies[1].orientation = Quat::from_axis_angle(Vec3::Z, -0.42);
        bodies[1].angular_velocity = Vec3::Z * -1.5;
        bodies[2].orientation = bodies[2].orientation * Quat::from_axis_angle(Vec3::Z, 0.75);
        bodies[2].angular_velocity = Vec3::X * 0.5;
        let initial = Simulation::new(
            bodies.clone(),
            Vec3::ZERO,
            &motors,
            functions,
            Loads::default(),
            SystemSolver::Psor(Default::default()),
        )
        .unwrap();
        for bad in [-0.1, f64::NAN, f64::INFINITY] {
            assert!(initial.clone().at_time(bad).is_none());
        }
        let mut sim = initial.at_time(0.1).unwrap();
        assert!(sim.step(0.).is_none());
        assert_eq!(sim.time(), 0.1);
        for (input, restored) in bodies.iter().zip(sim.bodies()) {
            assert_eq!(input.orientation, restored.orientation);
            assert_eq!(input.angular_velocity, restored.angular_velocity);
        }
        assert_eq!(sim.torque(0), Some(0.));
        assert_eq!(sim.torque(1), Some(0.));
        assert_eq!(sim.torque(2), None);
        let dt = 0.1;
        sim.step(dt).unwrap();
        // At t = 0.1 the commands are 0.2 and 1.4 rad/s. The impulses
        // accelerate from the imported spins, including reversed body order.
        assert!((sim.torque(0).unwrap() + 13.).abs() < 1e-10);
        assert!((sim.torque(1).unwrap() - 45.).abs() < 1e-10);
        let q = Quat::from_axis_angle(Vec3::Z, -0.42 - 0.2 * dt);
        assert!((sim.bodies()[1].orientation.z - q.z).abs() < 1e-12);
        let mut time = 0.1 + dt;
        for _ in 0..10 {
            sim.step(dt).unwrap();
            assert!((sim.bodies()[1].angular_velocity.z + 1. - 8. * time).abs() < 1e-12);
            time += dt;
            assert_eq!(sim.time(), time);
        }
    }

    #[test]
    fn left_endpoint_commands_and_undefined_speed_rollback() {
        let (bodies, motors) = fixture();
        let functions = graph(
            r#"{"_type":"ChFunctionRamp","_object_ID":3,"m_y0":1,"m_ang_coeff":-8}"#,
            r#"{"_type":"ChFunctionOperator","_object_ID":4,"operation_type":"DIV",
                "m_first_fun":{"_type":"ChFunctionConst","_object_ID":5,"m_constant":2},
                "m_second_fun":{"_type":"ChFunctionRamp","_object_ID":6,"m_y0":1,"m_ang_coeff":-4}}"#,
        );
        let mut sim = Simulation::new(
            bodies,
            Vec3::ZERO,
            &motors,
            functions,
            Loads::default(),
            SystemSolver::Psor(Default::default()),
        )
        .unwrap();
        sim.step(0.125).unwrap();
        assert!((sim.bodies()[1].angular_velocity.z + 1.).abs() < 1e-12);
        // This sample changes both targets, but the system rejects the step.
        let joints = sim.system.joints.clone();
        assert!(sim.step(0.).is_none());
        assert_eq!(sim.system.joints, joints);
        sim.step(0.125).unwrap();
        assert!(sim.bodies()[1].angular_velocity.norm() < 1e-12);
        assert!((sim.bodies()[2].angular_velocity.x - 4.).abs() < 1e-12);
        let before = sim.clone();
        assert!(sim.step(0.125).is_none());
        assert_eq!(sim.time(), 0.25);
        assert_eq!(sim.system.joints, before.system.joints);
        for i in 0..2 {
            assert_eq!(sim.torque(i), before.torque(i));
            assert_eq!(
                sim.bodies()[i + 1].orientation,
                before.bodies()[i + 1].orientation
            );
        }
    }

    #[test]
    fn shared_ground_both_body_orders_and_impulse_signs() {
        let (bodies, motors) = fixture();
        let functions = graph(
            r#"{"_type":"ChFunctionConst","_object_ID":3,"m_constant":3.141592653589793}"#,
            r#"{"_type":"ChFunctionConst","_object_ID":4,"m_constant":-2}"#,
        );
        let mut sim = Simulation::new(
            bodies,
            Vec3::Y * -9.81,
            &motors,
            functions,
            Loads::default(),
            SystemSolver::Psor(Default::default()),
        )
        .unwrap();
        let dt = 1. / 128.;
        assert_eq!(sim.torque(0), Some(0.));
        assert_eq!(sim.torque(2), None);
        sim.step(dt).unwrap();
        assert!((sim.torque(0).unwrap() - PI / dt).abs() < 1e-10);
        assert!((sim.torque(1).unwrap() + 10. / dt).abs() < 1e-10);
        let torque = sim.torque(0);
        assert!(sim.step(f64::NAN).is_none());
        assert_eq!(sim.time(), dt);
        assert_eq!(sim.torque(0), torque);
        sim.step(dt).unwrap();
        for (i, omega) in [Vec3::ZERO, Vec3::Z * -PI, Vec3::X * -2.]
            .into_iter()
            .enumerate()
        {
            assert!((sim.bodies()[i].angular_velocity - omega).norm() < 1e-12);
            assert!(sim.bodies()[i].position.norm() < 1e-12);
        }
        assert!(sim.torque(0).unwrap().abs() < 1e-10);
        assert!(sim.torque(1).unwrap().abs() < 1e-10);
    }

    #[test]
    fn each_motor_requires_one_path_to_ground() {
        let (bodies, [first, second]) = fixture();
        for motors in [
            vec![Link { first: 2, ..first }],
            vec![first, second, first],
            vec![
                Link { first: 2, ..first },
                Link {
                    second: 1,
                    ..second
                },
            ],
        ] {
            assert!(Simulation::new(
                bodies.clone(),
                Vec3::ZERO,
                &motors,
                Functions::default(),
                Loads::default(),
                SystemSolver::Psor(Default::default())
            )
            .is_none());
        }
    }
}
