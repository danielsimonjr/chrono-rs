//! Two-way coupling of a rigid multibody system and SPH.
//!
//! [FsiSystem] is `ChFsiSystemSPH` (`src/chrono_fsi/ChFsiSystem.cpp`,
//! `src/chrono_fsi/sph/ChFsiSystemSPH.cpp`) with the rigid-body part of `ChFsiInterface`: the
//! explicit SPH step of [crate::sph::run] and the bodies of a [physics::System] advance in
//! turn and exchange body states and fluid loads once per coupling step.
//!
//! [Coupling] is the older explicit coupling of the equal-mass particles of [Fluid]: its
//! boundary markers are attached in body-local coordinates and their reaction forces act at the
//! attachment points, including the associated torque.
use crate::{
    bce::MAX_MARKERS,
    fluid::{self, Fluid, Integrator, Marker},
    math::Vec3,
    physics::{self, Body, System},
    sph::run::{self, BodyState},
};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidAttachment,
    ClockMismatch,
    Fluid(fluid::Error),
    Rigid(physics::Error),
    /// A failed step of the SPH system ([run::System::step]).
    Sph(run::Error),
    /// A step size or a body list that the coupling refuses.
    InvalidInput,
}

/// Most steps of one phase in one [FsiSystem::step]: a longer coupling step is refused. The C++
/// loop of `AdvanceCFD` and `AdvanceMBS` never ends once `t + h` rounds to `t`.
pub const MAX_SUBSTEPS: usize = 1 << 16;

/// `ChFsiSystem::CouplingScheme`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CouplingScheme {
    /// Both phases advance over the step from the data of the previous exchange (in C++ the
    /// multibody phase runs in a second thread); then the fluid loads go to the bodies and the
    /// body states to the fluid. The default of `ChFsiSystemSPH`.
    Concurrent,
    /// The body states go to the fluid, the fluid advances, its loads go to the bodies and the
    /// bodies advance under them. The default of `ChFsiSystem`.
    Sequential,
}

/// The fluid phase that [FsiSystem] advances: the part of `ChFsiFluidSystem` that
/// `ChFsiSystem` calls. Implemented by the explicit SPH step ([run::System]).
pub trait FluidPhase: Clone {
    /// The number of FSI bodies.
    fn num_bodies(&self) -> usize;
    /// `LoadSolidStates` and `OnExchangeSolidStates` for body `i`; false, unchanged, for an
    /// unknown body or a rejected state.
    fn load_solid_state(&mut self, i: usize, state: BodyState) -> bool;
    /// `DoStepDynamics` by `h` (s); on error the phase is unchanged.
    fn do_step(&mut self, h: f64) -> Result<(), Error>;
    /// `OnExchangeSolidForces` and `StoreSolidForces` for body `i`: the force (N) and the
    /// torque about the body position (N m), both in absolute axes.
    fn solid_load(&self, i: usize) -> Option<(Vec3, Vec3)>;
}

impl FluidPhase for run::System {
    fn num_bodies(&self) -> usize {
        run::System::num_bodies(self)
    }

    fn load_solid_state(&mut self, i: usize, state: BodyState) -> bool {
        self.set_body_state(i, state)
    }

    fn do_step(&mut self, h: f64) -> Result<(), Error> {
        self.step(h).map_err(Error::Sph)
    }

    fn solid_load(&self, i: usize) -> Option<(Vec3, Vec3)> {
        self.body_load(i)
    }
}

/// The stub fluid of the coupling reference (`src/tests/rust/fsi-coupling.sh`), a
/// `ChFsiFluidSystem` whose `OnDoStepDynamics` computes, from the last body states that it
/// received and with the fluid clock `t` at the end of the step, the force
/// `-(k r + c v + m_a a)(1 + t)` (N) and the torque `-(k_r w + m_r alpha) + t r x axis` (N m) of
/// each body, `r = position - anchor`, all in absolute axes. It checks which body state each
/// fluid step sees and which load each multibody step applies, independently of SPH.
#[derive(Clone, Debug, PartialEq)]
pub struct SpringFluid {
    states: Vec<BodyState>,
    loads: Vec<(Vec3, Vec3)>,
    anchors: Vec<Vec3>,
    /// k (N/m), c (N s/m), m_a (kg), k_r (N m s), m_r (N m s^2).
    gains: [f64; 5],
    axis: Vec3,
    time: f64,
    frames: usize,
}

impl SpringFluid {
    /// One body per anchor (m); None for a non-finite anchor, gain or axis.
    pub fn new(anchors: Vec<Vec3>, gains: [f64; 5], axis: Vec3) -> Option<Self> {
        if !(anchors.iter().all(|a| a.is_finite())
            && gains.iter().all(|g| g.is_finite())
            && axis.is_finite())
        {
            return None;
        }
        Some(Self {
            states: vec![BodyState::default(); anchors.len()],
            loads: vec![(Vec3::ZERO, Vec3::ZERO); anchors.len()],
            anchors,
            gains,
            axis,
            time: 0.,
            frames: 0,
        })
    }

    /// The fluid clock (s) and the number of fluid steps.
    pub fn clock(&self) -> (f64, usize) {
        (self.time, self.frames)
    }
}

impl FluidPhase for SpringFluid {
    fn num_bodies(&self) -> usize {
        self.states.len()
    }

    fn load_solid_state(&mut self, i: usize, state: BodyState) -> bool {
        match self.states.get_mut(i) {
            Some(s) => {
                *s = state;
                true
            }
            None => false,
        }
    }

    fn do_step(&mut self, h: f64) -> Result<(), Error> {
        let t = self.time + h;
        let [k, c, ma, kr, mr] = self.gains;
        for ((s, load), anchor) in self.states.iter().zip(&mut self.loads).zip(&self.anchors) {
            // The fluid holds the angular quantities in body axes; the stub reads them in
            // absolute axes, as FsiBodyState holds them.
            let w = s.orientation.rotate(s.angular_velocity);
            let alpha = s.orientation.rotate(s.angular_acceleration);
            let r = s.position - *anchor;
            *load = (
                -(r * k + s.velocity * c + s.acceleration * ma) * (1. + t),
                -(w * kr + alpha * mr) + r.cross(self.axis) * t,
            );
        }
        self.time += h;
        self.frames += 1;
        Ok(())
    }

    fn solid_load(&self, i: usize) -> Option<(Vec3, Vec3)> {
        self.loads.get(i).copied()
    }
}

/// `ChFsiSystemSPH`: a fluid phase, by default the explicit SPH step, and the multibody bodies
/// that it couples. Body `i` of the fluid (in the order of [run::System::add_body]) is the body
/// `bodies[i]` of the [physics::System], whose markers sit in its center-of-mass frame. Units
/// are SI.
#[derive(Clone, Debug, PartialEq)]
pub struct FsiSystem<F: FluidPhase = run::System> {
    fluid: F,
    /// Index of each FSI body in the multibody system and of its force accumulator
    /// (`fsi_accumulator`).
    bodies: Vec<(usize, usize)>,
    scheme: CouplingScheme,
    step_cfd: f64,
    step_mbd: f64,
    time: f64,
    loads: Vec<(Vec3, Vec3)>,
}

/// `ChFsiInterface::StoreSolidStates` and `ChFsiFluidSystemSPH::LoadSolidStates`: the center of
/// mass, its velocity and acceleration, the orientation, and the angular velocity and
/// acceleration turned from absolute into body axes (`RotateBack`).
fn solid_state(b: &Body) -> BodyState {
    let back = b.orientation.conjugate();
    BodyState {
        position: b.position,
        orientation: b.orientation,
        velocity: b.velocity,
        acceleration: b.acceleration,
        angular_velocity: back.rotate(b.angular_velocity),
        angular_acceleration: back.rotate(b.angular_acceleration),
    }
}

impl<F: FluidPhase> FsiSystem<F> {
    /// `ChFsiSystem::Initialize`: the multibody step defaults to the fluid step `step_cfd` (s),
    /// each body gets the force accumulator of its fluid loads, and the fluid takes the initial
    /// body states. The coupling scheme is [CouplingScheme::Concurrent], as `ChFsiSystemSPH`
    /// sets it. Fails, with `system` unchanged, for a non-positive step, a body count other
    /// than the fluid's, an unknown body or a body without a free accumulator slot.
    pub fn new(
        mut fluid: F,
        system: &mut System,
        bodies: &[usize],
        step_cfd: f64,
    ) -> Result<Self, Error> {
        let free = |id: usize| {
            system
                .body(id)
                .is_some_and(|b| b.accumulator_count() < Body::MAX_ACCUMULATORS)
        };
        if !(step_cfd.is_finite() && step_cfd > 0.)
            || bodies.len() != fluid.num_bodies()
            || !bodies.iter().all(|&id| free(id))
        {
            return Err(Error::InvalidInput);
        }
        for (i, &id) in bodies.iter().enumerate() {
            let b = system.body(id).ok_or(Error::InvalidInput)?;
            if !fluid.load_solid_state(i, solid_state(b)) {
                return Err(Error::InvalidInput);
            }
        }
        let mut work = system.clone();
        let mut list = Vec::with_capacity(bodies.len());
        for &id in bodies {
            let body = work.body_mut(id).ok_or(Error::InvalidInput)?;
            let slot = body.add_accumulator().ok_or(Error::InvalidInput)?;
            list.push((id, slot));
        }
        *system = work;
        Ok(Self {
            fluid,
            loads: vec![(Vec3::ZERO, Vec3::ZERO); list.len()],
            bodies: list,
            scheme: CouplingScheme::Concurrent,
            step_cfd,
            step_mbd: step_cfd,
            time: 0.,
        })
    }

    /// `SetCouplingScheme`.
    pub fn set_coupling_scheme(&mut self, scheme: CouplingScheme) {
        self.scheme = scheme;
    }

    pub fn coupling_scheme(&self) -> CouplingScheme {
        self.scheme
    }

    /// `SetStepsizeMBD` (s). False, with the step unchanged, for a step that is not positive.
    pub fn set_step_size_mbd(&mut self, step: f64) -> bool {
        let ok = step.is_finite() && step > 0.;
        if ok {
            self.step_mbd = step;
        }
        ok
    }

    /// The fluid and multibody steps (s).
    pub fn step_sizes(&self) -> (f64, f64) {
        (self.step_cfd, self.step_mbd)
    }

    pub fn fluid(&self) -> &F {
        &self.fluid
    }

    /// The multibody index of each FSI body.
    pub fn bodies(&self) -> impl Iterator<Item = usize> + '_ {
        self.bodies.iter().map(|&(id, _)| id)
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    /// `GetFsiBodyForce` and `GetFsiBodyTorque`: the force (N) and the torque about the center
    /// of mass (N m, absolute axes) of FSI body `i` at the last exchange, zero before it.
    pub fn body_load(&self, i: usize) -> Option<(Vec3, Vec3)> {
        self.loads.get(i).copied()
    }

    /// `ChFsiSystem::DoStepDynamics`: advance both phases by `step` (s) with the coupling scheme.
    /// The fluid advances in steps of the fluid step size and the multibody system in steps of
    /// its own, each cut at the end of the coupling step and stopped once less than 1e-6 of its
    /// step size remains (`AdvanceCFD`, `AdvanceMBS`). A step of more than [MAX_SUBSTEPS] steps
    /// of either phase is refused. On error both systems are unchanged.
    pub fn step(&mut self, system: &mut System, step: f64) -> Result<(), Error> {
        let most = MAX_SUBSTEPS as f64;
        if !(step.is_finite()
            && step > 0.
            && step / self.step_cfd.max(1e-6) <= most
            && step / self.step_mbd <= most)
        {
            return Err(Error::InvalidInput);
        }
        let mut work = self.clone();
        let mut sys = system.clone();
        match work.scheme {
            CouplingScheme::Concurrent => {
                work.advance_mbs(&mut sys, step)?;
                work.advance_cfd(step)?;
                work.exchange_forces(&mut sys)?;
                work.exchange_states(&sys)?;
            }
            CouplingScheme::Sequential => {
                work.exchange_states(&sys)?;
                work.advance_cfd(step)?;
                work.exchange_forces(&mut sys)?;
                work.advance_mbs(&mut sys, step)?;
            }
        }
        work.time += step;
        *self = work;
        *system = sys;
        Ok(())
    }

    fn advance_cfd(&mut self, step: f64) -> Result<(), Error> {
        const MIN_STEP: f64 = 1e-6;
        let threshold = 1e-6 * self.step_cfd;
        let mut t = 0.;
        while t < step {
            let h = self.step_cfd.max(MIN_STEP).min(step - t);
            if h <= threshold {
                break;
            }
            self.fluid.do_step(h)?;
            t += h;
        }
        Ok(())
    }

    fn advance_mbs(&self, system: &mut System, step: f64) -> Result<(), Error> {
        let threshold = 1e-6 * self.step_mbd;
        let mut t = 0.;
        while t < step {
            let h = self.step_mbd.min(step - t);
            if h <= threshold {
                break;
            }
            system.step(h).map_err(Error::Rigid)?;
            t += h;
        }
        Ok(())
    }

    // OnExchangeSolidForces and ChFsiInterface::LoadSolidForces: the accumulator of each body
    // holds the fluid force at the center of mass and the torque, both given in absolute axes.
    fn exchange_forces(&mut self, system: &mut System) -> Result<(), Error> {
        for (i, &(id, slot)) in self.bodies.iter().enumerate() {
            let (f, t) = self.fluid.solid_load(i).ok_or(Error::InvalidInput)?;
            let b = system.body_mut(id).ok_or(Error::InvalidInput)?;
            let at = b.position;
            if !(b.empty_accumulator(slot)
                && b.accumulate_force(slot, f, at, false)
                && b.accumulate_torque(slot, t, false))
            {
                return Err(Error::Rigid(physics::Error::InvalidBody));
            }
            self.loads[i] = (f, t);
        }
        Ok(())
    }

    // ExchangeSolidStates and OnExchangeSolidStates.
    fn exchange_states(&mut self, system: &System) -> Result<(), Error> {
        for (i, &(id, _)) in self.bodies.iter().enumerate() {
            let b = system.body(id).ok_or(Error::InvalidInput)?;
            if !self.fluid.load_solid_state(i, solid_state(b)) {
                return Err(Error::InvalidInput);
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct Load {
    pub force: Vec3,
    pub torque: Vec3,
}

#[derive(Clone, Debug, Default)]
struct Boundary {
    points: Vec<Vec3>,
    acceleration: Vec3,
    angular_acceleration: Vec3,
    load: Load,
}

#[derive(Clone, Debug, Default)]
pub struct Coupling {
    boundaries: BTreeMap<usize, Boundary>,
    markers: Vec<Marker>,
    arms: Vec<Vec3>,
}

impl Coupling {
    /// Use a fixed body to model a stationary wall. Points must be finite.
    /// All bodies together hold at most [MAX_MARKERS] markers.
    pub fn attach(&mut self, system: &System, id: usize, points: &[Vec3]) -> Result<(), Error> {
        let held: usize = self.boundaries.values().map(|b| b.points.len()).sum();
        if system.body(id).is_none()
            || points.is_empty()
            || points.len() > MAX_MARKERS - held
            || points.iter().any(|p| !p.is_finite())
        {
            return Err(Error::InvalidAttachment);
        }
        let mut new = None;
        let list = match self.boundaries.get_mut(&id) {
            Some(boundary) => &mut boundary.points,
            None => &mut new.insert(Boundary::default()).points,
        };
        list.try_reserve(points.len())
            .map_err(|_| Error::InvalidAttachment)?;
        list.extend_from_slice(points);
        if let Some(boundary) = new {
            self.boundaries.insert(id, boundary);
        }
        Ok(())
    }

    /// Resultant world-space fluid force and torque about the body center
    /// during the most recent successful step. Initially zero.
    pub fn load(&self, id: usize) -> Option<Load> {
        self.boundaries.get(&id).map(|b| b.load)
    }

    /// Use previous-step accelerations for the Adami pressure extrapolation.
    /// Integrate fluid and rigid bodies on a common clock, rolling both back
    /// if either update fails. Keep the same systems attached between calls.
    pub fn step(&mut self, fluid: &mut Fluid, system: &mut System, dt: f64) -> Result<(), Error> {
        self.advance(fluid, system, dt, false, Integrator::Midpoint)
            .map(|_| ())
    }

    /// Recompute particle densities and pressures using the attached
    /// boundary markers. Neither clock advances.
    pub fn reinitialize_density(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
        method: fluid::DensityMethod,
    ) -> Result<usize, Error> {
        self.prepare(fluid, system)?;
        fluid
            .reinitialize_density_with_markers(method, &self.markers)
            .map_err(Error::Fluid)
    }

    /// Evaluate particle diagnostics with the current boundary kinematics.
    /// The last accepted interface loads are unchanged.
    pub fn fluid_diagnostics(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
        spacing: f64,
        threshold: f64,
    ) -> Result<Vec<fluid::Diagnostic>, Error> {
        self.prepare(fluid, system)?;
        fluid
            .diagnostics_with_markers(spacing, threshold, &self.markers)
            .map_err(Error::Fluid)
    }

    /// Estimate the fluid limits with the current moving boundary markers.
    /// This does not advance either system or bound the rigid system's step.
    pub fn fluid_time_step_limits(
        &mut self,
        fluid: &mut Fluid,
        system: &System,
    ) -> Result<fluid::StepLimits, Error> {
        self.prepare(fluid, system)?;
        fluid
            .time_step_limits_with_markers(&self.markers)
            .map_err(Error::Fluid)
    }

    /// Advance both systems by the recommended fluid step capped at `max_dt`.
    /// Choose the cap to respect the rigid system's stability requirements.
    /// Returns the accepted duration, with the same rollback as [Self::step].
    pub fn step_adaptive(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        max_dt: f64,
    ) -> Result<f64, Error> {
        self.advance(fluid, system, max_dt, true, Integrator::Midpoint)
    }

    /// Like [Self::step], using the symplectic integrator for the fluid.
    pub fn step_symplectic(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        dt: f64,
    ) -> Result<(), Error> {
        self.advance(fluid, system, dt, false, Integrator::Symplectic)
            .map(|_| ())
    }

    /// Like [Self::step_adaptive], using the symplectic fluid integrator.
    /// Both systems advance by the returned duration or remain unchanged.
    pub fn step_symplectic_adaptive(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        max_dt: f64,
    ) -> Result<f64, Error> {
        self.advance(fluid, system, max_dt, true, Integrator::Symplectic)
    }

    fn prepare(&mut self, fluid: &Fluid, system: &System) -> Result<Vec<(Vec3, Vec3)>, Error> {
        if fluid.time() != system.time() {
            return Err(Error::ClockMismatch);
        }
        self.markers.clear();
        self.arms.clear();
        let mut motion = Vec::with_capacity(self.boundaries.len());
        for (&id, wall) in &self.boundaries {
            let b = system.body(id).ok_or(Error::InvalidAttachment)?;
            let (v, w) = if b.fixed {
                (Vec3::ZERO, Vec3::ZERO)
            } else {
                (b.velocity, b.angular_velocity)
            };
            motion.push((v, w));
            let q = b.orientation.normalized();
            for p in &wall.points {
                let r = q.rotate(*p);
                let acceleration = if b.fixed {
                    Vec3::ZERO
                } else {
                    wall.acceleration + wall.angular_acceleration.cross(r) + w.cross(w.cross(r))
                };
                // A periodic image can be several box lengths away from
                // the body. Preserve the actual rotated arm for the torque.
                self.arms.push(r);
                self.markers.push(Marker {
                    position: fluid.marker_position(b.position, r),
                    velocity: v + w.cross(r),
                    acceleration,
                });
            }
        }
        Ok(motion)
    }

    fn advance(
        &mut self,
        fluid: &mut Fluid,
        system: &mut System,
        dt: f64,
        adaptive: bool,
        integrator: Integrator,
    ) -> Result<f64, Error> {
        let motion = self.prepare(fluid, system)?;
        let time = fluid.time();
        let (dt, forces) = if adaptive {
            fluid.step_markers_adaptive_with(dt, &self.markers, integrator)
        } else {
            fluid
                .step_markers_with(dt, &self.markers, integrator)
                .map(|forces| (dt, forces))
        }
        .map_err(Error::Fluid)?;
        let mut offset = 0;
        let mut loads = Vec::with_capacity(motion.len());
        for (&id, wall) in &self.boundaries {
            let mut load = Load::default();
            for _ in &wall.points {
                let f = forces[offset];
                load.force += f;
                load.torque += self.arms[offset].cross(f);
                offset += 1;
            }
            loads.push((id, load));
        }
        let result = system.step_with_loads(dt, |bodies| {
            for &(id, load) in &loads {
                bodies[id].apply_force(load.force);
                bodies[id].apply_torque(load.torque);
            }
        });
        if let Err(e) = result {
            fluid.undo_step(time);
            return Err(Error::Rigid(e));
        }
        for ((id, load), (v, w)) in loads.into_iter().zip(motion) {
            let b = system.body(id).unwrap();
            let wall = self.boundaries.get_mut(&id).unwrap();
            wall.acceleration = (b.velocity - v) / dt;
            wall.angular_acceleration = (b.angular_velocity - w) / dt;
            wall.load = load;
        }
        Ok(dt)
    }
}

#[cfg(test)]
mod sph_tests {
    use super::*;
    use crate::math::Quat;
    use crate::sph::problem::{box_side, Grid, ParticleProperties, Problem, Shape, ALL_SIDES};
    use crate::sph::run::{Config, ProblemBody};

    const MASS: f64 = 2.;

    fn config() -> Config {
        let d = crate::mbs_yaml::sph::SphDescription {
            gravity: Vec3::new(0., 0., -9.81),
            ..Default::default()
        };
        let mut sph = d.sph;
        sph.initial_spacing = 0.05;
        sph.d0_multiplier = 1.;
        sph.eos_type = crate::sph::Eos::Tait;
        let d = crate::mbs_yaml::sph::SphDescription { sph, ..d };
        Config::from_description(&d, &props()).unwrap()
    }

    fn props() -> ParticleProperties {
        ParticleProperties {
            density: 1000.,
            viscosity: 1e-3,
            sound_speed: 20.,
            gravity: Vec3::new(0., 0., -9.81),
            zero_height: Some(0.2),
            velocity: None,
            mcc_spacing: None,
            base_pressure: 0.,
        }
    }

    /// A tank of 0.3 x 0.3 x 0.2 m with a sphere of radius 0.06 m at z = 0.1 m, free in the
    /// multibody system (body 0), its orientation turned about z.
    fn setup() -> (FsiSystem, System) {
        let mut p = Problem::new(Grid::Cartesian, 0.05, 2).unwrap();
        p.construct_box(
            Vec3::new(0.3, 0.3, 0.2),
            Vec3::ZERO,
            ALL_SIDES & !box_side::Z_POS,
        )
        .unwrap();
        let q = Quat::from_axis_angle(Vec3::Z, 0.3);
        let state = BodyState {
            position: Vec3::new(0., 0., 0.1),
            orientation: q,
            ..BodyState::default()
        };
        let body = ProblemBody {
            shapes: vec![Shape::Sphere {
                center: Vec3::ZERO,
                radius: 0.06,
            }],
            state,
            check_embedded: true,
        };
        let (fluid, _) = run::System::from_problem(&mut p, config(), &props(), &[body]).unwrap();
        let mut system = System::new(Vec3::new(0., 0., -9.81));
        let mut b = Body::new(MASS, state.position).unwrap();
        b.orientation = q;
        b.inertia = Vec3::splat(0.01);
        system.add_body(b);
        let fsi = FsiSystem::new(fluid, &mut system, &[0], 1e-4).unwrap();
        (fsi, system)
    }

    /// CONCURRENT: the first multibody step runs before any exchange, so the free body falls
    /// under gravity alone while the load of the fluid is already reported; the second step
    /// applies that load. SEQUENTIAL applies the load of the first fluid step in the first
    /// multibody step. Exact up to the rounding of one product (1e-15 m/s).
    #[test]
    fn the_schemes_apply_the_fluid_load_one_step_apart() {
        let dt = 1e-4;
        let (mut fsi, mut system) = setup();
        assert_eq!(fsi.coupling_scheme(), CouplingScheme::Concurrent);
        fsi.step(&mut system, dt).unwrap();
        let v = system.body(0).unwrap().velocity;
        assert!((v.z + 9.81 * dt).abs() < 1e-15, "{v:?}");
        assert!(v.x.abs() < 1e-15 && v.y.abs() < 1e-15);
        let (f, _) = fsi.body_load(0).unwrap();
        assert!(f.z > 0.);
        assert_eq!(fsi.fluid().body_load(0), fsi.body_load(0));
        let acc = system.body(0).unwrap().accumulator(0).unwrap();
        assert_eq!(acc.force, f);
        fsi.step(&mut system, dt).unwrap();
        let v2 = system.body(0).unwrap().velocity;
        let expected = v.z + (f.z / MASS - 9.81) * dt;
        assert!((v2.z - expected).abs() < 1e-15, "{} {}", v2.z, expected);
        assert!((fsi.time() - 2. * dt).abs() < 1e-18);
        assert!((fsi.fluid().time() - 2. * dt).abs() < 1e-18);

        let (mut fsi, mut system) = setup();
        fsi.set_coupling_scheme(CouplingScheme::Sequential);
        fsi.step(&mut system, dt).unwrap();
        let (f, t) = fsi.body_load(0).unwrap();
        let v = system.body(0).unwrap().velocity;
        assert!((v.z - (f.z / MASS - 9.81) * dt).abs() < 1e-15);
        assert!(f.z > 0.);
        // The torque goes to the accumulator in body axes.
        let acc = system.body(0).unwrap().accumulator(0).unwrap();
        let back = system.body(0).unwrap().orientation.conjugate();
        assert!((acc.torque - back.rotate(t)).norm() < 1e-15);
    }

    /// The body states reach the markers: after a step the markers of the sphere sit at the
    /// pose of the multibody body, with the angular velocity turned into body axes.
    #[test]
    fn the_markers_follow_the_body_state() {
        let dt = 1e-4;
        let (mut fsi, mut system) = setup();
        let b = system.body_mut(0).unwrap();
        b.angular_velocity = Vec3::new(0., 0., 2.);
        b.velocity = Vec3::new(0.1, 0., 0.);
        fsi.set_coupling_scheme(CouplingScheme::Sequential);
        fsi.step(&mut system, dt).unwrap();
        // Sequential: the markers took the state of the step start, then the body moved.
        let start = fsi.fluid().num_fluid() + fsi.fluid().num_wall();
        let a = fsi.fluid().state();
        let w = Vec3::new(0., 0., 2.);
        for k in start..a.position.len() {
            let r = a.position[k] - Vec3::new(0., 0., 0.1);
            let v = Vec3::new(0.1, 0., 0.) + w.cross(r);
            assert!((a.velocity[k] - v).norm() < 1e-12, "{k}");
        }
        // Concurrent: the state of the step end goes to the markers at the exchange.
        fsi.set_coupling_scheme(CouplingScheme::Concurrent);
        fsi.step(&mut system, dt).unwrap();
        let b = system.body(0).unwrap();
        let a = fsi.fluid().state();
        for k in start..a.position.len() {
            let r = a.position[k] - b.position;
            let v = b.velocity + b.angular_velocity.cross(r);
            assert!((a.velocity[k] - v).norm() < 1e-12, "{k}");
        }
    }

    /// The fluid advances in steps of its own size inside a longer coupling step, the last cut
    /// at the end; the multibody system in steps of its own.
    #[test]
    fn substeps_end_at_the_coupling_step() {
        let (mut fsi, mut system) = setup();
        assert!(fsi.set_step_size_mbd(1e-4));
        fsi.step(&mut system, 2.5e-4).unwrap();
        assert!((fsi.fluid().time() - 2.5e-4).abs() < 1e-18);
        assert!((system.time() - 2.5e-4).abs() < 1e-18);
        assert_eq!(fsi.step_sizes(), (1e-4, 1e-4));
    }

    #[test]
    fn rejections_leave_both_systems_unchanged() {
        let (mut fsi, mut system) = setup();
        fsi.step(&mut system, 1e-4).unwrap();
        let (f0, s0) = (fsi.clone(), system.clone());
        assert_eq!(fsi.step(&mut system, 0.), Err(Error::InvalidInput));
        assert_eq!(fsi.step(&mut system, f64::NAN), Err(Error::InvalidInput));
        assert!(!fsi.set_step_size_mbd(-1.));
        assert_eq!(fsi, f0);
        // A coupling step of more than MAX_SUBSTEPS steps of either phase is refused: a step of
        // 1e13 s with a fluid step of 1e-4 s would never end (t + h rounds to t).
        assert_eq!(fsi.step(&mut system, 1e13), Err(Error::InvalidInput));
        let most = MAX_SUBSTEPS as f64 * 1e-4;
        assert_eq!(fsi.step(&mut system, most * 1.01), Err(Error::InvalidInput));
        assert!(fsi.set_step_size_mbd(1e-12));
        assert_eq!(fsi.step(&mut system, 1e-4), Err(Error::InvalidInput));
        assert!(fsi.set_step_size_mbd(1e-4));
        assert_eq!((fsi.fluid(), fsi.time()), (f0.fluid(), f0.time()));
        assert_eq!(system.time(), s0.time());
        // A multibody step that fails after the fluid step of the SEQUENTIAL scheme: both
        // systems and the reported load keep their state.
        system.joints.push(crate::joints::Joint::Guide {
            body: 42,
            origin: Vec3::ZERO,
            axis: Vec3::X,
        });
        for scheme in [CouplingScheme::Sequential, CouplingScheme::Concurrent] {
            fsi.set_coupling_scheme(scheme);
            assert_eq!(
                fsi.step(&mut system, 1e-4),
                Err(Error::Rigid(physics::Error::ConstraintFailure))
            );
            assert_eq!(fsi.fluid(), f0.fluid());
            assert_eq!(fsi.body_load(0), f0.body_load(0));
            assert_eq!(fsi.time(), f0.time());
            assert_eq!(system.time(), s0.time());
            assert_eq!(
                system.body(0).unwrap().velocity,
                s0.body(0).unwrap().velocity
            );
        }
        system.joints.clear();
        // Construction: wrong body count, unknown body, bad step; the system is unchanged.
        let fluid = f0.fluid().clone();
        let count = s0.body(0).unwrap().accumulator_count();
        let mut s = s0.clone();
        for (bodies, step) in [(&[][..], 1e-4), (&[7][..], 1e-4), (&[0][..], 0.)] {
            assert_eq!(
                FsiSystem::new(fluid.clone(), &mut s, bodies, step),
                Err(Error::InvalidInput)
            );
        }
        assert_eq!(s.body(0).unwrap().accumulator_count(), count);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{joints::Joint, physics::Body};

    fn setup() -> (Fluid, System, Coupling) {
        let mut f = Fluid::new(0.1, 1., 1000., 20., 0.001, Vec3::ZERO).unwrap();
        f.add_particle(Vec3::new(0.1, 0.2, 0.), Vec3::ZERO, 1001.)
            .unwrap();
        let mut s = System::default();
        s.add_body(Body::new(2., Vec3::ZERO).unwrap());
        let mut c = Coupling::default();
        c.attach(&s, 0, &[Vec3::Y * 0.2]).unwrap();
        (f, s, c)
    }

    #[test]
    fn all_bodies_share_one_marker_limit() {
        let (_, mut s, mut c) = setup();
        let wall = s.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let points = vec![Vec3::X; MAX_MARKERS / 2];
        c.attach(&s, 0, &points).unwrap();
        // One marker of the first call leaves no room for a second half.
        assert_eq!(c.attach(&s, wall, &points), Err(Error::InvalidAttachment));
        assert!(c.load(wall).is_none());
        c.attach(&s, wall, &points[1..]).unwrap();
        assert_eq!(c.attach(&s, 0, &[Vec3::X]), Err(Error::InvalidAttachment));
    }

    #[test]
    fn action_reaction_and_moment_arm() {
        let (mut f, mut s, mut c) = setup();
        let dt = 1e-4;
        c.step(&mut f, &mut s, dt).unwrap();
        let load = c.load(0).unwrap();
        assert!(load.force.x < 0.);
        assert!((load.torque.z + 0.2 * load.force.x).abs() < 1e-12);
        assert!((s.body(0).unwrap().angular_velocity.z - load.torque.z * dt).abs() < 1e-12);
        for _ in 0..50 {
            c.step(&mut f, &mut s, dt).unwrap();
            let momentum = f.particle(0).unwrap().velocity + s.body(0).unwrap().velocity * 2.;
            assert!(momentum.norm() < 1e-10);
        }
        assert_eq!(f.time(), s.time());
    }

    #[test]
    fn failed_projection_restores_both_systems_and_loads() {
        let (mut f, mut s, mut c) = setup();
        let initial = *f.particle(0).unwrap();
        s.body_mut(0).unwrap().apply_force(Vec3::Z * 2.);
        s.joints.push(Joint::Guide {
            body: 42,
            origin: Vec3::ZERO,
            axis: Vec3::X,
        });
        assert_eq!(
            c.step(&mut f, &mut s, 1e-4),
            Err(Error::Rigid(physics::Error::ConstraintFailure))
        );
        assert_eq!(f.particle(0), Some(&initial));
        assert_eq!(f.time(), 0.);
        assert_eq!(s.time(), 0.);
        assert_eq!(c.load(0).unwrap().force, Vec3::ZERO);
        s.joints.clear();
        c.step(&mut f, &mut s, 1e-4).unwrap();
        assert_eq!(s.body(0).unwrap().velocity.z, 1e-4);
        s.step(1e-4).unwrap();
        assert_eq!(c.step(&mut f, &mut s, 1e-4), Err(Error::ClockMismatch));
    }
}
