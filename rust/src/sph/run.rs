//! The explicit step of `ChFsiFluidSystemSPH` (`src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp`,
//! `OnDoStepDynamics`) with the schemes of `SphFluidDynamics::DoStepDynamics` and the force
//! evaluation of `SphForceWCSPH::ForceSPH`, for the fluid (CFD) and the granular (CRM) problem.
//!
//! The step is composed of the kernels of this module's siblings, each compared with its C++
//! kernel on its own: the neighbor search of [super::grid] (ArrangeData and NeighborSearch), the
//! Adami or Holmes boundary of [super::boundary], the rates of [super::cfd] and [super::crm], the shifting
//! velocity of [super::shifting], the fluid step of [super::dynamics] and the stress step
//! [super::crm::tau_euler_step]. One step:
//!
//! 1. updates the activity of each marker (`UpdateActivityD`): with active boxes around the bodies
//!    ([System::set_active_domain], after [System::set_free_flow_duration]) a particle outside
//!    every box sleeps and loses its velocity, and a fluid particle outside the domain along a
//!    non-periodic axis or a marker outside every box grown by 2 h_multiplier h takes no part in
//!    the step; then it sorts the listed markers by grid cell and lists the neighbors of each,
//!    the others keep their state,
//! 2. for RK2 copies the sorted state (`y_tmp`), evaluates the forces on `y` (boundary state,
//!    rates, shifting velocity), takes the half step `y_tmp += dt / 2 f(y)` (`EulerStep_D`),
//!    evaluates the forces on `y_tmp` with the neighbor lists of the step start and takes the
//!    full step `y += dt f(y_tmp)`; Euler evaluates once and steps once; a sleeping particle
//!    does not move (`EulerStep_D` skips activity 0),
//! 3. writes the fluid and wall markers back in original order (`CopySortedToOriginal`).
//!
//! The full step moves a particle with its velocity at the step start plus the shifting velocity
//! of the second evaluation, as `EulerStep_D` does: the compiled RK2 is first order in position.
//! Boundary markers never move in a step. The body markers of [System::add_body] follow their
//! body, whose pose and velocity the caller sets ([System::set_body_state]); the load of a body is
//! the sum of `markerMass * derivVelRho` over its markers (`CalcRigidForces_D`), summed in marker
//! order where the device reduces in a tree. The markers of an FEA mesh
//! ([System::add_fea_surface]) follow its nodes ([System::set_mesh_states]), and their forces go to
//! the nodes ([System::mesh_forces]).
//!
//! The markers are held in original order: fluid particles, wall markers, then the markers of
//! each body, of each 1-D and of each 2-D FEA mesh. Units are SI: m, s, kg, Pa. Periodic axes of the computational domain wrap the
//! fluid after each Euler step, and the density re-initialisation of `ForceSPH` runs on its
//! schedule ([Config::density_reinit_steps]). [Config::from_description] takes the settings of a
//! fluid file of `ChParserSphYAML`, and [crate::fsi::FsiSystem] couples the step with a
//! multibody system. [Integrator::Implicit] runs the implicit step of [super::isph] for the fluid
//! problem. [System::set_variable_time_step] gives `computeTimeStep` ([System::current_step_size])
//! for the sub-steps of [crate::fsi::FsiSystem]. A change of active or extended membership
//! refreshes the cached search. The implicit solver requires all markers in the extended
//! domain and includes the sleeping halo in the pressure system. Two settings are
//! refused because they have no compiled behaviour: `IntegrationScheme::VERLET`, for which
//! `DoStepDynamics` has no case, and `BCType::INLET_OUTLET`, whose kernel launch is commented out
//! (SphFluidDynamics.cu:1010).
//!
//! `SphForceWCSPH::ForceSPH` passes its evaluation counter, not zero, to `calcRho_kernel`, which
//! writes the density only for zero (SphForceWCSPH.cu:644 and :655): the compiled
//! re-initialisation changes no density unless `density_reinit_steps` is zero, and then only at
//! the first evaluation. The documented re-initialisation is the default;
//! [System::set_compiled_quirks] gives the compiled result.

use super::boundary::{self, Method, Problem};
use super::check::Checked;
use super::crm::{self, Rheology, Viscosity};
use super::grid::{self, SearchParams};
use super::logging::QuantityLogger;
use super::problem::{self, ParticleProperties, Problem as Grids, Shape};
use super::shifting;
use super::types::{MarkerGroup, MarkerSet, OutputLevel};
use super::{cfd, dynamics, is_bce, is_fluid, output, Eos, Kernel};
use crate::bce::{CablePattern, ShellPattern};
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::fsi::NodeDirections;

mod meshes;
use meshes::Mesh;

/// Marker ceiling for an explicit rigid-body FSI wrapper on wasm32.
pub(super) const COUPLED_MARKERS: usize = 1 << 17;

/// Most markers of a standalone system. A wasm32 instance holds 2^15 of them, about 1 KiB each with
/// the neighbor lists and the three state copies of a step, so one system stays well below
/// 96 MiB.
pub const MAX_MARKERS: usize = if cfg!(target_arch = "wasm32") {
    1 << 15
} else {
    grid::MAX_SEARCH_MARKERS
};

/// Integration schemes of `IntegrationScheme` that this driver runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Integrator {
    /// `EULER`: one force evaluation, `y += dt f(y)`.
    Euler,
    /// `RK2`: `y_tmp = y + dt / 2 f(y)`, then `y += dt f(y_tmp)`.
    Rk2,
    /// `SYMPLECTIC`: `y_tmp = y + dt / 2 f(y)`, then the midpoint step `MidpointStep_D` of y with the rates of
    /// y_tmp: `x += dt (v + v_xsph) + dt^2 a / 2`, `v += dt a`, and an Euler step of the density or the stress.
    Symplectic,
    /// `IMPLICIT_SPH`: one implicit step of [super::isph::force] (CFD only), with its settings.
    Implicit(Implicit),
}

impl Integrator {
    /// The entry of the C++ enumeration.
    pub fn scheme(&self) -> crate::mbs_yaml::sph::IntegrationScheme {
        use crate::mbs_yaml::sph::IntegrationScheme;
        match self {
            Self::Euler => IntegrationScheme::Euler,
            Self::Rk2 => IntegrationScheme::Rk2,
            Self::Symplectic => IntegrationScheme::Symplectic,
            Self::Implicit(_) => IntegrationScheme::ImplicitSph,
        }
    }
}

/// The settings of the implicit scheme in `ChFsiParamsSPH`, with the defaults of
/// ChFsiFluidSystemSPH.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Implicit {
    /// `LinearSolver_Abs_Tol` (Pa s, default 0) and `LinearSolver_Max_Iter` (default 1000) of the
    /// Jacobi iteration of the pressure.
    pub abs_tol: f64,
    pub max_iter: u32,
    /// `LinearSolver` (default JACOBI) and `LinearSolver_Rel_Tol` of a Krylov solver (default 0).
    pub solver: super::types::SolverType,
    pub rel_tol: f64,
    /// `shifting_beta_implicit` (default 1) and `shifting_xsph_eps` (default 0.5).
    pub shifting_beta: f64,
    pub xsph_eps: f64,
    /// `use_density_based_projection` (default false).
    pub density_projection: bool,
}

impl Default for Implicit {
    fn default() -> Self {
        Self {
            abs_tol: 0.,
            max_iter: 1000,
            solver: super::types::SolverType::Jacobi,
            rel_tol: 0.,
            shifting_beta: 1.,
            xsph_eps: 0.5,
            density_projection: false,
        }
    }
}

/// The granular material of a CRM problem (`ChFsiFluidSystemSPH::ElasticMaterialProperties`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Granular {
    pub rheology: Rheology,
    /// Young's modulus (Pa) and Poisson ratio.
    pub young_modulus: f64,
    pub poisson_ratio: f64,
    /// Friction coefficients mu_s, mu_2 and the reference inertia number I0 of mu(I).
    pub mu_fric_s: f64,
    pub mu_fric_2: f64,
    pub mu_i0: f64,
    /// Average grain diameter (m) and cohesion (Pa).
    pub average_diameter: f64,
    pub cohesion: f64,
    /// Cam-Clay slope M, swelling and compression indices, and the specific volume at
    /// p = 1000 Pa of the normal consolidation line.
    pub mcc_m: f64,
    pub mcc_kappa: f64,
    pub mcc_lambda: f64,
    pub mcc_v_lambda: f64,
}

/// The parameters of a system (`ChFsiParamsSPH`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    pub problem: Problem,
    pub kernel: Kernel,
    /// Initial spacing d0 (m) and kernel length h (m).
    pub d0: f64,
    pub h: f64,
    /// Reference density (kg/m^3), viscosity (Pa s), sound speed (m/s).
    pub rho0: f64,
    pub mu0: f64,
    pub sound_speed: f64,
    pub eos: Eos,
    pub base_pressure: f64,
    pub viscosity: Viscosity,
    pub artificial_viscosity: f64,
    pub use_delta_sph: bool,
    pub density_delta: f64,
    /// `epsMinMarkersDis`: minimum marker distance over h.
    pub eps_min_dis: f64,
    pub gravity: Vec3,
    pub body_force: Vec3,
    pub free_surface_threshold: f64,
    /// Shifting method with the XSPH coefficient, PPST push and pull, and the diffusion
    /// coefficients A, AFSM and AFST, or None (`ShiftingMethod::NONE`).
    pub shifting: Option<(shifting::Method, [f64; 6])>,
    /// The granular material, read by the CRM problem only.
    pub granular: Granular,
    pub integrator: Integrator,
    /// The computational domain (m).
    pub domain_min: Vec3,
    pub domain_max: Vec3,
    /// The axes of the computational domain with `BCType::PERIODIC`. A fluid marker that leaves
    /// the domain along such an axis re-enters at the opposite side after each Euler step
    /// (`ApplyPeriodicBoundaryX_D` and its Y and Z twins, SphFluidDynamics.cu:910-995), and
    /// the kernels see the nearest periodic image of each neighbor.
    pub periodic: [bool; 3],
    /// `density_reinit_steps`: the force evaluation that follows this many evaluations replaces
    /// the density of each fluid particle by its Shepard sum (`DensityReinitialization`,
    /// SphForceWCSPH.cu:570). The default of `ChFsiParamsSPH` is `i32::MAX`.
    pub density_reinit_steps: u32,
    /// `num_proximity_search_steps`: the neighbor search runs at every step whose count is a
    /// multiple of this (at least 1, the default), and after a change of the markers or the domain;
    /// the steps between reuse the sorted order and the neighbor lists of the last search.
    pub proximity_search_steps: u32,
    /// `use_variable_time_step`: [System::current_step_size] follows the flow. The caller of
    /// [System::step] gives the step size; the coupling loop of `fsi::FsiSystem` asks for it.
    pub variable_time_step: bool,
    /// `boundary_method`: how the boundary markers take their state from the fluid in the explicit
    /// step (Adami is the default of `ChFsiFluidSystemSPH`). The implicit step reads no method, as
    /// `SphForceISPH`.
    pub boundary_method: Method,
    /// `SetConsistentDerivativeDiscretization`: the corrected gradient and Laplacian. The explicit
    /// step of a fluid takes them with both set, for a particle with a full neighborhood
    /// (SphForceWCSPH.cu:1553); no other step reads them.
    pub consistent_gradient: bool,
    pub consistent_laplacian: bool,
}

/// A marker state in the layout of the C++ marker arrays.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Arrays {
    pub position: Vec<Vec3>,
    pub velocity: Vec<Vec3>,
    /// Density, pressure, viscosity, marker code (-1 fluid, 0 wall, 1 body).
    pub rho_pres_mu: Vec<[f64; 4]>,
    pub tau_diag: Vec<Vec3>,
    pub tau_off: Vec<Vec3>,
    /// MCC consolidation pressure, volumetric strain rate, specific volume.
    pub pc_ev_sv: Vec<Vec3>,
}

impl Arrays {
    fn len(&self) -> usize {
        self.position.len()
    }

    fn push(&mut self, position: Vec3, velocity: Vec3, rpm: [f64; 4], tau: [Vec3; 3]) {
        self.position.push(position);
        self.velocity.push(velocity);
        self.rho_pres_mu.push(rpm);
        self.tau_diag.push(tau[0]);
        self.tau_off.push(tau[1]);
        self.pc_ev_sv.push(tau[2]);
    }

    // reorderDataD; every index of an order is one of the markers.
    fn gather(&self, order: &[u32]) -> Self {
        let pick = |v: &Vec<Vec3>| grid::reorder_data(order, v).unwrap_or_default();
        Self {
            position: pick(&self.position),
            velocity: pick(&self.velocity),
            rho_pres_mu: grid::reorder_data(order, &self.rho_pres_mu).unwrap_or_default(),
            tau_diag: pick(&self.tau_diag),
            tau_off: pick(&self.tau_off),
            pc_ev_sv: pick(&self.pc_ev_sv),
        }
    }

    // CopySortedToOriginal of the first `listed` sorted markers whose code is in `set`.
    fn scatter(&mut self, set: MarkerSet, sorted: &Self, order: &[u32], listed: usize) {
        let codes: Vec<f64> = sorted.rho_pres_mu.iter().map(|r| r[3]).collect();
        let copy = |from: &[Vec3], to: &mut [Vec3]| {
            grid::copy_sorted_to_original(set, &codes, order, listed, from, to);
        };
        copy(&sorted.position, &mut self.position);
        copy(&sorted.velocity, &mut self.velocity);
        copy(&sorted.tau_diag, &mut self.tau_diag);
        copy(&sorted.tau_off, &mut self.tau_off);
        copy(&sorted.pc_ev_sv, &mut self.pc_ev_sv);
        let (from, to) = (&sorted.rho_pres_mu, &mut self.rho_pres_mu);
        grid::copy_sorted_to_original(set, &codes, order, listed, from, to);
    }
}

/// The rates of one force evaluation, in original marker order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Rates {
    /// Acceleration (m/s^2) and density rate (kg/m^3/s).
    pub deriv_vel_rho: Vec<[f64; 4]>,
    /// Shifting velocity (m/s).
    pub shift: Vec<Vec3>,
    /// Stress rates of the CRM problem (Pa/s), zero for CFD.
    pub d_tau_diag: Vec<Vec3>,
    pub d_tau_off: Vec<Vec3>,
}

/// What a step records besides the new state: for each force evaluation (one for Euler, two for
/// RK2) the boundary state after the boundary kernel, the rates, and the load of each body, and
/// for RK2 the state after the half step. Everything is in original marker order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StepRecord {
    pub boundary: Vec<Arrays>,
    pub rates: Vec<Rates>,
    pub half_step: Option<Arrays>,
    /// Force (N) and torque about the body position (N m) of each body, per evaluation.
    pub loads: Vec<Vec<(Vec3, Vec3)>>,
    /// The velocity and pressure solves of an implicit step.
    pub solves: Option<(super::isph::Solve, super::isph::Solve)>,
    /// The mean relative density error of an implicit step (`Ave_density_Err`).
    pub density_error: Option<f64>,
    /// The means of an implicit step, and whether the solver of its settings ended the pressure
    /// solve ([super::isph::Output]).
    pub means: Option<(super::isph::Means, bool)>,
}

/// The kinematic state of a body: position (m) and orientation of its frame, linear velocity
/// (m/s) and acceleration (m/s^2) in absolute axes, angular velocity (rad/s) and acceleration
/// (rad/s^2) in body axes, as ChFsiInterfaceSPH hands them on (`GetAngVelLocal`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    pub position: Vec3,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub acceleration: Vec3,
    pub angular_velocity: Vec3,
    pub angular_acceleration: Vec3,
}

impl Default for BodyState {
    fn default() -> Self {
        Self {
            position: Vec3::ZERO,
            orientation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            acceleration: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            angular_acceleration: Vec3::ZERO,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
struct Body {
    /// Marker positions in the body frame (m).
    local: Vec<Vec3>,
    state: BodyState,
    /// The active box of `SetActiveDomainBody` in the body frame (m), if set.
    active_box: Option<(Vec3, Vec3)>,
}

/// Failure of a system call. A failed call leaves the system unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Invalid parameters, a non-finite input or a count above [MAX_MARKERS].
    InvalidInput,
    /// The neighbor search rejected the markers (a fluid marker far outside the domain).
    Search(grid::SearchError),
    /// A kernel produced a non-finite state or failed its check.
    NotFinite,
    /// The implicit step rejected the markers (more list entries than it holds).
    Implicit(super::isph::Error),
}

/// A running SPH system.
#[derive(Clone, Debug, PartialEq)]
pub struct System {
    config: Config,
    mcc_initial: Option<ParticleProperties>,
    large_coupling: bool,
    marker_mass: f64,
    num_fluid: usize,
    num_wall: usize,
    state: Arrays,
    bodies: Vec<Body>,
    meshes_1d: Vec<Mesh<2>>,
    meshes_2d: Vec<Mesh<3>>,
    /// `m_node_directions_mode`, the marker patterns of `SetBcePattern1D` and `SetBcePattern2D`, and
    /// `num_bce_layers`.
    directions: NodeDirections,
    pattern_1d: (CablePattern, bool),
    pattern_2d: (ShellPattern, bool),
    layers: usize,
    time: f64,
    loads: Vec<(Vec3, Vec3)>,
    /// `derivVelRhoOriginalD` without the density rate: the acceleration (m/s²) of each marker in
    /// the last force evaluation, or the force (N) of the implicit step.
    derivatives: Vec<Vec3>,
    /// The particles that the last force evaluation found close to the free surface.
    free_surface: Vec<bool>,
    /// `sr_tau_I_mu_i_Original` ([System::strain_state]); empty before the first implicit step.
    strain: Vec<[f64; 4]>,
    /// The neighbor-search grid of the initialization; a domain translation moves its origin.
    search: SearchParams,
    compiled_quirks: bool,
    /// Force evaluations since the last density re-initialisation (`density_initialization`).
    density_counter: u32,
    /// Steps taken (`m_frame`) and the sorted order and neighbor lists of the last proximity
    /// search, which the steps between searches reuse; None forces a search.
    frame: u64,
    neighbors: Option<grid::Neighbors>,
    /// Per-marker activity at the cached search, in original order.
    search_activity: Vec<(i32, i32)>,
    /// The markers that the last proximity search listed: the first entries of its order.
    listed: usize,
    /// The listed markers of activity 1 of the last step.
    active: usize,
    /// The size of the default active box of `SetActiveDomain` (m), if set.
    default_box: Option<Vec3>,
    /// `free_flow_duration` (s): no particle sleeps before it.
    free_flow_duration: f64,
    /// The least Courant-viscous and acceleration time steps of the last step (s).
    time_step_limits: (f64, f64),
    /// The time steps of [System::next_step_size].
    step_log: QuantityLogger,
}

// TransformAABB of SphDataManager.cu: the box of the body frame in absolute axes, from the rows
// of the rotation matrix of the body quaternion and the products with each corner coordinate.
fn transform_aabb(min: Vec3, max: Vec3, b: &BodyState) -> (Vec3, Vec3) {
    let q = b.orientation;
    let (e0, e1, e2, e3) = (q.w, q.x, q.y, q.z);
    let row = |a: f64, b: f64, c: f64| [2. * a, 2. * b, 2. * c];
    let r = [
        row(
            0.5 - e2 * e2 - e3 * e3,
            e1 * e2 - e0 * e3,
            e1 * e3 + e0 * e2,
        ),
        row(
            e1 * e2 + e0 * e3,
            0.5 - e1 * e1 - e3 * e3,
            e2 * e3 - e0 * e1,
        ),
        row(
            e1 * e3 - e0 * e2,
            e2 * e3 + e0 * e1,
            0.5 - e1 * e1 - e2 * e2,
        ),
    ];
    let (lo, hi) = ([min.x, min.y, min.z], [max.x, max.y, max.z]);
    let p = [b.position.x, b.position.y, b.position.z];
    let (mut out_lo, mut out_hi) = (p, p);
    for i in 0..3 {
        for j in 0..3 {
            let (a, c) = (r[i][j] * lo[j], r[i][j] * hi[j]);
            out_lo[i] += if a < c { a } else { c };
            out_hi[i] += if a < c { c } else { a };
        }
    }
    (
        Vec3::new(out_lo[0], out_lo[1], out_lo[2]),
        Vec3::new(out_hi[0], out_hi[1], out_hi[2]),
    )
}

// Write an active box, not inverted and finite, into `slot`.
fn set_box(slot: Option<&mut Option<(Vec3, Vec3)>>, min: Vec3, max: Vec3) -> bool {
    let ok =
        min.is_finite() && max.is_finite() && min.x <= max.x && min.y <= max.y && min.z <= max.z;
    match slot {
        Some(slot) if ok => {
            *slot = Some((min, max));
            true
        }
        _ => false,
    }
}

fn h_multiplier(kernel: Kernel) -> f64 {
    match kernel {
        Kernel::QuinticSpline => 3.,
        _ => 2.,
    }
}

impl Config {
    fn initial_cam_clay_state(&self, pressure: f64, pc: f64) -> Option<Vec3> {
        if !(pressure > 0. && pc >= pressure) {
            return None;
        }
        let g = &self.granular;
        let sv =
            g.mcc_v_lambda - g.mcc_lambda * (pc / 1000.).ln() + g.mcc_kappa * (pc / pressure).ln();
        let state = Vec3::new(pc, 0., sv);
        state.is_finite().then_some(state)
    }

    /// `FsiDataManager::AddSphParticle`. None for a value that is not finite, a density that is not
    /// positive, or Cam-Clay pressures that its assertions refuse.
    fn particle_row(&self, p: &Particle) -> Option<ParticleRow> {
        let finite = p.position.is_finite()
            && p.velocity.is_finite()
            && p.tau_diag.is_finite()
            && p.tau_off.is_finite()
            && [p.density, p.pressure, p.viscosity, p.consolidation_pressure]
                .iter()
                .all(|x| x.is_finite());
        if !finite || p.density <= 0. || p.viscosity < 0. {
            return None;
        }
        let mut tau = [Vec3::ZERO; 3];
        if self.problem == Problem::Crm {
            tau[0] = p.tau_diag;
            tau[1] = p.tau_off;
            if self.granular.rheology == Rheology::Mcc {
                // AddSphParticle asserts pressure > 0 and pc >= pressure.
                tau[2] = self.initial_cam_clay_state(p.pressure, p.consolidation_pressure)?;
            }
        }
        Some(ParticleRow {
            velocity: p.velocity,
            rho_pres_mu: [p.density, p.pressure, p.viscosity, -1.],
            tau,
        })
    }

    fn valid(&self) -> bool {
        let positive = [self.d0, self.h, self.rho0, self.sound_speed];
        let finite = [
            self.mu0,
            self.base_pressure,
            self.artificial_viscosity,
            self.density_delta,
            self.eps_min_dis,
            self.free_surface_threshold,
        ];
        let g = &self.granular;
        let granular = self.problem == Problem::Cfd
            || (g.young_modulus > 0.
                && g.poisson_ratio > -1.
                && g.poisson_ratio < 0.5
                && [
                    g.mu_fric_s,
                    g.mu_fric_2,
                    g.mu_i0,
                    g.average_diameter,
                    g.cohesion,
                ]
                .iter()
                .all(|x| x.is_finite())
                // SetElasticSPH: "Incorrect friction coefficients for MU(I) rheology".
                && (g.rheology != Rheology::MuOfI || g.mu_fric_2 >= g.mu_fric_s));
        let shifting = self
            .shifting
            .is_none_or(|(_, v)| v.iter().all(|x| x.is_finite()));
        let implicit = match self.integrator {
            Integrator::Implicit(s) => {
                s.abs_tol >= 0.
                    && s.abs_tol.is_finite()
                    && s.rel_tol >= 0.
                    && s.rel_tol.is_finite()
                    && s.max_iter <= super::isph::MAX_ITERATIONS
                    && s.shifting_beta.is_finite()
                    && s.xsph_eps.is_finite()
            }
            _ => true,
        };
        implicit
            && self.proximity_search_steps >= 1
            && positive.iter().all(|x| x.is_finite() && *x > 0.)
            && finite.iter().all(|x| x.is_finite())
            && self.gravity.is_finite()
            && self.body_force.is_finite()
            && self.domain_min.is_finite()
            && self.domain_max.is_finite()
            && granular
            && shifting
            && self.checked(3).check().is_ok()
    }

    /// The input of `CheckSPHParameters` for this system with `num_bce_layers` boundary layers. An
    /// absent method has the default coefficients, because the step does not keep unused ones.
    pub fn checked(&self, num_bce_layers: u32) -> Checked {
        let g = &self.granular;
        let (method, shifting) = match self.shifting {
            Some((method, [xsph, push, pull, ..])) => (Some(method), [xsph, push, pull]),
            None => (None, Checked::default().shifting),
        };
        Checked {
            problem: self.problem,
            implicit: matches!(self.integrator, Integrator::Implicit(_)),
            non_newtonian: false,
            viscosity: self.viscosity,
            mu0: self.mu0,
            rheology: g.rheology,
            mcc: [g.mcc_m, g.mcc_kappa, g.mcc_lambda, g.mcc_v_lambda],
            domain: (self.domain_min, self.domain_max),
            h: self.h,
            d0_multiplier: self.h / self.d0,
            kernel: self.kernel,
            num_bce_layers,
            shifting_method: method,
            shifting,
        }
    }

    fn search(&self) -> Option<SearchParams> {
        let dims = self.domain_max - self.domain_min;
        let support = h_multiplier(self.kernel) * self.h;
        let count = |l: f64| {
            let n = (l / support).floor();
            (n >= 1. && n <= f64::from(1 << 20)).then_some(n as i32)
        };
        let size = [count(dims.x)?, count(dims.y)?, count(dims.z)?];
        // DeriveDomainGridQuantities: a periodic axis needs three cells.
        if (0..3).any(|k| self.periodic[k] && size[k] < 3) {
            return None;
        }
        let cell = Vec3::new(
            dims.x / f64::from(size[0]),
            dims.y / f64::from(size[1]),
            dims.z / f64::from(size[2]),
        );
        Some(SearchParams {
            grid: grid::Grid::new(self.domain_min, cell, size, self.periodic)?,
            h: self.h,
            h_multiplier: h_multiplier(self.kernel),
            eps_min_dis: self.eps_min_dis,
            box_dims: dims,
            compiled_quirks: false,
        })
    }

    /// The box length of each periodic axis, zero on the others.
    fn periods(&self) -> Vec3 {
        let dims = self.domain_max - self.domain_min;
        let pick = |on: bool, l: f64| if on { l } else { 0. };
        Vec3::new(
            pick(self.periodic[0], dims.x),
            pick(self.periodic[1], dims.y),
            pick(self.periodic[2], dims.z),
        )
    }

    fn boundary(&self) -> boundary::Params {
        boundary::Params {
            kernel: self.kernel,
            h: self.h,
            h_multiplier: h_multiplier(self.kernel),
            eps_min_dis: self.eps_min_dis,
            gravity: self.gravity,
            eos: self.eos,
            rho0: self.rho0,
            sound_speed: self.sound_speed,
            base_pressure: self.base_pressure,
            periods: self.periods(),
        }
    }

    fn cfd(&self, mass: f64) -> cfd::Params {
        cfd::Params {
            kernel: self.kernel,
            viscosity: self.viscosity,
            use_delta_sph: self.use_delta_sph,
            consistent_gradient: self.consistent_gradient,
            consistent_laplacian: self.consistent_laplacian,
            h: self.h,
            h_multiplier: h_multiplier(self.kernel),
            marker_mass: mass,
            volume0: self.d0 * self.d0 * self.d0,
            rho0: self.rho0,
            mu0: self.mu0,
            sound_speed: self.sound_speed,
            density_delta: self.density_delta,
            eps_min_dis: self.eps_min_dis,
            artificial_viscosity: self.artificial_viscosity,
            free_surface_threshold: self.free_surface_threshold,
            gravity: self.gravity,
            body_force: self.body_force,
            periods: self.periods(),
        }
    }

    fn crm(&self, mass: f64) -> crm::Params {
        let g = &self.granular;
        let (e, nu) = (g.young_modulus, g.poisson_ratio);
        crm::Params {
            rheology: g.rheology,
            viscosity: self.viscosity,
            kernel: self.kernel,
            use_delta_sph: self.use_delta_sph,
            d0: self.d0,
            h: self.h,
            h_multiplier: h_multiplier(self.kernel),
            marker_mass: mass,
            rho0: self.rho0,
            sound_speed: self.sound_speed,
            density_delta: self.density_delta,
            eps_min_dis: self.eps_min_dis,
            artificial_viscosity: self.artificial_viscosity,
            g_shear: e / (2. * (1. + nu)),
            k_bulk: e / (3. * (1. - 2. * nu)),
            poisson: nu,
            mu_fric_s: g.mu_fric_s,
            mu_fric_2: g.mu_fric_2,
            mu_i0: g.mu_i0,
            ave_diam: g.average_diameter,
            cohesion: g.cohesion,
            mcc_m: g.mcc_m,
            mcc_kappa: g.mcc_kappa,
            mcc_lambda: g.mcc_lambda,
            free_surface_threshold: self.free_surface_threshold,
            gravity: self.gravity,
            body_force: self.body_force,
            periods: self.periods(),
        }
    }

    /// This configuration with the shifting `method` and the coefficients that it has.
    fn with_shifting(&self, method: shifting::Method) -> Self {
        let v = self.shifting.map_or([0.; 6], |s| s.1);
        Self {
            shifting: Some((method, v)),
            ..*self
        }
    }

    fn shifting(&self, mass: f64, dt: f64) -> Option<shifting::Params> {
        self.shifting.map(|(method, v)| shifting::Params {
            method,
            kernel: self.kernel,
            h: self.h,
            h_multiplier: h_multiplier(self.kernel),
            d0: self.d0,
            marker_mass: mass,
            eps_min_dis: self.eps_min_dis,
            xsph_eps: v[0],
            ppst_push: v[1],
            ppst_pull: v[2],
            diffusion_a: v[3],
            afsm: v[4],
            afst: v[5],
            dt,
            periods: self.periods(),
            compiled_quirks: false,
        })
    }
}

/// The initial state of a particle: velocity (m/s), density (kg/m^3), pressure (Pa), viscosity
/// (Pa s), the initial stress (Pa, CRM): its diagonal XX, YY, ZZ and XY, XZ, YZ, and the MCC
/// consolidation pressure (Pa).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Particle {
    pub position: Vec3,
    pub velocity: Vec3,
    pub density: f64,
    pub pressure: f64,
    pub viscosity: f64,
    pub tau_diag: Vec3,
    pub tau_off: Vec3,
    pub consolidation_pressure: f64,
}

impl Particle {
    /// The particle at `position` (m) with the state of a `ParticlePropertiesCallback`.
    pub fn at(position: Vec3, s: problem::ParticleState) -> Self {
        Self {
            position,
            velocity: s.velocity,
            density: s.density,
            pressure: s.pressure,
            viscosity: s.viscosity,
            tau_diag: Vec3::splat(s.tau_diag),
            tau_off: Vec3::ZERO,
            consolidation_pressure: s.consolidation_pressure,
        }
    }
}

/// The arrays of one particle after `FsiDataManager::AddSphParticle`.
struct ParticleRow {
    velocity: Vec3,
    rho_pres_mu: [f64; 4],
    tau: [Vec3; 3],
}

impl System {
    /// `ChFsiFluidSystemSPH::Initialize`: the particle mass is the kernel sum of
    /// [super::problem::marker_mass]. The particles take their state as
    /// `FsiDataManager::AddSphParticle` stores it (the MCC specific volume from the
    /// consolidation pressure); the wall markers have the reference density and the base
    /// pressure (`AddBceMarker`). None for invalid parameters or input, more than
    /// [MAX_MARKERS] markers, or a domain without a whole cell of the support radius per axis
    /// (three on a periodic axis).
    pub fn new(config: Config, particles: &[Particle], walls: &[Vec3]) -> Option<Self> {
        Self::create(config, particles, walls, false)
    }

    fn marker_limit(large_coupling: bool) -> usize {
        if large_coupling {
            MAX_MARKERS.max(COUPLED_MARKERS)
        } else {
            MAX_MARKERS
        }
    }

    fn create(
        config: Config,
        particles: &[Particle],
        walls: &[Vec3],
        large_coupling: bool,
    ) -> Option<Self> {
        let search = config.search()?;
        if !config.valid()
            || particles.len().checked_add(walls.len())? > Self::marker_limit(large_coupling)
            || walls.iter().any(|w| !w.is_finite())
        {
            return None;
        }
        let mass = super::problem::marker_mass(config.kernel, config.d0, config.h, config.rho0)?;
        let mcc = config.problem == Problem::Crm && config.granular.rheology == Rheology::Mcc;
        let mut state = Arrays::default();
        for p in particles {
            let r = config.particle_row(p)?;
            state.push(p.position, r.velocity, r.rho_pres_mu, r.tau);
        }
        let wall_tau = [
            Vec3::ZERO,
            Vec3::ZERO,
            if mcc {
                Vec3::new(1e3, 0., 0.)
            } else {
                Vec3::ZERO
            },
        ];
        for &w in walls {
            state.push(
                w,
                Vec3::ZERO,
                [config.rho0, config.base_pressure, config.mu0, 0.],
                wall_tau,
            );
        }
        Some(Self {
            config,
            // A system made from explicit particles has no position callback.
            // Use the default C++ Cam-Clay initializer for new positions.
            mcc_initial: mcc.then_some(ParticleProperties {
                density: config.rho0,
                viscosity: config.mu0,
                sound_speed: config.sound_speed,
                gravity: config.gravity,
                zero_height: None,
                velocity: None,
                mcc_spacing: Some(config.d0),
                base_pressure: config.base_pressure,
            }),
            large_coupling,
            marker_mass: mass,
            derivatives: vec![Vec3::ZERO; state.len()],
            free_surface: vec![false; state.len()],
            strain: Vec::new(),
            active: 0,
            num_fluid: particles.len(),
            num_wall: walls.len(),
            state,
            bodies: Vec::new(),
            meshes_1d: Vec::new(),
            meshes_2d: Vec::new(),
            directions: NodeDirections::None,
            pattern_1d: (CablePattern::Full, false),
            pattern_2d: (ShellPattern::Centered, false),
            layers: 3,
            time: 0.,
            loads: Vec::new(),
            search,
            compiled_quirks: false,
            density_counter: 0,
            frame: 0,
            neighbors: None,
            search_activity: Vec::new(),
            listed: 0,
            default_box: None,
            free_flow_duration: 0.,
            time_step_limits: (f64::MAX, f64::MAX),
            step_log: QuantityLogger::default(),
        })
    }

    /// `ChFsiFluidSystemSPH::SetComputationalDomain` on an initialized system
    /// (`ApplyComputationalDomain`): only a translation is accepted, each extent unchanged to
    /// 1e-5 relative. The origin of the neighbor-search grid moves; its cell count and cell size
    /// stay those of the initialization. Returns false, with the system unchanged, otherwise.
    pub fn set_domain(&mut self, min: Vec3, max: Vec3) -> bool {
        let (old, new) = (self.config.domain_max - self.config.domain_min, max - min);
        let same = |a: f64, b: f64| (b - a).abs() <= 1e-5 * a;
        if !(min.is_finite() && max.is_finite())
            || !(same(old.x, new.x) && same(old.y, new.y) && same(old.z, new.z))
        {
            return false;
        }
        let Some(grid) = self.search.grid.translated(min) else {
            return false;
        };
        self.search.grid = grid;
        self.search.box_dims = new;
        self.config.domain_min = min;
        self.config.domain_max = max;
        self.neighbors = None;
        true
    }

    /// The moving patch of `CRMTerrain::Synchronize` on the marker state: `BCEShift` moves the
    /// wall markers by `wall_shift` (m, `SphParticleRelocator::Shift`), `SPHMoveAABB2AABB` moves
    /// the fluid particles inside the closed box `src_min`..`src_max` onto the grid points of
    /// `dest` at `spacing` (m, [relocator::move_aabb_to_aabb]), and the computational domain
    /// translates by `wall_shift` ([Self::set_domain]). The moved markers get zero velocity,
    /// pressure and stress. The reference density and viscosity come from the relocator.
    /// Cam-Clay particles take their initial pcEvSv at the destination. `compiled_quirks` keeps the
    /// results of the last force evaluation in their old order, as compiled. Returns the number of
    /// moved particles, or None, with the system unchanged, for the input that the relocator
    /// rejects.
    ///
    /// [relocator::move_aabb_to_aabb]: super::relocator::move_aabb_to_aabb
    pub fn move_patch(
        &mut self,
        wall_shift: Vec3,
        src_min: Vec3,
        src_max: Vec3,
        dest: crate::geometry::IntAabb,
        spacing: f64,
        compiled_quirks: bool,
    ) -> Option<usize> {
        let (min, max) = (
            self.config.domain_min + wall_shift,
            self.config.domain_max + wall_shift,
        );
        let mut next = self.clone();
        let moved = next.move_particles(src_min, src_max, dest, spacing, compiled_quirks)?;
        if !next.shift_walls(wall_shift) || !next.set_domain(min, max) {
            return None;
        }
        *self = next;
        Some(moved)
    }

    // Evaluate the destination states before changing the marker arrays.
    fn relocated_markers(
        &self,
        first: usize,
        targets: impl Iterator<Item = Vec3>,
    ) -> Option<Vec<(Vec3, Vec3)>> {
        let initial = self.mcc_initial.filter(|_| first < self.num_fluid);
        targets
            .map(|position| {
                if !position.is_finite() {
                    return None;
                }
                let pc_ev_sv = match initial {
                    Some(props) => {
                        let initial = props.state(position)?;
                        self.config.initial_cam_clay_state(
                            initial.pressure,
                            initial.consolidation_pressure,
                        )?
                    }
                    None => Vec3::ZERO,
                };
                Some((position, pc_ev_sv))
            })
            .collect()
    }

    fn reset_marker(&mut self, i: usize, (position, pc_ev_sv): (Vec3, Vec3)) {
        let (a, c) = (&mut self.state, &self.config);
        a.position[i] = position;
        a.velocity[i] = Vec3::ZERO;
        a.rho_pres_mu[i] = [c.rho0, 0., c.mu0, a.rho_pres_mu[i][3]];
        a.tau_diag[i] = Vec3::ZERO;
        a.tau_off[i] = Vec3::ZERO;
        a.pc_ev_sv[i] = pc_ev_sv;
    }

    /// Give fluid particle `i` the state of `FsiDataManager::AddSphParticle`. False, with the
    /// system unchanged, for no such particle or a state that [Self::new] refuses.
    pub fn set_particle(&mut self, i: usize, particle: &Particle) -> bool {
        if i >= self.num_fluid {
            return false;
        }
        let Some(r) = self.config.particle_row(particle) else {
            return false;
        };
        let a = &mut self.state;
        a.position[i] = particle.position;
        a.velocity[i] = r.velocity;
        a.rho_pres_mu[i] = r.rho_pres_mu;
        [a.tau_diag[i], a.tau_off[i], a.pc_ev_sv[i]] = r.tau;
        self.neighbors = None;
        true
    }

    /// `ChFsiProblemSPH::BCEShift`: move the wall markers by `shift` (m) and reset them as
    /// [Self::move_patch] does; the computational domain stays. False, with the system unchanged,
    /// for a value that is not finite.
    pub fn shift_walls(&mut self, shift: Vec3) -> bool {
        self.shift_range(self.num_fluid..self.num_fluid + self.num_wall, shift)
    }

    /// `ChFsiProblemSPH::SPHShift`: move every fluid particle by `shift` (m), otherwise as
    /// [Self::shift_walls].
    pub fn shift_particles(&mut self, shift: Vec3) -> bool {
        self.shift_range(0..self.num_fluid, shift)
    }

    // SphParticleRelocator::Shift of the markers in `range`.
    fn shift_range(&mut self, range: std::ops::Range<usize>, shift: Vec3) -> bool {
        let targets = self.state.position[range.clone()]
            .iter()
            .map(|&p| p + shift);
        let Some(markers) = self.relocated_markers(range.start, targets) else {
            return false;
        };
        for (i, marker) in range.zip(markers) {
            self.reset_marker(i, marker);
        }
        self.neighbors = None;
        true
    }

    /// `ChFsiProblemSPH::SPHMoveAABB2AABB`: move the fluid particles inside the closed box `src_min`
    /// to `src_max` (m) onto the grid points of `dest` at `spacing` (m) and reset them as
    /// [Self::move_patch] does. The moved particles come first afterwards. Returns their number, or
    /// None, with the system unchanged, for the input that the relocator rejects.
    pub fn move_particles(
        &mut self,
        src_min: Vec3,
        src_max: Vec3,
        dest: crate::geometry::IntAabb,
        spacing: f64,
        compiled_quirks: bool,
    ) -> Option<usize> {
        let fluid = 0..self.num_fluid;
        self.move_range(fluid, [src_min, src_max], dest, spacing, compiled_quirks)
    }

    /// `SphParticleRelocator::MoveAABB2AABB` with `MarkerType::BCE_WALL`: as
    /// [Self::move_particles] for the wall markers. The moved ones come first among the walls.
    pub fn move_walls(
        &mut self,
        src_min: Vec3,
        src_max: Vec3,
        dest: crate::geometry::IntAabb,
        spacing: f64,
        compiled_quirks: bool,
    ) -> Option<usize> {
        let walls = self.num_fluid..self.num_fluid + self.num_wall;
        self.move_range(walls, [src_min, src_max], dest, spacing, compiled_quirks)
    }

    fn move_range(
        &mut self,
        range: std::ops::Range<usize>,
        [src_min, src_max]: [Vec3; 2],
        dest: crate::geometry::IntAabb,
        spacing: f64,
        compiled_quirks: bool,
    ) -> Option<usize> {
        use super::relocator;
        let first = range.start;
        let (mut order, moved) =
            relocator::move_plan(&self.state.position[range], src_min, src_max, dest, spacing)?;
        order.iter_mut().for_each(|i| *i += first);
        let target = |k: usize| relocator::grid_point(k, dest, spacing);
        let markers = self.relocated_markers(first, (0..moved).map(target))?;
        let old = self.state.clone();
        let a = &mut self.state;
        for (k, &i) in (first..).zip(&order) {
            a.position[k] = old.position[i];
            a.velocity[k] = old.velocity[i];
            a.rho_pres_mu[k] = old.rho_pres_mu[i];
            a.tau_diag[k] = old.tau_diag[i];
            a.tau_off[k] = old.tau_off[i];
            a.pc_ev_sv[k] = old.pc_ev_sv[i];
        }
        // The C++ leaves the results of the last force evaluation in the old order.
        if !compiled_quirks {
            let (rates, flags) = (self.derivatives.clone(), self.free_surface.clone());
            for (k, &i) in (first..).zip(&order) {
                self.derivatives[k] = rates[i];
                self.free_surface[k] = flags[i];
            }
            let strain = self.strain.clone();
            if !strain.is_empty() {
                for (k, &i) in (first..).zip(&order) {
                    self.strain[k] = strain[i];
                }
            }
        }
        for (i, marker) in (first..).zip(markers) {
            self.reset_marker(i, marker);
        }
        self.neighbors = None;
        Some(moved)
    }

    /// `ChFsiProblemSPH::WriteReconstructedSurface(dir, name, quiet)`: the file `dir/name.json` with
    /// the particle positions and the command that writes the surface to `dir/name.obj`, both as
    /// (name, text) and text. `settings` are those of `SetSplashsurfParameters`; the particle radius
    /// is half the spacing, as `Initialize` sets it. The C++ starts the command; here it is returned.
    pub fn reconstructed_surface(
        &self,
        settings: &super::splashsurf::Splashsurf,
        executable: &str,
        dir: &str,
        name: &str,
        quiet: bool,
    ) -> Option<((String, String), String)> {
        let path = |extension: &str| format!("{dir}/{name}.{extension}");
        let settings = super::splashsurf::Splashsurf {
            radius: self.config.d0 / 2.,
            ..settings.clone()
        };
        let input = path("json");
        let command = settings.command(executable, &input, &path("obj"), quiet)?;
        let points = &self.state.position[..self.num_fluid];
        let file = super::splashsurf::particle_file_json(points)?;
        Some(((input, file), command))
    }

    /// `ChFsiFluidSystemSPH::AddRigidBody` with its BCE markers: `local` holds the marker
    /// positions in the body frame (m), `state` the body state. Returns the body index, or None
    /// (system unchanged) for non-finite input, no markers or too many markers.
    pub fn add_body(&mut self, local: &[Vec3], state: BodyState) -> Option<usize> {
        if local.is_empty()
            || local.len() > Self::marker_limit(self.large_coupling) - self.state.len()
            || local.iter().any(|p| !p.is_finite())
            || !body_state_valid(&state)
        {
            return None;
        }
        let at = self.state.len() - self.num_mesh_markers();
        if !self.insert_bce(at, local.len(), 1.) {
            return None;
        }
        let id = self.bodies.len();
        self.bodies.push(Body {
            local: local.to_vec(),
            state,
            active_box: None,
        });
        self.loads.push((Vec3::ZERO, Vec3::ZERO));
        self.place_body(id);
        Some(id)
    }

    /// Set the state of a body for the next step (`ExchangeSolidStates` and
    /// `UpdateBodyMarkerState_D`). False (system unchanged) for an unknown body or a
    /// non-finite state.
    pub fn set_body_state(&mut self, id: usize, state: BodyState) -> bool {
        if id >= self.bodies.len() || !body_state_valid(&state) {
            return false;
        }
        self.bodies[id].state = state;
        self.place_body(id);
        true
    }

    /// `GetNumBCE`: the number of BCE markers of body `id`.
    pub fn num_body_markers(&self, id: usize) -> Option<usize> {
        self.bodies.get(id).map(|b| b.local.len())
    }

    fn body_range(&self, id: usize) -> std::ops::Range<usize> {
        let start = self.num_fluid
            + self.num_wall
            + self.bodies[..id]
                .iter()
                .map(|b| b.local.len())
                .sum::<usize>();
        start..start + self.bodies[id].local.len()
    }

    // UpdateBodyMarkerState_D: position and velocity of each marker from the body state, turned
    // into absolute axes by the rows of RotationMatrixFromQuaternion.
    fn place_body(&mut self, id: usize) {
        let range = self.body_range(id);
        let b = &self.bodies[id];
        let turn = turn_by(b.state.orientation);
        for (k, &local) in range.zip(&b.local) {
            self.state.position[k] = b.state.position + turn(local);
            self.state.velocity[k] = b.state.velocity + turn(b.state.angular_velocity.cross(local));
        }
    }

    pub fn config(&self) -> &Config {
        &self.config
    }

    /// `ChFsiFluidSystemSPH::SetGravitationalAcceleration` (m/s²): the gravity of the following
    /// steps (the initial depth pressure keeps the gravity it was built with). False, unchanged,
    /// for a non-finite vector.
    pub fn set_gravity(&mut self, gravity: Vec3) -> bool {
        let ok = gravity.is_finite();
        if ok {
            self.config.gravity = gravity;
        }
        ok
    }

    /// `ChFsiFluidSystemSPH::SetBoundaryType`. Returns false once a step has run (unchanged): the
    /// C++ takes the call only before `Initialize`.
    pub fn set_boundary_method(&mut self, method: Method) -> bool {
        if self.frame != 0 {
            return false;
        }
        self.config.boundary_method = method;
        true
    }

    /// `ChFsiFluidSystemSPH::SetConsistentDerivativeDiscretization`. Returns false once a step has
    /// run (unchanged), as [Self::set_boundary_method].
    pub fn set_consistent_discretization(&mut self, gradient: bool, laplacian: bool) -> bool {
        if self.frame != 0 {
            return false;
        }
        self.config.consistent_gradient = gradient;
        self.config.consistent_laplacian = laplacian;
        true
    }

    /// `use_variable_time_step` of `ChFsiParamsSPH`: [Self::current_step_size] follows the flow.
    pub fn set_variable_time_step(&mut self, on: bool) {
        self.config.variable_time_step = on;
    }

    /// The least Courant-viscous and acceleration time steps of the fluid markers in the last
    /// force evaluation of the last step (s), `h / (c + max |v_ij . r_ij| / |r_ij|)` and
    /// `sqrt(h / |dv/dt|)`; the largest float before a step and for the implicit step.
    pub fn time_step_limits(&self) -> (f64, f64) {
        self.time_step_limits
    }

    /// `GetCurrentStepSize` with the variable time step: `computeTimeStep`, 0.3 times the smaller
    /// of [Self::time_step_limits], from the second step on; None with the fixed step or before the
    /// first step (the caller's fixed step applies).
    pub fn current_step_size(&self) -> Option<f64> {
        let (c, a) = self.time_step_limits;
        (self.config.variable_time_step && self.frame != 0).then(|| 0.3 * c.min(a))
    }

    /// [Self::current_step_size] for the step that follows. A computed step size and its two limits
    /// go to [Self::step_log], as `computeTimeStep` logs them; past `logging::MAX_VALUES` values the
    /// log keeps what it has.
    pub fn next_step_size(&mut self) -> Option<f64> {
        let step = self.current_step_size()?;
        let (c, a) = self.time_step_limits;
        self.step_log.add_time_steps([step, c, a]);
        Some(step)
    }

    /// `CheckSPHParameters` of `Initialize`: the warnings about the settings of this system.
    pub fn check_parameters(&self) -> Result<Vec<String>, String> {
        self.config.checked(self.layers as u32).check()
    }

    /// The log of [Self::next_step_size]: `stats_text` is `ChFsiFluidSystemSPH::PrintStats` and
    /// `time_steps_text` is `PrintTimeSteps`.
    pub fn step_log(&self) -> &QuantityLogger {
        &self.step_log
    }

    /// `ChFsiFluidSystemSPH::SetActiveDomain`: the active box of every body and mesh node
    /// without its own box, `box_dim` (m) centered on the body reference frame or the node. False, unchanged, for a negative or
    /// non-finite size.
    pub fn set_active_domain(&mut self, box_dim: Vec3) -> bool {
        let ok = box_dim.is_finite() && box_dim.x >= 0. && box_dim.y >= 0. && box_dim.z >= 0.;
        if ok {
            self.default_box = Some(box_dim);
            self.neighbors = None;
        }
        ok
    }

    /// `ChFsiFluidSystemSPH::SetActiveDomainBody`: the active box of body `id` in its frame (m).
    /// False, unchanged, for an unknown body or an inverted or non-finite box.
    pub fn set_active_domain_body(&mut self, id: usize, min: Vec3, max: Vec3) -> bool {
        let slot = self.bodies.get_mut(id).map(|b| &mut b.active_box);
        set_box(slot, min, max) && self.forget_neighbors()
    }

    /// `ChFsiFluidSystemSPH::SetFreeFlowDuration` (s): every particle stays active before it.
    /// False, unchanged, for a negative or non-finite duration.
    pub fn set_free_flow_duration(&mut self, duration: f64) -> bool {
        let ok = duration.is_finite() && duration >= 0.;
        if ok {
            self.free_flow_duration = duration;
        }
        ok
    }

    /// `ChFsiFluidSystemSPH::GetParams().free_flow_duration` (s).
    pub fn free_flow_duration(&self) -> f64 {
        self.free_flow_duration
    }

    /// The boxes of [System::set_active_domain_body], or of [System::set_active_domain] for a body
    /// without one, about the position of each body; its index is the tag. Bodies without a box
    /// are left out.
    pub fn active_boxes(&self) -> Vec<super::view::ActiveBox> {
        let default = self.default_box.map(|d| (d * -0.5, d * 0.5));
        let of = |(id, b): (usize, &Body)| {
            let (min, max) = b.active_box.or(default)?;
            Some(super::view::ActiveBox {
                body: b.state.position,
                bounds: crate::geometry::Aabb { min, max },
                tag: id as i32,
            })
        };
        self.bodies.iter().enumerate().filter_map(of).collect()
    }

    /// The active domains in absolute axes (`UpdateActiveDomains` with `TransformAABB`), one per
    /// body, then one per node of the 1-D and of the 2-D meshes, the extended box grown by
    /// 2 h_multiplier h; None without any active box.
    pub fn active_domains(&self) -> Option<Vec<dynamics::ActiveDomain>> {
        let default = self.default_box.map(|d| (d * -0.5, d * 0.5));
        let local: Vec<Option<(Vec3, Vec3)>> = (self.bodies.iter())
            .map(|b| b.active_box.or(default))
            .collect();
        let one = (self.meshes_1d.iter()).map(|m| (m.active_box.or(default), m.nodes()));
        let two = (self.meshes_2d.iter()).map(|m| (m.active_box.or(default), m.nodes()));
        let nodes: Vec<_> = one.chain(two).collect();
        if local.iter().all(Option::is_none) && nodes.iter().all(|n| n.0.is_none()) {
            return None;
        }
        let envelope = Vec3::splat(2. * h_multiplier(self.config.kernel) * self.config.h);
        let none = || dynamics::ActiveDomain {
            inverted: true,
            ..Default::default()
        };
        let of_nodes = nodes.into_iter().flat_map(|(l, nodes)| {
            nodes.iter().map(move |&p| match l {
                None => none(),
                Some((lo, hi)) => dynamics::ActiveDomain {
                    inverted: false,
                    active_min: lo + p,
                    active_max: hi + p,
                    extended_min: lo - envelope + p,
                    extended_max: hi + envelope + p,
                },
            })
        });
        Some(
            self.bodies
                .iter()
                .zip(local)
                .map(|(b, l)| match l {
                    None => none(),
                    Some((lo, hi)) => {
                        let (active_min, active_max) = transform_aabb(lo, hi, &b.state);
                        let (extended_min, extended_max) =
                            transform_aabb(lo - envelope, hi + envelope, &b.state);
                        dynamics::ActiveDomain {
                            inverted: false,
                            active_min,
                            active_max,
                            extended_min,
                            extended_max,
                        }
                    }
                })
                .chain(of_nodes)
                .collect(),
        )
    }

    /// UpdateActivityD on `m` at the start of a step: the activity and extended activity of each
    /// marker (1, 0 asleep, -1 outside the domain); sleeping and outside markers lose their
    /// velocity. A fluid marker strictly more than `40 * h` outside the domain along a
    /// non-periodic axis returns `Err(SearchError::OutOfDomain(index))`.
    fn update_activity(&self, m: &mut Arrays) -> Result<Vec<(i32, i32)>, grid::SearchError> {
        let c = &self.config;
        let domain = dynamics::Domain {
            origin: c.domain_min,
            dims: c.domain_max - c.domain_min,
            periodic: c.periodic,
            free_flow_duration: self.free_flow_duration,
        };
        let domains = self.active_domains();
        let mut activity = Vec::with_capacity(m.len());
        for i in 0..m.len() {
            let mut marker = dynamics::Marker {
                position: m.position[i],
                velocity: m.velocity[i],
                rho_pres_mu: m.rho_pres_mu[i],
            };
            let a = dynamics::update_activity(&mut marker, &domain, domains.as_deref(), self.time);
            if dynamics::exceeds_domain_margin(&marker, &domain, c.h) {
                return Err(grid::SearchError::OutOfDomain(i as u32));
            }
            m.velocity[i] = marker.velocity;
            activity.push(a);
        }
        Ok(activity)
    }

    /// Integrate the Cam-Clay specific volume of the RK2 stages as compiled. `CrmCalcRHS_D`
    /// stores the volumetric strain rate in `pcEvSv.y` of the array that it evaluates
    /// (SphForceWCSPH.cu:1293), and `TauEulerStep` reads `pcEvSv.y` of the array that it steps.
    /// `DoStepDynamics` copies `y_tmp` before it evaluates `y` (SphFluidDynamics.cu:140-143), so
    /// the half step reads the rate of the previous step and the full step the rate of the
    /// first evaluation, against its comment `y_{n+1} = y_n + h f(t_n + h/2, K1)`. By default each
    /// stage reads the rate of the evaluation whose rates it applies, as the comment says. The
    /// Euler scheme is the same either way. The quirks also skip the density write of a
    /// re-initialisation at a non-zero counter, as compiled (see the module documentation), and
    /// the periodic wrap after the last stage of SYMPLECTIC, which the C++ leaves out
    /// (SphFluidDynamics.cu:164): a particle that crosses a periodic side then stays outside the
    /// domain, and only the half step of the next step sees it wrapped.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The particle mass (kg).
    pub fn marker_mass(&self) -> f64 {
        self.marker_mass
    }

    pub fn time(&self) -> f64 {
        self.time
    }

    pub fn num_fluid(&self) -> usize {
        self.num_fluid
    }

    pub fn num_wall(&self) -> usize {
        self.num_wall
    }

    pub fn num_bodies(&self) -> usize {
        self.bodies.len()
    }

    /// The marker state in original order.
    pub fn state(&self) -> &Arrays {
        &self.state
    }

    /// Force (N) and torque about the body position (N m) of the last force evaluation of the
    /// last step (`OnExchangeSolidForces`), zero before the first step.
    pub fn body_load(&self, id: usize) -> Option<(Vec3, Vec3)> {
        self.loads.get(id).copied()
    }

    /// The markers of each kind.
    pub fn counts(&self) -> output::Counts {
        output::Counts {
            fluid: self.num_fluid,
            walls: self.num_wall,
            bodies: self.solids().len() - self.num_mesh_markers(),
            meshes: self.num_mesh_markers(),
        }
    }

    /// `SphBceManager::GetSolidMarkerAccelerations`: the accelerations (m/s²) of the markers on
    /// bodies, cables and shells, in this order, from the present states of the solids.
    pub fn solid_accelerations(&self) -> Vec<Vec3> {
        let mut acc = Vec::with_capacity(self.solids().len());
        // CalcRigidBceAcceleration_D: the centripetal term first, then the tangential one.
        for body in &self.bodies {
            let b = &body.state;
            let (turn, w) = (turn_by(b.orientation), b.angular_velocity);
            acc.extend(body.local.iter().map(|&local| {
                b.acceleration
                    + turn(w.cross(w.cross(local)))
                    + turn(b.angular_acceleration.cross(local))
            }));
        }
        acc.extend(self.meshes_1d.iter().flat_map(Mesh::accelerations));
        acc.extend(self.meshes_2d.iter().flat_map(Mesh::accelerations));
        acc
    }

    /// `ChFsiFluidSystemSPH::GetParticleAccelerations`: the accelerations (m/s²) of the markers of
    /// `group`: of the SPH particles in the last force evaluation (zero before the first step), zero
    /// on the fixed walls, and [System::solid_accelerations] for the others.
    pub fn accelerations(&self, group: MarkerGroup) -> Vec<Vec3> {
        let implicit = matches!(self.config.integrator, Integrator::Implicit(_));
        let mut acc = output::accelerations(
            &self.derivatives,
            group,
            self.counts(),
            self.marker_mass,
            implicit,
        )
        .unwrap_or_default();
        // The markers on solids are the last ones of both groups that hold them.
        let on_solids = self.solids().len();
        if group != MarkerGroup::Fluid && acc.len() >= on_solids {
            let at = acc.len() - on_solids;
            acc[at..].copy_from_slice(&self.solid_accelerations());
        }
        acc
    }

    /// `ChFsiFluidSystemSPH::GetParticleForces`: the forces (N) on the markers of `group` in the last
    /// force evaluation, zero on the fixed walls and before the first step.
    pub fn forces(&self, group: MarkerGroup) -> Vec<Vec3> {
        let implicit = matches!(self.config.integrator, Integrator::Implicit(_));
        output::forces(
            &self.derivatives,
            group,
            self.counts(),
            self.marker_mass,
            implicit,
        )
        .unwrap_or_default()
    }

    /// `ChFsiFluidSystemSPH::FindParticlesInBox`: the indices in [System::state] of the markers of
    /// `group` inside a box ([output::find_in_box]).
    pub fn find_particles_in_box(
        &self,
        group: MarkerGroup,
        frame: Frame,
        size: Vec3,
    ) -> Option<Vec<usize>> {
        let range = self.counts().range(group)?;
        output::find_in_box(&self.state.position, range, frame, size)
    }

    /// `ChFsiFluidSystemSPH::GetFreeSurfaceFlags`: for each marker of `group`, whether the divergence of
    /// the position field in the last force evaluation of an explicit scheme was below
    /// [Config::free_surface_threshold]. False for boundary markers, for particles that are not
    /// active, for the implicit scheme and before the first step.
    pub fn free_surface_flags(&self, group: MarkerGroup) -> Vec<bool> {
        let range = self.counts().range(group);
        let flags = range.and_then(|r| self.free_surface.get(r));
        flags.map_or(Vec::new(), <[bool]>::to_vec)
    }

    /// `ChFsiFluidSystemSPH::WriteParticleFile`: the text of [output::particle_file_csv] for the fluid
    /// particles.
    pub fn particle_file(&self) -> Option<String> {
        output::particle_file_csv(&self.state, 0..self.num_fluid)
    }

    /// `sr_tau_I_mu_i_Original` of the implicit scheme: the strain rate (1/s) at the start of the
    /// last step, the norm of the shear stress (Pa), and the inertia number and the friction, which
    /// no kernel writes. Zeros before the first step; None for an explicit scheme. The compiled
    /// step computes the strain rate with a non-Newtonian law only, which no setter turns on: with
    /// [System::set_compiled_quirks] it stays zero.
    pub fn strain_state(&self) -> Option<Vec<[f64; 4]>> {
        let implicit = matches!(self.config.integrator, Integrator::Implicit(_));
        implicit.then(|| {
            let mut strain = self.strain.clone();
            strain.resize(self.state.len(), [0.; 4]);
            strain
        })
    }

    /// `numActiveParticles` and `numExtendedParticles` of the last step: the markers inside the
    /// active boxes of the solids, which move, and those inside the extended boxes, which take part
    /// in the neighbor search. Zero before the first step. The C++ declares the first number and
    /// never sets it.
    pub fn active_counts(&self) -> (usize, usize) {
        (self.active, self.listed)
    }

    /// The texts of the implicit step of `record` ([super::isph::StepText]) for the characteristic
    /// length (m) of the Reynolds number and the seconds of its three stages. None for the record of
    /// an explicit step and for numbers that are not finite or negative.
    pub fn step_text(
        &self,
        record: &StepRecord,
        characteristic_length: f64,
        seconds: [f64; 3],
    ) -> Option<String> {
        let (predictor, pressure) = record.solves?;
        let (means, krylov) = record.means?;
        let valid = |x: f64| x.is_finite() && x >= 0.;
        let c = &self.config;
        let reynolds = characteristic_length * c.rho0 * means.max_velocity / c.mu0;
        if !valid(characteristic_length) || !seconds.into_iter().all(valid) || !valid(reynolds) {
            return None;
        }
        let counts = self.counts();
        let walls = counts.fluid + counts.walls;
        let text = super::isph::StepText {
            portion: [counts.fluid, walls, walls + counts.bodies, counts.total()?],
            predictor,
            pressure,
            krylov,
            density_error: record.density_error?,
            means,
            reynolds,
            seconds,
        };
        Some(text.text())
    }

    /// `ChFsiFluidSystemSPH::SaveParticleData`: the marker files of output frame
    /// `frame` ([output::marker_files]), with the quirks of [System::set_compiled_quirks]. The
    /// files of the implicit scheme also hold the columns of [System::strain_state].
    pub fn output_files(&self, level: OutputLevel, frame: u32) -> Option<Vec<(String, String)>> {
        output::marker_files(
            self.config.problem,
            level,
            &output::Markers {
                state: &self.state,
                acceleration: &self.derivatives,
                h: self.config.h,
                strain: self.strain_state().as_deref(),
            },
            self.counts(),
            frame,
            self.compiled_quirks,
        )
    }

    /// Advance by `dt` (s). On error the system is unchanged.
    pub fn step(&mut self, dt: f64) -> Result<(), Error> {
        self.step_recorded(dt).map(|_| ())
    }

    /// [System::step] with the intermediate results of the step.
    pub fn step_recorded(&mut self, dt: f64) -> Result<StepRecord, Error> {
        if !(dt.is_finite() && dt > 0.) {
            return Err(Error::InvalidInput);
        }
        let c = self.config;
        let n = self.state.len();
        let search = self.search;
        let fluid: Vec<bool> = self
            .state
            .rho_pres_mu
            .iter()
            .map(|r| super::is_fluid(r[3]))
            .collect();
        // UpdateActivity: the activity of each marker; the proximity search lists the markers of
        // extended activity 1 (fillActiveListD). A sleeping marker is a neighbor that does not
        // move; a marker outside the extended boxes or the domain takes no part in the step.
        let mut base = self.state.clone();
        let activity = self.update_activity(&mut base).map_err(Error::Search)?;
        let active: Vec<u32> = (0..n as u32)
            .filter(|&i| activity[i as usize].1 == 1)
            .collect();
        // SphForceISPH sizes and normalizes the pressure system for every marker.
        // A full halo is valid, but a truncated array would lose pressure rows.
        let implicit = matches!(c.integrator, Integrator::Implicit(_));
        if implicit && active.len() != n {
            return Err(Error::InvalidInput);
        }
        // The sorted activity bits are only populated by the search. Compare by
        // original index, since two markers can trade places with unchanged totals.
        // ISPH also steps halo velocities, so re-gather their zeroed inputs.
        let track = c.proximity_search_steps > 1 && self.active_domains().is_some();
        let refresh = track
            && (self.search_activity != activity
                || (implicit && activity.iter().any(|&(a, _)| a == 0)));
        // ProximitySearch at every num_proximity_search_steps-th step (or when forced); the
        // steps between keep the sorted order and the lists. The sorted arrays that the C++ keeps
        // equal the original ones gathered in that order: CopySortedToOriginal copies every field
        // back and UpdateBodyMarkerState places the body markers in both.
        let mut listed = self.listed;
        let nb = match &self.neighbors {
            Some(nb)
                if !refresh
                    && !self
                        .frame
                        .is_multiple_of(u64::from(c.proximity_search_steps)) =>
            {
                // UpdateActivityD zeroes the unsorted array. With no search,
                // listed markers retain their sorted velocities and the BCE
                // updates restore prescribed motion even for sleeping solids.
                if track {
                    for &id in &nb.order[..listed] {
                        let i = id as usize;
                        base.velocity[i] = self.state.velocity[i];
                    }
                }
                nb.clone()
            }
            _ => {
                listed = active.len();
                let search_fn = if self.large_coupling {
                    grid::coupled_search
                } else {
                    grid::neighbor_search
                };
                let mut nb =
                    search_fn(&search, &base.position, &fluid, &active).map_err(Error::Search)?;
                // The markers left out follow the listed ones, each with itself as its only
                // neighbor; they are restored after the step, as the C++ never copies them back.
                let mut listed = vec![false; n];
                for &i in &nb.order {
                    listed[i as usize] = true;
                }
                for i in (0..n as u32).filter(|&i| !listed[i as usize]) {
                    nb.list.push(nb.order.len() as u32);
                    nb.order.push(i);
                    nb.start.push(nb.list.len() as u32);
                }
                nb
            }
        };
        let order = &nb.order;
        let mut sorted_of = vec![0usize; n];
        for (k, &i) in order.iter().enumerate() {
            sorted_of[i as usize] = k;
        }
        if self.solids().any(|k| activity[k].1 != 1) {
            // CalcRigidForces_D and CalcMeshForces_D would read the sorted slot of a marker that is
            // not listed.
            return Err(Error::InvalidInput);
        }
        // EulerStep_D moves only the listed markers of activity 1 (activityIdentifierSortedD).
        let moving: Vec<bool> = order
            .iter()
            .enumerate()
            .map(|(k, &i)| k < listed && activity[i as usize].0 == 1)
            .collect();
        let mut y = base.gather(order);
        // updateBCEAcc: the accelerations of the markers on solids, zero for the others.
        let mut acc = vec![Vec3::ZERO; n];
        let (at_1d, at_2d) = self.mesh_starts();
        let at = n - self.solids().len();
        for (i, a) in self.solid_accelerations().into_iter().enumerate() {
            acc[sorted_of[at + i]] = a;
        }
        let mut record = StepRecord::default();
        // The time steps of the last force evaluation (none for the implicit step).
        let mut last_steps = vec![(f64::MAX, f64::MAX); n];
        let mut near_surface = vec![false; n];
        let mut counter = self.density_counter;
        let mut eval = |m: &mut Arrays, record: &mut StepRecord| -> Result<SortedRates, Error> {
            // ForceSPH: the re-initialisation passes the counter, not zero, to calcRho_kernel,
            // whose density write needs zero (SphForceWCSPH.cu:644, :655).
            if counter >= c.density_reinit_steps {
                if !self.compiled_quirks || counter == 0 {
                    self.reinitialize_density(m, &nb.start, &nb.list, dt)?;
                }
                counter = 0;
            }
            counter += 1;
            let r = self.force(m, &acc, &nb.start, &nb.list, dt)?;
            record.boundary.push(m.gather(&sorted_of_u32(&sorted_of)));
            record.rates.push(r.unsorted(&sorted_of));
            record.loads.push(self.loads_of(m, &r, &sorted_of));
            Ok(r)
        };
        let mut strain: Vec<[f64; 4]> = Vec::new();
        match c.integrator {
            Integrator::Implicit(s) => {
                if c.problem == Problem::Crm {
                    // CheckSPHParameters: "ISPH not supported for granular CRM problems."
                    return Err(Error::InvalidInput);
                }
                // BCE_Vel_Acc: zero for the walls, the rigid motion of the body for its markers, the
                // interpolated node motion for the markers of a mesh.
                let mut prescribed = vec![super::isph::Prescribed::default(); n];
                for (id, b) in self.bodies.iter().enumerate() {
                    for (k, &local) in self.body_range(id).zip(&b.local) {
                        prescribed[sorted_of[k]] = super::isph::Prescribed::rigid(&b.state, local);
                    }
                }
                for (m, at) in self.meshes_1d.iter().zip(&at_1d) {
                    for (i, p) in m.prescribed(self.compiled_quirks).enumerate() {
                        prescribed[sorted_of[at + i]] = p;
                    }
                }
                for (m, at) in self.meshes_2d.iter().zip(&at_2d) {
                    for (i, p) in m.prescribed(self.compiled_quirks).enumerate() {
                        prescribed[sorted_of[at + i]] = p;
                    }
                }
                let params = super::isph::Params {
                    kernel: c.kernel,
                    h: c.h,
                    h_multiplier: c.kernel.support(),
                    d0_multiplier: c.h / c.d0,
                    rho0: c.rho0,
                    marker_mass: self.marker_mass,
                    eps_min_dis: c.eps_min_dis,
                    gravity: c.gravity,
                    body_force: c.body_force,
                    base_pressure: c.base_pressure,
                    abs_tol: s.abs_tol,
                    max_iter: s.max_iter,
                    solver: s.solver,
                    rel_tol: s.rel_tol,
                    shifting_beta: s.shifting_beta,
                    xsph_eps: s.xsph_eps,
                    num_neighbors: super::problem::num_neighbors(c.kernel, c.d0, c.h),
                    density_projection: s.density_projection,
                    alpha: 1.2 * 0.01,
                    periods: c.periods(),
                };
                let mut markers = super::isph::Markers {
                    position: &mut y.position,
                    velocity: &mut y.velocity,
                    rho_pres_mu: &mut y.rho_pres_mu,
                };
                let out = super::isph::force(
                    &params,
                    &mut markers,
                    &prescribed,
                    &nb.start,
                    &nb.list,
                    dt,
                    self.compiled_quirks,
                )
                .map_err(Error::Implicit)?;
                self.apply_periodic(&mut y);
                let r = SortedRates {
                    deriv: out.deriv.iter().map(|f| [f.x, f.y, f.z, 0.]).collect(),
                    shift: vec![Vec3::ZERO; n],
                    d_tau_diag: vec![Vec3::ZERO; n],
                    d_tau_off: vec![Vec3::ZERO; n],
                    free_surface: vec![false; n],
                    volumetric_rate: vec![None; n],
                    time_steps: vec![(f64::MAX, f64::MAX); n],
                };
                record.rates.push(r.unsorted(&sorted_of));
                // CalcRigidForces_D sums derivVelRho without the marker mass for ISPH.
                let loads = (0..self.bodies.len())
                    .map(|id| {
                        let center = self.bodies[id].state.position;
                        let (mut f, mut t) = (Vec3::ZERO, Vec3::ZERO);
                        for k in self.body_range(id) {
                            let s = sorted_of[k];
                            f += out.deriv[s];
                            t += (y.position[s] - center).cross(out.deriv[s]);
                        }
                        (f, t)
                    })
                    .collect();
                record.loads.push(loads);
                record.solves = Some((out.predictor, out.pressure));
                record.density_error = Some(out.density_error);
                record.means = Some((out.means, out.krylov));
                strain = (0..n)
                    .map(|s| {
                        let shear = super::crm::sym_tensor_norm(y.tau_diag[s], y.tau_off[s]);
                        // Viscosity_correction runs with a non-Newtonian law only.
                        let rate = if self.compiled_quirks {
                            0.
                        } else {
                            out.strain_rate[s]
                        };
                        [rate, shear, 0., 0.]
                    })
                    .collect();
            }
            Integrator::Rk2 | Integrator::Symplectic => {
                let mut half = y.clone();
                let r1 = eval(&mut y, &mut record)?;
                self.euler(&mut half, &r1, 0.5 * dt, dynamics::Step::Euler, &moving)?;
                record.half_step = Some(half.gather(&sorted_of_u32(&sorted_of)));
                let r2 = eval(&mut half, &mut record)?;
                last_steps.clone_from(&r2.time_steps);
                near_surface.clone_from(&r2.free_surface);
                let last = if c.integrator == Integrator::Symplectic {
                    dynamics::Step::Midpoint
                } else {
                    dynamics::Step::Euler
                };
                self.euler(&mut y, &r2, dt, last, &moving)?;
            }
            Integrator::Euler => {
                let r1 = eval(&mut y, &mut record)?;
                last_steps.clone_from(&r1.time_steps);
                near_surface.clone_from(&r1.free_surface);
                self.euler(&mut y, &r1, dt, dynamics::Step::Euler, &moving)?;
            }
        }
        // OnExchangeSolidForces for the meshes.
        let mesh_forces = record
            .rates
            .last()
            .and_then(|r| self.forces_on_nodes(&r.deriv_vel_rho, implicit))
            .ok_or(Error::NotFinite)?;
        // CopySortedToOriginal(NON_SOLID) of the listed markers.
        let mut next = base;
        next.scatter(MarkerSet::NonSolid, &y, order, listed);
        // OnExchangeSolidStates: the markers of the bodies and meshes keep the boundary state of y,
        // at the pose of their solid, with the velocity that a sleeping marker lost for the step.
        for k in self.solids() {
            let s = sorted_of[k];
            next.velocity[k] = self.state.velocity[k];
            next.rho_pres_mu[k] = y.rho_pres_mu[s];
            next.tau_diag[k] = y.tau_diag[s];
            next.tau_off[k] = y.tau_off[s];
            next.pc_ev_sv[k] = y.pc_ev_sv[s];
        }
        // GetFreeSurfaceFlags: the active particles alone; a particle of the halo of an active domain
        // has too few neighbors for the test.
        self.free_surface.fill(false);
        for (k, &i) in order.iter().enumerate() {
            self.free_surface[i as usize] =
                near_surface[k] && moving[k] && is_fluid(y.rho_pres_mu[k][3]);
        }
        let order_listed = order[..listed].to_vec();
        self.state = next;
        self.density_counter = counter;
        self.frame += 1;
        // computeTimeStep over the listed markers: the least of each kind.
        self.time_step_limits = last_steps[..listed]
            .iter()
            .fold((f64::MAX, f64::MAX), |(c, a), &(x, y)| (c.min(x), a.min(y)));
        // The lists serve the steps up to the next search; with a search at every step they are
        // never read again, so the system does not hold them.
        self.neighbors = (c.proximity_search_steps > 1).then_some(nb);
        if track {
            self.search_activity = activity;
        }
        self.listed = listed;
        self.active = moving.iter().filter(|m| **m).count();
        if !strain.is_empty() {
            self.strain.resize(n, [0.; 4]);
            for (k, &i) in order_listed.iter().enumerate() {
                self.strain[i as usize] = strain[k];
            }
        }
        self.store_mesh_forces(mesh_forces);
        if let Some(last) = record.loads.last() {
            self.loads.clone_from(last);
        }
        // CopySortedToOriginal writes the derivatives of the listed markers only.
        if let Some(last) = record.rates.last() {
            for &i in &order_listed {
                let d = last.deriv_vel_rho[i as usize];
                self.derivatives[i as usize] = Vec3::new(d[0], d[1], d[2]);
            }
        }
        self.time += dt;
        Ok(record)
    }

    fn loads_of(&self, m: &Arrays, r: &SortedRates, sorted_of: &[usize]) -> Vec<(Vec3, Vec3)> {
        (0..self.bodies.len())
            .map(|id| {
                let center = self.bodies[id].state.position;
                let (mut f, mut t) = (Vec3::ZERO, Vec3::ZERO);
                for k in self.body_range(id) {
                    let s = sorted_of[k];
                    let d = r.deriv[s];
                    let force = Vec3::new(d[0], d[1], d[2]) * self.marker_mass;
                    f += force;
                    t += (m.position[s] - center).cross(force);
                }
                (f, t)
            })
            .collect()
    }

    // DensityReinitialization: the density of each fluid particle becomes the Shepard sum of
    // calcRho_kernel ([shifting::reinitialized_density]), from the densities before the update.
    fn reinitialize_density(
        &self,
        m: &mut Arrays,
        start: &[u32],
        list: &[u32],
        dt: f64,
    ) -> Result<(), Error> {
        // Only the kernel, h, the marker mass, eps and the periods enter the density.
        let method = self.config.shifting.map_or(shifting::Method::Xsph, |s| s.0);
        let mut p = self
            .config
            .with_shifting(method)
            .shifting(self.marker_mass, dt)
            .ok_or(Error::InvalidInput)?;
        p.compiled_quirks = false;
        let old = m.rho_pres_mu.clone();
        let s = shifting::State {
            position: &m.position,
            velocity: &m.velocity,
            rho_pres_mu: &old,
        };
        for (i, r) in m.rho_pres_mu.iter_mut().enumerate() {
            if let Some(rho) = shifting::reinitialized_density(&p, &s, start, list, i)
                .map_err(|_| Error::NotFinite)?
            {
                r[0] = rho;
            }
        }
        Ok(())
    }

    // ForceSPH: boundary state, rates and shifting velocity, in sorted order.
    fn force(
        &self,
        m: &mut Arrays,
        acc: &[Vec3],
        start: &[u32],
        list: &[u32],
        dt: f64,
    ) -> Result<SortedRates, Error> {
        let c = &self.config;
        let n = m.len();
        let markers = boundary::Markers {
            position: &m.position,
            velocity: &m.velocity,
            rho_pres_mu: &m.rho_pres_mu,
            tau_diag: &m.tau_diag,
            tau_off: &m.tau_off,
            acceleration: acc,
        };
        let out = boundary::apply(
            &c.boundary(),
            c.boundary_method,
            c.problem,
            &markers,
            start,
            list,
        )
        .map_err(|_| Error::InvalidInput)?;
        for (k, o) in out.iter().enumerate() {
            if is_bce(m.rho_pres_mu[k][3]) {
                m.velocity[k] = o.velocity;
                m.rho_pres_mu[k][0] = o.density;
                m.rho_pres_mu[k][1] = o.pressure;
                m.tau_diag[k] = o.tau_diag;
                m.tau_off[k] = o.tau_off;
            }
        }
        let mut r = SortedRates {
            deriv: vec![[0.; 4]; n],
            shift: vec![Vec3::ZERO; n],
            d_tau_diag: vec![Vec3::ZERO; n],
            d_tau_off: vec![Vec3::ZERO; n],
            free_surface: vec![false; n],
            volumetric_rate: vec![None; n],
            time_steps: vec![(f64::MAX, f64::MAX); n],
        };
        let mut divergence = vec![0.; n];
        match c.problem {
            Problem::Cfd => {
                let p = c.cfd(self.marker_mass);
                let s = cfd::State {
                    position: &m.position,
                    velocity: &m.velocity,
                    rho_pres_mu: &m.rho_pres_mu,
                };
                for k in 0..n {
                    let rate = cfd::rhs(&p, &s, start, list, k).map_err(|_| Error::NotFinite)?;
                    if super::is_fluid(m.rho_pres_mu[k][3]) {
                        r.time_steps[k] = (rate.courant_dt, rate.acceleration_dt);
                    }
                    r.deriv[k] = rate.deriv_vel_rho;
                    r.free_surface[k] = rate.free_surface;
                    divergence[k] = rate.nabla_r;
                }
            }
            Problem::Crm => {
                let p = c.crm(self.marker_mass);
                let mut ev = Vec::with_capacity(n);
                {
                    let s = crm::State {
                        position: &m.position,
                        velocity: &m.velocity,
                        rho_pres_mu: &m.rho_pres_mu,
                        tau_diag: &m.tau_diag,
                        tau_off: &m.tau_off,
                        pc_ev_sv: &m.pc_ev_sv,
                    };
                    for k in 0..n {
                        let rate =
                            crm::rhs(&p, &s, start, list, k).map_err(|_| Error::NotFinite)?;
                        if super::is_fluid(m.rho_pres_mu[k][3]) {
                            r.time_steps[k] = (rate.courant_dt, rate.acceleration_dt);
                        }
                        r.deriv[k] = rate.deriv_vel_rho;
                        r.d_tau_diag[k] = rate.d_tau_diag;
                        r.d_tau_off[k] = rate.d_tau_off;
                        r.free_surface[k] = rate.free_surface;
                        divergence[k] = rate.nabla_r;
                        ev.push(rate.volumetric_rate);
                    }
                }
                // CrmCalcRHS_D stores the volumetric strain rate of the MCC marker in pcEvSv.y.
                for (k, v) in ev.into_iter().enumerate() {
                    if let Some(v) = v {
                        m.pc_ev_sv[k].y = v;
                    }
                    r.volumetric_rate[k] = v;
                }
            }
        }
        if let Some(sp) = c.shifting(self.marker_mass, dt) {
            let s = shifting::State {
                position: &m.position,
                velocity: &m.velocity,
                rho_pres_mu: &m.rho_pres_mu,
            };
            for (k, shift) in r.shift.iter_mut().enumerate() {
                *shift = shifting::velocity(&sp, &s, &divergence, start, list, k)
                    .map_err(|_| Error::NotFinite)?;
            }
        }
        Ok(r)
    }

    // EulerStep_D over the sorted markers.
    // EulerStep_D or MidpointStep_D (the position gains dt^2 a / 2) of the non-BCE markers.
    fn euler(
        &self,
        m: &mut Arrays,
        r: &SortedRates,
        dt: f64,
        kind: dynamics::Step,
        moving: &[bool],
    ) -> Result<(), Error> {
        let c = &self.config;
        let eos = dynamics::State {
            eos: c.eos,
            rho0: c.rho0,
            sound_speed: c.sound_speed,
            base_pressure: c.base_pressure,
        };
        let crm_params = c.crm(self.marker_mass);
        for k in 0..m.len() {
            if is_bce(m.rho_pres_mu[k][3]) || !moving[k] {
                continue;
            }
            let d = r.deriv[k];
            match c.problem {
                Problem::Cfd => {
                    let mut marker = dynamics::Marker {
                        position: m.position[k],
                        velocity: m.velocity[k],
                        rho_pres_mu: m.rho_pres_mu[k],
                    };
                    dynamics::step(&mut marker, kind, &eos, dt, r.shift[k], d, 1)
                        .ok_or(Error::NotFinite)?;
                    m.position[k] = marker.position;
                    m.velocity[k] = marker.velocity;
                    m.rho_pres_mu[k] = marker.rho_pres_mu;
                }
                Problem::Crm => {
                    if let (false, Some(v)) = (self.compiled_quirks, r.volumetric_rate[k]) {
                        m.pc_ev_sv[k].y = v;
                    }
                    let a = Vec3::new(d[0], d[1], d[2]);
                    let mut position = m.position[k] + (m.velocity[k] + r.shift[k]) * dt;
                    if kind == dynamics::Step::Midpoint {
                        position = m.position[k]
                            + ((m.velocity[k] + r.shift[k]) * dt + a * (0.5 * dt * dt));
                    }
                    let velocity = m.velocity[k] + a * dt;
                    let rp = &m.rho_pres_mu[k];
                    let (s, failed) = crm::tau_euler_step(
                        &crm_params,
                        dt,
                        r.d_tau_diag[k],
                        r.d_tau_off[k],
                        d[3],
                        r.free_surface[k],
                        crm::Stress {
                            tau_diag: m.tau_diag[k],
                            tau_off: m.tau_off[k],
                            rho_pressure: [rp[0], rp[1]],
                            pc_ev_sv: m.pc_ev_sv[k],
                        },
                    )
                    .ok_or(Error::NotFinite)?;
                    if failed || !position.is_finite() || !velocity.is_finite() {
                        return Err(Error::NotFinite);
                    }
                    m.position[k] = position;
                    m.velocity[k] = velocity;
                    m.tau_diag[k] = s.tau_diag;
                    m.tau_off[k] = s.tau_off;
                    m.rho_pres_mu[k][0] = s.rho_pressure[0];
                    m.rho_pres_mu[k][1] = s.rho_pressure[1];
                    m.pc_ev_sv[k] = s.pc_ev_sv;
                }
            }
        }
        // SphFluidDynamics::DoStepDynamics applies no boundary condition after MidpointStep
        // (SphFluidDynamics.cu:164); the other schemes apply it after each Euler step.
        if !(self.compiled_quirks && kind == dynamics::Step::Midpoint) {
            self.apply_periodic(m);
        }
        Ok(())
    }

    // ApplyBoundaryConditions: ApplyPeriodicBoundaryX_D, then Y and Z, on the non-BCE markers.
    // The pressure jump `delta_pressure` is zero (DeriveDomainGridQuantities).
    fn apply_periodic(&self, m: &mut Arrays) {
        let c = &self.config;
        let (lo, hi) = (c.domain_min, c.domain_max);
        for k in 0..m.len() {
            if is_bce(m.rho_pres_mu[k][3]) {
                continue;
            }
            let p = &mut m.position[k];
            for (on, x, min, max) in [
                (c.periodic[0], &mut p.x, lo.x, hi.x),
                (c.periodic[1], &mut p.y, lo.y, hi.y),
                (c.periodic[2], &mut p.z, lo.z, hi.z),
            ] {
                if !on {
                    continue;
                }
                if *x > max {
                    *x -= max - min;
                } else if *x < min {
                    *x += max - min;
                }
            }
        }
    }
}

/// A body of [System::from_problem]: its collision primitives in the body frame, its state and
/// whether the particles inside it are removed (`check_embedded`).
#[derive(Clone, Debug, PartialEq)]
pub struct ProblemBody {
    pub shapes: Vec<Shape>,
    pub state: BodyState,
    pub check_embedded: bool,
}

impl System {
    /// `ChFsiProblemSPH::AddRigidBody` for each body and `Initialize` on this driver: the body
    /// markers of the primitives (`CreateRigidBodyBce`), the removal of the particles inside the
    /// bodies that check embedding (`ProcessBody`, with its envelope of one spacing), the
    /// particles with the state of `props`, the wall markers, the markers of the FEA surfaces
    /// ([Self::add_fea_surface], their nodes at rest), and the computational domain of
    /// the problem, which replaces the domain of `config`. `config.d0` must be the spacing of
    /// the problem. Returns the system and the particles removed for each body. On error the
    /// problem is unchanged.
    pub fn from_problem(
        problem: &mut Grids,
        config: Config,
        props: &ParticleProperties,
        bodies: &[ProblemBody],
    ) -> Result<(Self, Vec<usize>), problem::Error> {
        let d0 = problem.spacing();
        if config.d0 != d0 || bodies.iter().any(|b| !body_state_valid(&b.state)) {
            return Err(problem::Error::InvalidInput);
        }
        let mut work = problem.clone();
        let problem::Prepared {
            markers: m,
            bodies: local,
            removed,
        } = work.prepare(bodies)?;
        // This driver has no inlet boundary.
        if m.bc.contains(&problem::BcType::InletOutlet) {
            return Err(problem::Error::Unsupported);
        }
        let count = local
            .iter()
            .try_fold(m.sph.len() + m.bce.len(), |n, b| n.checked_add(b.len()))
            .ok_or(problem::Error::TooLarge)?;
        let large_coupling = work.coupled_yaml
            && count > (1 << 15)
            && !matches!(config.integrator, Integrator::Implicit(_));
        if count > Self::marker_limit(large_coupling) {
            return Err(problem::Error::TooLarge);
        }
        // Probe the space needed by the large RK stages, the coupled
        // rollback copy, the neighbor list and state export before replacing
        // a live system. A failed memory.grow must leave that system usable.
        #[cfg(target_arch = "wasm32")]
        if large_coupling {
            // With 102,528 markers the first baffle step needs 258 MiB.
            // Leave room for allocator overhead even at the 256 MiB boundary.
            let bytes = 2400 * count + (48 << 20);
            Vec::<u8>::new()
                .try_reserve_exact(bytes)
                .map_err(|_| problem::Error::TooLarge)?;
        }
        let particles = m
            .sph
            .iter()
            .map(|&p| Some(Particle::at(p, props.state(p)?)))
            .collect::<Option<Vec<_>>>()
            .ok_or(problem::Error::InvalidInput)?;
        let config = Config {
            domain_min: m.domain.min,
            domain_max: m.domain.max,
            periodic: m.bc.map(|b| b == problem::BcType::Periodic),
            ..config
        };
        let mut sys = Self::create(config, &particles, &m.bce, large_coupling)
            .ok_or(problem::Error::InvalidInput)?;
        if sys.mcc_initial.is_some() {
            sys.mcc_initial = Some(*props);
        }
        for (b, l) in bodies.iter().zip(&local) {
            sys.add_body(l, b.state).ok_or(problem::Error::TooLarge)?;
        }
        sys.layers = work.num_bce_layers();
        if let Some(average) = work.cables_average().ok_or(problem::Error::InvalidInput)? {
            if average {
                sys.directions = NodeDirections::Average;
            }
        }
        for (surface, _) in work.fea_surfaces() {
            sys.add_fea_surface(surface)
                .ok_or(problem::Error::TooLarge)?;
        }
        *problem = work;
        Ok((sys, removed))
    }
}

impl Config {
    /// The parameters that `ChParserSphYAML::CreateFsiProblemSPH` hands to
    /// `ChFsiFluidSystemSPH` (`SetSPHParameters`, and `SetCfdSPH` or `SetElasticSPH`): the
    /// spacing, kernel length `d0_multiplier d0`, schemes and coefficients of `d.sph`, the soil
    /// of a CRM problem and the gravity of the description, with the density, viscosity, sound
    /// speed and base pressure of `props` ([Problem::from_description]). The computational
    /// domain is left empty for [System::from_problem]. A setting that this driver does not
    /// honour is refused: the VERLET scheme (`DoStepDynamics` has no case for it). A
    /// `num_proximity_search_steps` below 1 is invalid.
    ///
    /// [Problem::from_description]: super::problem::Problem::from_description
    pub fn from_description(
        d: &crate::mbs_yaml::sph::SphDescription,
        props: &ParticleProperties,
    ) -> Result<Self, problem::Error> {
        use crate::mbs_yaml::sph::IntegrationScheme;
        let sph = &d.sph;
        let integrator = match sph.integration_scheme {
            IntegrationScheme::Euler => Integrator::Euler,
            IntegrationScheme::Rk2 => Integrator::Rk2,
            IntegrationScheme::Symplectic => Integrator::Symplectic,
            // ChParserSphYAML reads no linear solver settings: the Jacobi defaults apply.
            IntegrationScheme::ImplicitSph => Integrator::Implicit(Implicit {
                shifting_beta: sph.shifting_beta_implicit,
                xsph_eps: sph.shifting_xsph_eps,
                density_projection: sph.use_density_based_projection,
                ..Implicit::default()
            }),
            _ => return Err(problem::Error::Unsupported),
        };
        let density_reinit_steps =
            u32::try_from(sph.density_reinit_steps).map_err(|_| problem::Error::InvalidInput)?;
        let soil = &d.soil_props;
        let d0 = sph.initial_spacing;
        let config = Self {
            problem: d.physics_problem,
            kernel: sph.kernel_type,
            d0,
            h: sph.d0_multiplier * d0,
            rho0: props.density,
            mu0: props.viscosity,
            sound_speed: props.sound_speed,
            eos: sph.eos_type,
            base_pressure: props.base_pressure,
            viscosity: sph.viscosity_method,
            artificial_viscosity: sph.artificial_viscosity,
            use_delta_sph: sph.use_delta_sph,
            density_delta: sph.delta_sph_coefficient,
            eps_min_dis: sph.min_distance_coefficient,
            gravity: d.gravity,
            body_force: Vec3::ZERO,
            free_surface_threshold: sph.free_surface_threshold,
            shifting: sph.shifting_method.map(|m| {
                (
                    m,
                    [
                        sph.shifting_xsph_eps,
                        sph.shifting_ppst_push,
                        sph.shifting_ppst_pull,
                        sph.shifting_diffusion_a,
                        sph.shifting_diffusion_afsm,
                        sph.shifting_diffusion_afst,
                    ],
                )
            }),
            granular: Granular {
                rheology: soil.rheology_model,
                young_modulus: soil.young_modulus,
                poisson_ratio: soil.poisson_ratio,
                mu_fric_s: soil.mu_fric_s,
                mu_fric_2: soil.mu_fric_2,
                mu_i0: soil.mu_i0,
                average_diameter: soil.average_diam,
                cohesion: soil.cohesion_coeff,
                mcc_m: soil.mcc_m,
                mcc_kappa: soil.mcc_kappa,
                mcc_lambda: soil.mcc_lambda,
                mcc_v_lambda: soil.mcc_v_lambda,
            },
            integrator,
            domain_min: Vec3::ZERO,
            domain_max: Vec3::ZERO,
            periodic: [false; 3],
            density_reinit_steps,
            proximity_search_steps: u32::try_from(sph.num_proximity_search_steps)
                .ok()
                .filter(|&n| n >= 1)
                .ok_or(problem::Error::InvalidInput)?,
            variable_time_step: sph.use_variable_time_step,
            boundary_method: sph.boundary_method,
            consistent_gradient: sph.use_consistent_gradient_discretization,
            consistent_laplacian: sph.use_consistent_laplacian_discretization,
        };
        if !config.valid() {
            return Err(problem::Error::InvalidInput);
        }
        Ok(config)
    }
}

/// A vector of body axes in absolute axes, as the kernels turn it: the dot products with the rows
/// of `RotationMatrixFromQuaternion` ([grid::rotation_matrix]).
pub(super) fn turn_by(q: Quat) -> impl Fn(Vec3) -> Vec3 {
    let rows = grid::rotation_matrix([q.w, q.x, q.y, q.z]);
    move |v: Vec3| Vec3::new(rows[0].dot(v), rows[1].dot(v), rows[2].dot(v))
}

fn body_state_valid(s: &BodyState) -> bool {
    let q = s.orientation;
    s.position.is_finite()
        && [q.w, q.x, q.y, q.z].iter().all(|x| x.is_finite())
        && s.velocity.is_finite()
        && s.acceleration.is_finite()
        && s.angular_velocity.is_finite()
        && s.angular_acceleration.is_finite()
}

fn sorted_of_u32(sorted_of: &[usize]) -> Vec<u32> {
    sorted_of.iter().map(|&k| k as u32).collect()
}

struct SortedRates {
    deriv: Vec<[f64; 4]>,
    shift: Vec<Vec3>,
    d_tau_diag: Vec<Vec3>,
    d_tau_off: Vec<Vec3>,
    free_surface: Vec<bool>,
    /// The volumetric strain rate of each MCC marker (`pcEvSv.y`).
    volumetric_rate: Vec<Option<f64>>,
    /// The Courant-viscous and acceleration time steps of each fluid marker (s), the largest
    /// float for the others (`courantViscousTimeStepD`, `accelerationTimeStepD`).
    time_steps: Vec<(f64, f64)>,
}

impl SortedRates {
    fn unsorted(&self, sorted_of: &[usize]) -> Rates {
        Rates {
            deriv_vel_rho: sorted_of.iter().map(|&k| self.deriv[k]).collect(),
            shift: sorted_of.iter().map(|&k| self.shift[k]).collect(),
            d_tau_diag: sorted_of.iter().map(|&k| self.d_tau_diag[k]).collect(),
            d_tau_off: sorted_of.iter().map(|&k| self.d_tau_off[k]).collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sph::problem::{box_side, Grid, ALL_SIDES};

    fn config() -> Config {
        Config {
            problem: Problem::Cfd,
            kernel: Kernel::CubicSpline,
            d0: 0.05,
            h: 0.05,
            rho0: 1000.,
            mu0: 1e-3,
            sound_speed: 20.,
            eos: Eos::Tait,
            base_pressure: 0.,
            viscosity: Viscosity::ArtificialUnilateral,
            artificial_viscosity: 0.03,
            use_delta_sph: true,
            density_delta: 0.1,
            eps_min_dis: 0.01,
            gravity: Vec3::new(0., 0., -9.81),
            body_force: Vec3::ZERO,
            free_surface_threshold: 2.4,
            shifting: Some((shifting::Method::Xsph, [0.5, 3., 1., 1., 3., 2.])),
            granular: Granular {
                rheology: Rheology::MuOfI,
                young_modulus: 1e6,
                poisson_ratio: 0.3,
                mu_fric_s: 0.7,
                mu_fric_2: 0.7,
                mu_i0: 0.03,
                average_diameter: 0.005,
                cohesion: 0.,
                mcc_m: 1.,
                mcc_kappa: 0.01,
                mcc_lambda: 0.05,
                mcc_v_lambda: 1.8,
            },
            integrator: Integrator::Rk2,
            domain_min: Vec3::ZERO,
            domain_max: Vec3::ZERO,
            periodic: [false; 3],
            density_reinit_steps: i32::MAX as u32,
            proximity_search_steps: 1,
            variable_time_step: false,
            boundary_method: Method::Adami,
            consistent_gradient: false,
            consistent_laplacian: false,
        }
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

    fn tank() -> (System, Grids) {
        let mut p = Grids::new(Grid::Cartesian, 0.05, 2).unwrap();
        p.construct_box(
            Vec3::new(0.3, 0.3, 0.2),
            Vec3::ZERO,
            ALL_SIDES & !box_side::Z_POS,
        )
        .unwrap();
        let body = ProblemBody {
            shapes: vec![Shape::Sphere {
                center: Vec3::ZERO,
                radius: 0.06,
            }],
            state: BodyState {
                position: Vec3::new(0., 0., 0.1),
                ..BodyState::default()
            },
            check_embedded: true,
        };
        let (s, removed) = System::from_problem(&mut p, config(), &props(), &[body]).unwrap();
        assert!(removed[0] > 0);
        (s, p)
    }

    #[test]
    fn rejections_leave_the_system_unchanged() {
        let (mut s, _) = tank();
        s.step(1e-4).unwrap();
        let before = s.clone();
        assert_eq!(s.step(0.), Err(Error::InvalidInput));
        assert_eq!(s.step(f64::NAN), Err(Error::InvalidInput));
        assert!(!s.set_body_state(1, BodyState::default()));
        let bad = BodyState {
            velocity: Vec3::new(f64::NAN, 0., 0.),
            ..BodyState::default()
        };
        assert!(!s.set_body_state(0, bad));
        assert_eq!(s.add_body(&[], BodyState::default()), None);
        assert_eq!(
            s.add_body(&[Vec3::new(f64::INFINITY, 0., 0.)], BodyState::default()),
            None
        );
        // Only a translation of the domain is accepted; the relocator rejects an inverted box.
        let (lo, hi) = (s.config.domain_min, s.config.domain_max);
        assert!(!s.set_domain(lo, hi + Vec3::new(0.1, 0., 0.)));
        assert!(!s.set_domain(lo + Vec3::splat(f64::NAN), hi));
        let inverted = crate::geometry::IntAabb {
            min: [1, 0, 0],
            max: [0, 0, 0],
        };
        let dest = crate::geometry::IntAabb {
            min: [0, 0, 0],
            max: [1, 1, 1],
        };
        let shift = Vec3::new(0.02, 0., 0.);
        assert_eq!(s.move_patch(shift, lo, hi, inverted, 0.02, false), None);
        assert_eq!(
            s.move_patch(Vec3::splat(f64::NAN), lo, hi, dest, 0.02, false),
            None
        );
        assert_eq!(s.move_patch(shift, lo, hi, dest, 0., false), None);
        assert_eq!(s, before);
        // An accepted translation moves the search grid with the domain; a move of the whole
        // fluid puts the particles on the destination grid with the reference state.
        let mut t = s.clone();
        assert!(t.set_domain(lo + shift, hi + shift));
        assert_eq!(t.config.domain_min, lo + shift);
        let n = t.move_patch(shift, lo, hi, dest, 0.02, false).unwrap();
        assert_eq!(n, t.num_fluid);
        assert_eq!(t.state.position[1], Vec3::new(0.02, 0., 0.));
        assert_eq!(
            t.state.rho_pres_mu[1][..3],
            [t.config.rho0, 0., t.config.mu0]
        );
        assert_eq!(t.config.domain_min, lo + shift + shift);
        // UpdateActivityD: a fluid marker outside the domain by at most 40h stays excluded
        // without error (keeps its position and density, loses its velocity), while one strictly
        // more than 40h outside on a non-periodic axis fails with OutOfDomain and leaves the
        // system unchanged (matching C++ #966).
        let margin = 40.0 * s.config.h;
        let mut near = s.clone();
        near.state.position[0] = Vec3::new(s.config.domain_max.x + margin, 0., 0.);
        near.state.velocity[0] = Vec3::new(1., 2., 3.);
        let before = near.state.clone();
        near.step(1e-4).unwrap();
        assert_eq!(near.state.position[0], before.position[0]);
        assert_eq!(near.state.velocity[0], Vec3::ZERO);
        assert_eq!(near.state.rho_pres_mu[0], before.rho_pres_mu[0]);
        assert_ne!(near.state.velocity[1], before.velocity[1]);

        let mut far = s.clone();
        far.state.position[0] = Vec3::new(1e3, 0., 0.);
        far.state.velocity[0] = Vec3::new(1., 2., 3.);
        let (far_time, far_state) = (far.time, far.state.clone());
        assert_eq!(
            far.step(1e-4),
            Err(Error::Search(grid::SearchError::OutOfDomain(0)))
        );
        assert_eq!((far.time, &far.state), (far_time, &far_state));

        // Strictly past the 40h margin on the negative non-periodic side also fails unchanged.
        let mut just_past = s.clone();
        just_past.state.position[0] = Vec3::new(s.config.domain_min.x - margin - 1e-6, 0., 0.);
        let before_past = just_past.state.clone();
        assert_eq!(
            just_past.step(1e-4),
            Err(Error::Search(grid::SearchError::OutOfDomain(0)))
        );
        assert_eq!(just_past.state, before_past);

        // BCE markers (wall/solid) remain exempt from the 40h check.
        let mut bce_far = s.clone();
        let wall_idx = bce_far.num_fluid;
        bce_far.state.position[wall_idx] = Vec3::new(1e3, 0., 0.);
        bce_far.step(1e-4).unwrap();

        // Periodic axes keep their existing handling (exceeds_domain_margin ignores periodic axes;
        // calcHashD still checks active periodic markers > 40h outside and wraps in-margin ones).
        let mut p_cfg = config();
        p_cfg.integrator = Integrator::Euler;
        p_cfg.shifting = None;
        p_cfg.gravity = Vec3::ZERO;
        p_cfg.periodic = [true, false, false];
        p_cfg.domain_min = Vec3::new(-0.3, -0.3, -0.3);
        p_cfg.domain_max = Vec3::new(0.3, 0.3, 0.3);
        let base_particle = Particle {
            position: Vec3::new(0.3 + 0.5 * p_cfg.h, 0., 0.),
            velocity: Vec3::ZERO,
            density: 1000.,
            pressure: 0.,
            viscosity: 1e-3,
            tau_diag: Vec3::ZERO,
            tau_off: Vec3::ZERO,
            consolidation_pressure: 0.,
        };
        let mut periodic_sys = System::new(p_cfg, &[base_particle], &[]).unwrap();
        let p_marker = dynamics::Marker {
            position: Vec3::new(1e3, 0., 0.),
            velocity: Vec3::ZERO,
            rho_pres_mu: [periodic_sys.config.rho0, 0., periodic_sys.config.mu0, -1.],
        };
        let p_domain = dynamics::Domain {
            origin: periodic_sys.config.domain_min,
            dims: periodic_sys.config.domain_max - periodic_sys.config.domain_min,
            periodic: periodic_sys.config.periodic,
            free_flow_duration: 0.,
        };
        assert!(!dynamics::exceeds_domain_margin(
            &p_marker,
            &p_domain,
            periodic_sys.config.h
        ));
        periodic_sys.step(1e-4).unwrap();
        assert!(
            periodic_sys.state.position[0].x >= periodic_sys.config.domain_min.x
                && periodic_sys.state.position[0].x <= periodic_sys.config.domain_max.x
        );
        // A position that is not finite passes UpdateActivityD and fails the search; the system
        // keeps its state.
        s.state.position[0] = Vec3::new(f64::NAN, 0., 0.);
        let (time, velocity) = (s.time, s.state.velocity.clone());
        assert!(matches!(s.step(1e-4), Err(Error::Search(_))));
        assert_eq!((s.time, &s.state.velocity), (time, &velocity));
    }

    #[test]
    fn invalid_configurations_and_problems_are_rejected() {
        let p = Particle {
            position: Vec3::ZERO,
            velocity: Vec3::ZERO,
            density: 1000.,
            pressure: 0.,
            viscosity: 1e-3,
            tau_diag: Vec3::ZERO,
            tau_off: Vec3::ZERO,
            consolidation_pressure: 0.,
        };
        let c = Config {
            domain_min: Vec3::splat(-0.5),
            domain_max: Vec3::splat(0.5),
            ..config()
        };
        assert!(System::new(c, &[p], &[]).is_some());
        // No whole cell of the support radius on an axis.
        let thin = Config {
            domain_max: Vec3::new(0.5, 0.5, -0.45),
            ..c
        };
        assert!(System::new(thin, &[p], &[]).is_none());
        let bilateral = Config {
            viscosity: Viscosity::ArtificialBilateral,
            ..c
        };
        assert!(System::new(bilateral, &[p], &[]).is_none());
        assert!(System::new(Config { h: 0., ..c }, &[p], &[]).is_none());
        let negative = Particle { density: -1., ..p };
        assert!(System::new(c, &[negative], &[]).is_none());
        // Cam-Clay needs a positive pressure below the consolidation pressure.
        let mut mcc = c;
        mcc.problem = Problem::Crm;
        mcc.viscosity = Viscosity::ArtificialUnilateral;
        mcc.granular.rheology = Rheology::Mcc;
        assert!(System::new(mcc, &[p], &[]).is_none());
        let loaded = Particle {
            pressure: 100.,
            consolidation_pressure: 101.,
            ..p
        };
        assert!(System::new(mcc, &[loaded], &[]).is_some());
        // SetElasticSPH refuses a dynamic friction below the static one, for mu(I) alone.
        let mut slippery = mcc;
        slippery.granular.mu_fric_2 = slippery.granular.mu_fric_s - 0.1;
        assert!(System::new(slippery, &[loaded], &[]).is_some());
        slippery.granular.rheology = Rheology::MuOfI;
        assert!(System::new(slippery, &[loaded], &[]).is_none());
        slippery.granular.mu_fric_2 = slippery.granular.mu_fric_s;
        assert!(System::new(slippery, &[loaded], &[]).is_some());
        // The settings that CheckSPHParameters refuses for a granular problem.
        let laminar = Config {
            viscosity: Viscosity::Laminar,
            ..mcc
        };
        assert!(System::new(laminar, &[loaded], &[]).is_none());
        let bad: [fn(&mut Granular); 8] = [
            |g| g.mcc_v_lambda = 0.,
            |g| g.mcc_v_lambda = -2.,
            |g| g.mcc_v_lambda = f64::NAN,
            |g| g.mcc_lambda = f64::INFINITY,
            |g| g.mcc_m = f64::INFINITY,
            |g| g.mcc_m = 0.,
            |g| g.mcc_kappa = 0.,
            |g| g.mcc_lambda = g.mcc_kappa,
        ];
        for (i, set) in bad.iter().enumerate() {
            let mut c = mcc;
            set(&mut c.granular);
            assert!(System::new(c, &[loaded], &[]).is_none(), "{i}");
        }
        // A spacing other than the problem's leaves the problem unchanged.
        let mut grids = Grids::new(Grid::Cartesian, 0.05, 2).unwrap();
        grids
            .construct_box(Vec3::new(0.2, 0.2, 0.2), Vec3::ZERO, ALL_SIDES)
            .unwrap();
        let before = grids.clone();
        let other = Config {
            d0: 0.04,
            ..config()
        };
        assert!(System::from_problem(&mut grids, other, &props(), &[]).is_err());
        assert_eq!(grids, before);
    }

    /// The specific volume of a Cam-Clay particle over one RK2 step (TauEulerStep:
    /// `sv *= 1 - ev dt`, at least 1): the half step applies the rate of the first evaluation
    /// over dt / 2 and the full step the rate of the second over dt, each read from the record.
    /// As compiled the full step applies the rate of the first evaluation.
    #[test]
    fn rk2_steps_the_specific_volume_with_the_rate_of_its_stage() {
        for quirks in [false, true] {
            let mut p = Grids::new(Grid::Cartesian, 0.05, 2).unwrap();
            p.construct_box(
                Vec3::new(0.3, 0.3, 0.2),
                Vec3::ZERO,
                ALL_SIDES & !box_side::Z_POS,
            )
            .unwrap();
            let mut c = config();
            c.problem = Problem::Crm;
            c.granular.rheology = Rheology::Mcc;
            c.use_delta_sph = false;
            c.shifting = None;
            let props = ParticleProperties {
                mcc_spacing: Some(0.05),
                ..props()
            };
            let (mut s, _) = System::from_problem(&mut p, c, &props, &[]).unwrap();
            s.set_compiled_quirks(quirks);
            let dt = 1e-4;
            s.step(dt).unwrap();
            let start = s.state().clone();
            let rec = s.step_recorded(dt).unwrap();
            let half = rec.half_step.as_ref().unwrap();
            let (ev0, ev1) = (&rec.boundary[0].pc_ev_sv, &rec.boundary[1].pc_ev_sv);
            let mut differ = 0;
            for i in 0..s.num_fluid() {
                let sv0 = start.pc_ev_sv[i].z;
                let first = (sv0 * (1. - ev0[i].y * 0.5 * dt)).max(1.);
                if !quirks {
                    assert_eq!(half.pc_ev_sv[i].z, first, "particle {i}");
                }
                let rate = if quirks { ev0[i].y } else { ev1[i].y };
                assert_eq!(s.state().pc_ev_sv[i].z, (sv0 * (1. - rate * dt)).max(1.));
                differ += usize::from(ev0[i].y != ev1[i].y);
            }
            assert!(differ > 0);
        }
    }

    /// A block of fluid in a domain periodic along x: a particle that crosses the maximum x of
    /// the domain re-enters at the minimum (ApplyPeriodicBoundaryX_D). Exact: one subtraction.
    #[test]
    fn a_particle_leaving_a_periodic_axis_reenters() {
        let mut c = config();
        c.integrator = Integrator::Euler;
        c.shifting = None;
        c.gravity = Vec3::ZERO;
        c.domain_min = Vec3::new(0., -0.2, -0.2);
        c.domain_max = Vec3::new(0.6, 0.2, 0.2);
        c.periodic = [true, false, false];
        let particle = |x: f64, vx: f64| Particle {
            position: Vec3::new(x, 0., 0.),
            velocity: Vec3::new(vx, 0., 0.),
            density: 1000.,
            pressure: 0.,
            viscosity: 1e-3,
            tau_diag: Vec3::ZERO,
            tau_off: Vec3::ZERO,
            consolidation_pressure: 0.,
        };
        let dt = 1e-3;
        let ps = [particle(0.599, 2.), particle(0.3, 0.), particle(0.001, -2.)];
        let mut s = System::new(c, &ps, &[]).unwrap();
        s.step(dt).unwrap();
        let x = |s: &System, i: usize| s.state().position[i].x;
        assert_eq!(x(&s, 0), 0.599 + 2. * dt - 0.6);
        assert_eq!(x(&s, 1), 0.3);
        assert_eq!(x(&s, 2), 0.001 - 2. * dt + 0.6);
        // Without the periodic axis the particle leaves the domain.
        c.periodic = [false; 3];
        let mut s = System::new(c, &ps, &[]).unwrap();
        s.step(dt).unwrap();
        assert_eq!(x(&s, 0), 0.599 + 2. * dt);
        // A periodic axis needs three cells of the support radius.
        c.periodic = [false, true, false];
        c.domain_max.y = 0.;
        assert!(System::new(c, &ps, &[]).is_none());
    }

    /// SYMPLECTIC applies no boundary condition after `MidpointStep` (SphFluidDynamics.cu:164,
    /// against :131, :148 and :171 for the other schemes): with the compiled quirks a particle
    /// that crosses a periodic side stays outside the domain; by default it re-enters, as after
    /// the other schemes. Exact: one addition and one subtraction.
    #[test]
    fn the_symplectic_step_wraps_unless_compiled() {
        let mut c = config();
        c.integrator = Integrator::Symplectic;
        c.shifting = None;
        c.gravity = Vec3::ZERO;
        c.domain_min = Vec3::new(0., -0.2, -0.2);
        c.domain_max = Vec3::new(0.6, 0.2, 0.2);
        c.periodic = [true, false, false];
        let particle = Particle {
            position: Vec3::new(0.599, 0., 0.),
            velocity: Vec3::new(2., 0., 0.),
            density: 1000.,
            pressure: 0.,
            viscosity: 1e-3,
            tau_diag: Vec3::ZERO,
            tau_off: Vec3::ZERO,
            consolidation_pressure: 0.,
        };
        let dt = 1e-3;
        for quirks in [false, true] {
            let mut s = System::new(c, &[particle], &[]).unwrap();
            s.set_compiled_quirks(quirks);
            s.step(dt).unwrap();
            let x = s.state().position[0].x;
            let free = 0.599 + 2. * dt;
            assert_eq!(x, if quirks { free } else { free - 0.6 }, "{quirks}");
            // The next step sees the particle across the side either way.
            s.step(dt).unwrap();
        }
    }

    /// The Shepard density of a fluid particle from the fluid neighbors other than itself
    /// (calcRho_kernel), computed here over all pairs. Tolerance 1e-12 relative: the same
    /// terms, summed in another order.
    fn shepard(s: &System, a: &Arrays, i: usize) -> f64 {
        let c = s.config();
        let m = s.marker_mass();
        let (mut num, mut den) = (0., 1e-7);
        for j in 0..s.num_fluid() {
            let d = crate::sph::length(a.position[i] - a.position[j]);
            if j != i && d <= 2. * c.h {
                let w = c.kernel.value(d, c.h);
                num += m * w;
                den += m * w / a.rho_pres_mu[j][0];
            }
        }
        num / den
    }

    #[test]
    fn density_reinitialization_replaces_the_fluid_density() {
        for quirks in [false, true] {
            let mut c = config();
            c.integrator = Integrator::Euler;
            c.density_reinit_steps = 1;
            let mut p = Grids::new(Grid::Cartesian, 0.05, 2).unwrap();
            p.construct_box(
                Vec3::new(0.3, 0.3, 0.2),
                Vec3::ZERO,
                ALL_SIDES & !box_side::Z_POS,
            )
            .unwrap();
            let (mut s, _) = System::from_problem(&mut p, c, &props(), &[]).unwrap();
            s.set_compiled_quirks(quirks);
            // The first evaluation counts; the second re-initialises.
            let start = s.state().clone();
            let rec = s.step_recorded(1e-4).unwrap();
            for i in 0..s.num_fluid() {
                assert_eq!(rec.boundary[0].rho_pres_mu[i][0], start.rho_pres_mu[i][0]);
            }
            let start = s.state().clone();
            let rec = s.step_recorded(1e-4).unwrap();
            let mut changed = 0;
            for i in 0..s.num_fluid() {
                let got = rec.boundary[0].rho_pres_mu[i][0];
                if quirks {
                    // The compiled kernel writes the density only when its counter is zero.
                    assert_eq!(got, start.rho_pres_mu[i][0]);
                } else {
                    let expected = shepard(&s, &start, i);
                    assert!(
                        (got - expected).abs() <= 1e-12 * expected,
                        "{got} {expected}"
                    );
                    changed += usize::from(got != start.rho_pres_mu[i][0]);
                }
            }
            assert!(quirks || changed > 0);
        }
    }

    #[test]
    fn descriptions_with_settings_the_driver_lacks_are_refused() {
        use crate::mbs_yaml::sph::{IntegrationScheme, SphDescription};
        let d = SphDescription::default();
        let c = Config::from_description(&d, &props()).unwrap();
        assert_eq!(c.h, 1.2 * 0.01);
        assert_eq!(c.integrator, Integrator::Rk2);
        assert_eq!(
            c.shifting,
            Some((shifting::Method::Xsph, [0.5, 3., 1., 1., 2.9, 2.]))
        );
        assert_eq!(c.density_reinit_steps, 200_000_000);
        assert_eq!(c.boundary_method, Method::Adami);
        let mut e = d.clone();
        e.sph.boundary_method = Method::Holmes;
        let holmes = Config::from_description(&e, &props()).unwrap();
        assert_eq!(holmes.boundary_method, Method::Holmes);
        let mut e = d.clone();
        e.sph.integration_scheme = IntegrationScheme::Verlet;
        assert_eq!(
            Config::from_description(&e, &props()),
            Err(problem::Error::Unsupported)
        );
        assert!(!c.consistent_gradient && !c.consistent_laplacian);
        for (gradient, laplacian) in [(true, false), (false, true), (true, true)] {
            let mut e = d.clone();
            e.sph.use_consistent_gradient_discretization = gradient;
            e.sph.use_consistent_laplacian_discretization = laplacian;
            let k = Config::from_description(&e, &props()).unwrap();
            assert_eq!(
                (k.consistent_gradient, k.consistent_laplacian),
                (gradient, laplacian)
            );
        }
        // IMPLICIT_SPH takes the Jacobi defaults and the shifting settings of the file.
        let mut e = d.clone();
        e.sph.integration_scheme = IntegrationScheme::ImplicitSph;
        e.sph.shifting_beta_implicit = 0.7;
        e.sph.use_density_based_projection = true;
        let c = Config::from_description(&e, &props()).unwrap();
        assert_eq!(
            c.integrator,
            Integrator::Implicit(Implicit {
                shifting_beta: 0.7,
                xsph_eps: e.sph.shifting_xsph_eps,
                density_projection: true,
                ..Implicit::default()
            })
        );
        // use_variable_time_step passes through.
        assert!(
            !Config::from_description(&d, &props())
                .unwrap()
                .variable_time_step
        );
        let mut e = d.clone();
        e.sph.use_variable_time_step = true;
        assert!(
            Config::from_description(&e, &props())
                .unwrap()
                .variable_time_step
        );
        // num_proximity_search_steps: at least 1.
        let mut e = d.clone();
        e.sph.num_proximity_search_steps = 3;
        assert_eq!(
            Config::from_description(&e, &props())
                .unwrap()
                .proximity_search_steps,
            3
        );
        e.sph.num_proximity_search_steps = 0;
        assert_eq!(
            Config::from_description(&e, &props()),
            Err(problem::Error::InvalidInput)
        );
        let mut c = Config::from_description(&d, &props()).unwrap();
        c.proximity_search_steps = 0;
        assert!(!c.valid());
        // The tolerances of the implicit pressure solve: finite and not negative.
        c.proximity_search_steps = 1;
        for (rel_tol, valid) in [(1e-9, true), (-1e-9, false), (f64::NAN, false)] {
            c.integrator = Integrator::Implicit(Implicit {
                rel_tol,
                ..Implicit::default()
            });
            assert_eq!(c.valid(), valid);
        }
        let mut e = d.clone();
        e.sph.density_reinit_steps = -1;
        assert!(Config::from_description(&e, &props()).is_err());
        e = d;
        e.sph.initial_spacing = 0.;
        assert!(Config::from_description(&e, &props()).is_err());
    }

    #[test]
    fn a_held_sphere_feels_the_fluid_and_the_load_is_reported() {
        let (mut s, _) = tank();
        assert_eq!(s.body_load(0), Some((Vec3::ZERO, Vec3::ZERO)));
        let rec = s.step_recorded(1e-4).unwrap();
        assert_eq!(rec.rates.len(), 2);
        assert!(rec.half_step.is_some());
        assert_eq!(s.body_load(0), Some(rec.loads[1][0]));
        // The fluid pushes the submerged sphere up.
        assert!(rec.loads[1][0].0.z > 0.);
        assert!((s.time() - 1e-4).abs() < 1e-18);
    }
}
