//! The explicit SPH solver of `ChFsiFluidSystemSPH` (`sph::run`) on a box problem of
//! `ChFsiProblemCartesian` with rigid bodies of primitive shapes, one system per instance.
use super::{
    geometry::{index, DATA},
    sph::publish,
    sph_problem::{shape, Data},
};
use crate::fsi::{benchmark::BenchmarkTimers, CouplingScheme, FluidPhase, FsiSystem, StagedStep};
use crate::geometry::Aabb;
use crate::mbs_yaml::fsi::{FsiDescription, SphFsi};
use crate::mbs_yaml::sph::{ReadOptions, SphDescription};
use crate::physics;
use crate::sph::relocator::DefaultProperties;
use crate::terrain::crm::CrmTerrain;
use crate::{
    math::{Frame, Quat, Vec3},
    sph::{
        boundary::Problem as Physics,
        crm::{Rheology, Viscosity},
        problem::{BcType, Grid, ParticleProperties, Problem},
        run::{
            Arrays, BodyState, Config, Granular, Implicit, Integrator, Particle, ProblemBody,
            StepRecord, System,
        },
        shifting::Method,
        types::{MarkerGroup, OutputLevel, SolverType},
        Eos, Kernel,
    },
};
use std::cell::{Cell, RefCell};

/// Values of the configuration block of [sph_run_create].
pub const CONFIG_VALUES: usize = 49;
/// Values per body row and per shape row.
const BODY_WIDTH: usize = 21;
const SHAPE_WIDTH: usize = 11;
/// Most bodies and shapes of one system.
pub const MAX_BODIES: usize = 64;
pub const MAX_SHAPES: usize = 1024;

/// The system, the record of its last recorded step and, for a moving patch, the terrain.
type Run = (System, Option<StepRecord>, Option<CrmTerrain>);

/// Largest input of [sph_run_create_yaml] in bytes, and most files that it names.
pub const MAX_YAML_INPUT: usize = 4 << 20;
const MAX_YAML_FILES: usize = 256;

// The instance holds one SPH system: the system of [sph_run_create] and [sph_run_create_yaml]
// kind 0 (RUN) or the coupled system of kind 1 (FSI). A successful create of either kind drops
// the other, so that two systems never hold their marker arrays and neighbor lists at once (the
// largest of each, stepped, need 102 MiB together); a refused create keeps both slots.
thread_local! {
    pub(super) static RUN: RefCell<Option<Run>> = const { RefCell::new(None) };
    static FSI: RefCell<Option<SphFsi>> = const { RefCell::new(None) };
    static REASON: RefCell<String> = const { RefCell::new(String::new()) };
}

/// Change or read the system of [sph_run_create]; None without one.
pub(super) fn run_mut<R>(f: impl FnOnce(&mut System) -> R) -> Option<R> {
    RUN.with_borrow_mut(|slot| slot.as_mut().map(|run| f(&mut run.0)))
}

fn v3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// Decode the configuration block: problem (0 CFD, 1 CRM), kernel (0..3), d0, h, rho0, mu0,
/// sound speed, equation of state (0 Tait, 1 isothermal), base pressure, viscosity method
/// (0..2), artificial viscosity, delta-SPH flag, delta, eps, gravity (3), body force (3),
/// free-surface threshold, shifting method (0 none, 1 PPST, 2 XSPH, 3 PPST_XSPH, 4 DIFFUSION,
/// 5 DIFFUSION_XSPH) with its six coefficients, rheology (0 mu(I), 1 MCC), E, nu, mu_s, mu_2,
/// I0, diameter, cohesion, M, kappa, lambda, v_lambda, integrator (0 Euler, 1 RK2, 2 SYMPLECTIC,
/// 3 IMPLICIT_SPH), and for the implicit step the absolute tolerance, the iteration limit,
/// shifting_beta_implicit and the density-projection flag, then num_proximity_search_steps and
/// density_reinit_steps.
fn config(v: &[f64]) -> Option<Config> {
    let v: &[f64; CONFIG_VALUES] = v.try_into().ok()?;
    if !v.iter().all(|x| x.is_finite()) {
        return None;
    }
    let pick = |x: f64, n: usize| index(x).filter(|&i| i < n);
    let shifting = match pick(v[21], 6)? {
        0 => None,
        m => Some((
            [
                Method::Ppst,
                Method::Xsph,
                Method::PpstXsph,
                Method::Diffusion,
                Method::DiffusionXsph,
            ][m - 1],
            [v[22], v[23], v[24], v[25], v[26], v[27]],
        )),
    };
    Some(Config {
        problem: [Physics::Cfd, Physics::Crm][pick(v[0], 2)?],
        kernel: [
            Kernel::Quadratic,
            Kernel::CubicSpline,
            Kernel::QuinticSpline,
            Kernel::Wendland,
        ][pick(v[1], 4)?],
        d0: v[2],
        h: v[3],
        rho0: v[4],
        mu0: v[5],
        sound_speed: v[6],
        eos: [Eos::Tait, Eos::Isothermal][pick(v[7], 2)?],
        base_pressure: v[8],
        viscosity: [
            Viscosity::Laminar,
            Viscosity::ArtificialUnilateral,
            Viscosity::ArtificialBilateral,
        ][pick(v[9], 3)?],
        artificial_viscosity: v[10],
        use_delta_sph: v[11] != 0.,
        density_delta: v[12],
        eps_min_dis: v[13],
        gravity: v3(&v[14..17]),
        body_force: v3(&v[17..20]),
        free_surface_threshold: v[20],
        shifting,
        granular: Granular {
            rheology: [Rheology::MuOfI, Rheology::Mcc][pick(v[28], 2)?],
            young_modulus: v[29],
            poisson_ratio: v[30],
            mu_fric_s: v[31],
            mu_fric_2: v[32],
            mu_i0: v[33],
            average_diameter: v[34],
            cohesion: v[35],
            mcc_m: v[36],
            mcc_kappa: v[37],
            mcc_lambda: v[38],
            mcc_v_lambda: v[39],
        },
        integrator: match pick(v[40], 4)? {
            3 => Integrator::Implicit(Implicit {
                abs_tol: v[41],
                max_iter: u32::try_from(index(v[42])?).ok()?,
                shifting_beta: v[43],
                xsph_eps: v[22],
                density_projection: v[44] != 0.,
                solver: *SolverType::ALL.get(index(v[47])?)?,
                rel_tol: v[48],
            }),
            k => [Integrator::Euler, Integrator::Rk2, Integrator::Symplectic][k],
        },
        domain_min: Vec3::ZERO,
        domain_max: Vec3::ZERO,
        periodic: [false; 3],
        density_reinit_steps: u32::try_from(index(v[46])?)
            .ok()
            .filter(|&n| n <= i32::MAX as u32)?,
        proximity_search_steps: u32::try_from(index(v[45])?).ok().filter(|&n| n >= 1)?,
        variable_time_step: false,
        boundary_method: crate::sph::boundary::Method::Adami,
        consistent_gradient: false,
        consistent_laplacian: false,
    })
}

fn create(input: &[f64]) -> Option<(System, Option<CrmTerrain>)> {
    // Configuration, layers, depth-pressure flag and zero height, initial velocity (3), box
    // size (3), box position (3), wall flags, body and shape counts, moving-patch flag, buffer
    // and shift distances, compiled-quirks flag, computational-domain flag, its minimum (3) and
    // maximum (3), the mask of its periodic axes (1 x, 2 y, 4 z) and the number of FEA surfaces.
    let head_len = CONFIG_VALUES + 28;
    let head = input.get(..head_len)?;
    let c = config(&head[..CONFIG_VALUES])?;
    let h = &head[CONFIG_VALUES..];
    let (n_bodies, n_shapes) = (index(h[13])?, index(h[14])?);
    let n_surfaces = index(h[27])?;
    if n_bodies > MAX_BODIES || n_shapes > MAX_SHAPES || n_surfaces > MAX_BODIES {
        return None;
    }
    let surfaces_at = head_len + BODY_WIDTH * n_bodies + SHAPE_WIDTH * n_shapes;
    if input.len() < surfaces_at || !input.iter().all(|x| x.is_finite()) {
        return None;
    }
    let mut surfaces = Data(&input[surfaces_at..]);
    let mut p = Problem::new(Grid::Cartesian, c.d0, index(h[0])?)?;
    match index(h[19])? {
        0 => {}
        1 => {
            let mask = index(h[26])?;
            if mask > 7 {
                return None;
            }
            let bc = [1, 2, 4].map(|bit| {
                if mask & bit != 0 {
                    BcType::Periodic
                } else {
                    BcType::None
                }
            });
            let domain = Aabb {
                min: v3(&h[20..23]),
                max: v3(&h[23..26]),
            };
            if !(domain.min.x < domain.max.x
                && domain.min.y < domain.max.y
                && domain.min.z < domain.max.z
                && p.set_computational_domain(domain, bc))
            {
                return None;
            }
        }
        _ => return None,
    }
    let mut terrain = match index(h[15])? {
        0 => {
            p.construct_box(
                v3(&h[6..9]),
                v3(&h[9..12]),
                i32::try_from(index(h[12])?).ok()?,
            )
            .ok()?;
            None
        }
        1 => {
            let relocated = DefaultProperties {
                rho0: c.rho0,
                mu0: c.mu0,
            };
            let mut t =
                CrmTerrain::moving_patch(c.d0, index(h[0])?, relocated, v3(&h[6..9]), h[16], h[17])
                    .ok()?;
            t.set_compiled_quirks(h[18] != 0.);
            Some(t)
        }
        _ => return None,
    };
    for _ in 0..n_surfaces {
        let check_embedded = surfaces.take(1)?[0] != 0.;
        p.add_fea_surface(surfaces.surface()?, check_embedded)?;
    }
    // The moving patch is not a problem with surfaces.
    if !surfaces.0.is_empty() || (terrain.is_some() && n_surfaces > 0) {
        return None;
    }
    let mcc = c.problem == Physics::Crm && c.granular.rheology == Rheology::Mcc;
    let props = ParticleProperties {
        density: c.rho0,
        viscosity: c.mu0,
        sound_speed: c.sound_speed,
        gravity: c.gravity,
        zero_height: (h[1] != 0.).then_some(h[2]),
        velocity: Some(v3(&h[3..6])),
        mcc_spacing: mcc.then_some(c.d0),
        base_pressure: c.base_pressure,
    };
    let rows = &input[head_len..surfaces_at];
    let (body_rows, shape_rows) = rows.split_at(BODY_WIDTH * n_bodies);
    let mut shapes = shape_rows
        .as_chunks::<SHAPE_WIDTH>()
        .0
        .iter()
        .map(|r| shape(r));
    let mut bodies = Vec::with_capacity(n_bodies);
    for b in body_rows.as_chunks::<BODY_WIDTH>().0 {
        // Position (3), quaternion (4), velocity (3), acceleration (3), angular velocity (3) and
        // acceleration (3) in body axes, flags, shape count.
        let flags = index(b[19])?;
        if flags > 3 {
            return None;
        }
        if flags & 2 != 0 {
            match &mut terrain {
                Some(t) => t.set_body_grid_bce(bodies.len(), true),
                None => p.set_body_grid_bce(bodies.len(), true),
            }
        }
        let count = index(b[20])?;
        let list = shapes.by_ref().take(count).collect::<Option<Vec<_>>>()?;
        if list.len() != count {
            return None;
        }
        bodies.push(ProblemBody {
            shapes: list,
            state: BodyState {
                position: v3(&b[0..3]),
                orientation: Quat::new(b[3], b[4], b[5], b[6]),
                velocity: v3(&b[7..10]),
                acceleration: v3(&b[10..13]),
                angular_velocity: v3(&b[13..16]),
                angular_acceleration: v3(&b[16..19]),
            },
            check_embedded: flags & 1 != 0,
        });
    }
    if shapes.next().is_some() {
        return None;
    }
    let (mut s, _) = match &terrain {
        Some(t) => t.system(c, &props, &bodies).ok()?,
        None => System::from_problem(&mut p, c, &props, &bodies).ok()?,
    };
    s.set_compiled_quirks(h[18] != 0.);
    Some((s, terrain))
}

/// Build the system of the input block (`mesh_values`): the configuration of [config], then
/// the number of boundary layers, the depth-pressure flag and its zero height (m), the initial
/// velocity (m/s), the size and position of the fluid box (m) with its wall flags
/// (`ChFsiProblemCartesian::Construct`), the number of bodies and of shapes, the moving-patch
/// flag with the buffer and shift distances (m), the compiled-quirks flag of the step
/// (`System::set_compiled_quirks`) and of `CRMTerrain` (with the moving-patch flag the box is
/// the patch of `ConstructMovingPatch`, its position and wall flags
/// unused, see [sph_run_synchronize]), the computational-domain flag with the minimum and
/// maximum corners (m) and the mask of the periodic axes (1 x, 2 y, 4 z) of
/// `SetComputationalDomain` (flag 0: the box of all markers grown by the boundary layers), the number
/// of FEA surfaces, one row per body
/// (position, quaternion, velocity, acceleration, angular velocity and acceleration in body axes,
/// flags (1 for embedded check, 2 for Cartesian BCE), shape count) and one row per shape (kind 0 sphere,
/// 1 box, 2 cylinder, center, quaternion, dimensions), and per FEA surface its embedded check and the
/// values of [super::sph_problem::Data::surface]. Replaces the SPH system of the instance
/// (a coupled system of [sph_run_create_yaml] too) and returns its marker count, or -1 (previous
/// system kept) for rejected input.
#[no_mangle]
pub extern "C" fn sph_run_create() -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    match create(&input) {
        Some((s, terrain)) => {
            let n = s.state().position.len() as i32;
            replace_fsi(None, None);
            RUN.with_borrow_mut(|slot| *slot = Some((s, None, terrain)));
            n
        }
        None => -1,
    }
}

enum Built {
    Fluid(Box<System>),
    Coupled(Box<SphFsi>),
}

/// Make `s` the system of [sph_run_create]. Returns the marker count.
pub(super) fn put_fluid(s: System) -> i32 {
    let n = s.state().position.len() as i32;
    replace_fsi(None, None);
    RUN.with_borrow_mut(|slot| *slot = Some((s, None, None)));
    n
}

/// Make `f` the coupled system of [sph_fsi_step]. Returns the marker count.
pub(super) fn put_coupled(f: SphFsi) -> i32 {
    let n = f.fsi.fluid().state().position.len() as i32;
    RUN.with_borrow_mut(|slot| *slot = None);
    replace_fsi(Some(f), None);
    n
}

/// Read the coupled system of [sph_fsi_step]; None without one.
pub(super) fn coupled<R>(f: impl FnOnce(&SphFsi) -> R) -> Option<R> {
    FSI.with_borrow(|slot| slot.as_ref().map(f))
}

// The fluid file of ChParserSphYAML (kind 0) or the FSI wrapper of ChParserFsiYAML (kind 1).
fn create_yaml(kind: u32, quirks: bool) -> Result<Built, String> {
    let input = super::geometry::INPUT.with_borrow(Clone::clone);
    if input.len() > MAX_YAML_INPUT {
        return Err("the input is larger than 4 MiB".into());
    }
    let text = std::str::from_utf8(&input).map_err(|_| "invalid UTF-8".to_owned())?;
    let mut fields = text.split('\0');
    let mut next = || fields.next().ok_or_else(|| "missing field".to_owned());
    let (reference, label, text) = (next()?, next()?, next()?);
    let parts = super::chassis::read_parts(fields).ok_or_else(|| "invalid file list".to_owned())?;
    if parts.len() > MAX_YAML_FILES {
        return Err("more than 256 files".into());
    }
    let read = |name: &str| parts.get(name).map(|text| (*text).to_owned());
    let exists = |name: &str| parts.contains_key(name);
    let options = ReadOptions {
        compiled_quirks: quirks,
    };
    match kind {
        0 => {
            let d = SphDescription::load(label, text, &read, options).map_err(|e| e.to_string())?;
            let s = d.fluid_system().map_err(|e| e.to_string())?;
            Ok(Built::Fluid(Box::new(s)))
        }
        1 => {
            let d = FsiDescription::load_with(text, &read, reference, &exists, options)
                .map_err(|e| e.to_string())?;
            Ok(Built::Coupled(Box::new(
                d.sph_system_with(options).map_err(|e| e.to_string())?,
            )))
        }
        _ => Err("unknown kind".into()),
    }
}

/// Build from YAML files: INPUT holds `reference NUL label NUL text`, then `NUL name NUL text`
/// for every file that the document names (at most 256, 4 MiB in all). Kind 0 reads a fluid
/// file of `ChParserSphYAML` (`SphDescription`, `Problem::from_description`,
/// `Config::from_description`) into the system of [sph_run_create], without bodies; kind 1 reads
/// an FSI wrapper of `ChParserFsiYAML` into the coupled system of `FsiDescription::sph_system`
/// ([sph_fsi_step], [sph_fsi_state]). Either kind replaces the SPH system of the instance, the
/// other kind included. `quirks` reads the fluid files with `compiled_quirks`.
/// Returns the marker count, or -1 (the previous system kept) with the reason for
/// [sph_run_reason].
#[no_mangle]
pub extern "C" fn sph_run_create_yaml(kind: u32, quirks: bool) -> i32 {
    match create_yaml(kind, quirks) {
        Ok(Built::Fluid(s)) => put_fluid(*s),
        Ok(Built::Coupled(f)) => put_coupled(*f),
        Err(reason) => {
            REASON.with_borrow_mut(|r| *r = reason);
            -1
        }
    }
}

/// Copy the reason of the last refused [sph_run_create_yaml] into INPUT (`diagnostic_buffer`)
/// and return its length in bytes, 0 when no call was refused.
#[no_mangle]
pub extern "C" fn sph_run_reason() -> i32 {
    super::mesh_io::text(REASON.with_borrow(Clone::clone))
}

thread_local! {
    /// The clock reading of the caller (ns) and the unfinished step of [sph_fsi_stage]; any other
    /// change of the coupled system drops the step.
    static CLOCK: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    static FSI_STEP: RefCell<Option<StagedStep<System>>> = const { RefCell::new(None) };
    /// The terrain of the coupled system, see [sph_run_register_vehicle].
    static CRM: RefCell<Option<CrmTerrain>> = const { RefCell::new(None) };
}

fn fsi_mut<R>(f: impl FnOnce(&mut Option<SphFsi>) -> R) -> R {
    FSI_STEP.with_borrow_mut(|p| *p = None);
    FSI.with_borrow_mut(f)
}

// Controller names are UTF-8 in INPUT. A clock callback may re-enter the module
// during a staged step. Refuse a command then without cancelling the step.
fn yaml_command(apply: impl FnOnce(&mut SphFsi, &str) -> Option<()>) -> i32 {
    if FSI.with_borrow(Option::is_none) {
        return -1;
    }
    if FSI_STEP.with_borrow(Option::is_some) {
        return 0;
    }
    let ok = super::geometry::INPUT.with_borrow(|bytes| {
        let name = std::str::from_utf8(bytes).ok()?;
        FSI.with_borrow_mut(|slot| apply(slot.as_mut()?, name))
    });
    i32::from(ok.is_some())
}

/// Apply a motor controller setpoint. Returns 1 on success.
#[no_mangle]
pub extern "C" fn sph_fsi_set_actuation(value: f64) -> i32 {
    yaml_command(|s, name| s.set_actuation(name, value))
}

/// Apply a force or torque controller vector. Returns 1 on success.
#[no_mangle]
pub extern "C" fn sph_fsi_set_load(x: f64, y: f64, z: f64) -> i32 {
    yaml_command(|s, name| s.set_load(name, Vec3::new(x, y, z)))
}

/// Select the cached loads, gravity and interface behavior of the compiled C++.
#[no_mangle]
pub extern "C" fn sph_fsi_compiled_quirks(on: bool) -> i32 {
    if FSI_STEP.with_borrow(Option::is_some) {
        return 0;
    }
    FSI.with_borrow_mut(|slot| {
        let Some(s) = slot else {
            return -1;
        };
        s.fsi.set_compiled_quirks(on);
        1
    })
}

// Replace the coupled system and the terrain of [sph_run_register_vehicle].
fn replace_fsi(fsi: Option<SphFsi>, terrain: Option<CrmTerrain>) {
    fsi_mut(|slot| *slot = fsi);
    CRM.with_borrow_mut(|slot| *slot = terrain);
}

// One stage of a coupling step (see [sph_fsi_stage]).
fn stage<F: FluidPhase>(
    fsi: &mut FsiSystem<F>,
    system: &mut physics::System,
    pending: &mut Option<StagedStep<F>>,
    dt: Option<f64>,
    now: f64,
) -> i32 {
    // The step in progress; an error drops it.
    let last = pending.take();
    if !(now.is_finite() && now >= 0.) {
        return -1;
    }
    CLOCK.set((now * 1e6) as u64);
    let staged = match dt {
        Some(dt) => {
            fsi.set_clock(Some(|| CLOCK.get()));
            fsi.begin_step(system, dt).ok()
        }
        None => last,
    };
    let Some(mut staged) = staged else {
        return -1;
    };
    match staged.advance() {
        Ok(true) => {
            *pending = Some(staged);
            1
        }
        Ok(false) if staged.finish(fsi, system) => 0,
        _ => -1,
    }
}

/// [sph_fsi_step] with the clock of the caller, which the module cannot read: `begin` starts a
/// coupling step of `dt` (s, 0 for the step of the wrapper) and runs its first fluid sub-step,
/// multibody sub-step or exchange, a call without it the next one. `now` is the clock (ms) at the
/// call, which ends the timer of the stage before. Returns 1 while stages are left, 0 once the
/// step is complete (then [sph_fsi_timers] holds its timers), or -1 for an error or without a
/// system or a step in progress (step dropped, both phases unchanged).
#[no_mangle]
pub extern "C" fn sph_fsi_stage(begin: bool, dt: f64, now: f64) -> i32 {
    FSI.with_borrow_mut(|slot| {
        let Some(f) = slot.as_mut() else {
            return -1;
        };
        let dt = begin.then_some(if dt == 0. { f.step } else { dt });
        FSI_STEP.with_borrow_mut(|p| stage(&mut f.fsi, &mut f.system, p, dt, now))
    })
}

// GetTimerStep, GetTimerCFD, GetTimerMBD and GetTimerFSI (s), GetRtf, GetRtfCFD, GetRtfMBD,
// GetRatioMBD, the coupling scheme, the fluid and multibody steps (s) and the verbose flag.
fn timer_values<F: FluidPhase>(fsi: &FsiSystem<F>) -> Vec<f64> {
    let (t, (rtf_cfd, rtf_mbd)) = (fsi.timers(), fsi.rtf_phases());
    let (cfd, mbd) = fsi.step_sizes();
    let scheme = f64::from(fsi.coupling_scheme() == CouplingScheme::Sequential);
    let verbose = f64::from(fsi.verbose());
    vec![
        t.step,
        t.cfd,
        t.mbd,
        t.fsi,
        fsi.rtf(),
        rtf_cfd,
        rtf_mbd,
        fsi.ratio_mbd(),
        scheme,
        cfd,
        mbd,
        verbose,
    ]
}

/// Publish the timers of the last step of [sph_fsi_stage] (s): coupling step, last fluid
/// sub-step, last multibody sub-step, exchanges; then `GetRtf`, `GetRtfCFD`, `GetRtfMBD`,
/// `GetRatioMBD` (-1 before a timed step), the coupling scheme, the fluid and multibody steps (s)
/// and the verbose flag. Returns 12, or -1 without a system.
#[no_mangle]
pub extern "C" fn sph_fsi_timers() -> i32 {
    match FSI.with_borrow(|slot| slot.as_ref().map(|f| timer_values(&f.fsi))) {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

/// Advance the coupled system by `dt` (s), or by the step of its wrapper for `dt` = 0
/// (`ChFsiSystem::DoStepDynamics`). Returns 1, or -1 without a system, for a step of more than
/// `fsi::MAX_SUBSTEPS` steps of either phase or for a failed step
/// (both phases unchanged).
#[no_mangle]
pub extern "C" fn sph_fsi_step(dt: f64) -> i32 {
    fsi_mut(|slot| {
        let Some(f) = slot.as_mut() else {
            return -1;
        };
        let h = if dt == 0. { f.step } else { dt };
        f.fsi.set_clock(None);
        match f.fsi.step(&mut f.system, h) {
            Ok(()) => 1,
            Err(_) => -1,
        }
    })
}

/// The frame acceleration of `SetFrameAcceleration` with a `ChFunctionSine`: direction `d`
/// (any length) and the value `amplitude sin(2 pi frequency t + phase) + shift` (m/s²). A zero
/// direction clears it. None for a non-finite value.
fn sine_frame(d: Vec3, sine: [f64; 4]) -> Option<Option<crate::fsi::FrameAcceleration>> {
    use std::rc::Rc;
    if !(d.is_finite() && sine.iter().all(|x| x.is_finite())) {
        return None;
    }
    if d == Vec3::new(0., 0., 0.) {
        return Some(None);
    }
    let [a, f, p, c] = sine;
    let value = move |t: f64| crate::functions::sine(t, a, f, p, c)[0];
    crate::fsi::FrameAcceleration::new(d, Rc::new(value)).map(Some)
}

/// `SetGravitationalAcceleration` of the coupled system: the gravity (m/s²) of the fluid and the
/// multibody system and the base of the frame acceleration. Returns 1, or -1 without a system or
/// for a non-finite or refused gravity (both phases unchanged).
#[no_mangle]
pub extern "C" fn sph_fsi_gravity(x: f64, y: f64, z: f64) -> i32 {
    fsi_mut(|slot| match slot.as_mut() {
        Some(f) => {
            if f.fsi.set_gravity(&mut f.system, Vec3::new(x, y, z)) {
                1
            } else {
                -1
            }
        }
        None => -1,
    })
}

/// `SetFrameAcceleration` of the coupled system with a `ChFunctionSine` (see [sine_frame]): each
/// coupling step at time t hands both phases the gravity g - a(t) d / |d|, where g is the set
/// gravity or else the multibody gravity at the first step. A zero direction clears it. Returns 1,
/// or -1 without a system or for a non-finite value (system unchanged).
#[no_mangle]
pub extern "C" fn sph_fsi_frame(
    dx: f64,
    dy: f64,
    dz: f64,
    amplitude: f64,
    frequency: f64,
    phase: f64,
    shift: f64,
) -> i32 {
    let Some(frame) = sine_frame(Vec3::new(dx, dy, dz), [amplitude, frequency, phase, shift])
    else {
        return -1;
    };
    fsi_mut(|slot| match slot.as_mut() {
        Some(f) => {
            f.fsi.set_frame_acceleration(frame);
            1
        }
        None => -1,
    })
}

/// `SetCouplingScheme` of the coupled system: 0 CONCURRENT, 1 SEQUENTIAL. Returns 1, or -1
/// without a system or for another value.
#[no_mangle]
pub extern "C" fn sph_fsi_scheme(scheme: u32) -> i32 {
    let s = match scheme {
        0 => CouplingScheme::Concurrent,
        1 => CouplingScheme::Sequential,
        _ => return -1,
    };
    fsi_mut(|slot| match slot.as_mut() {
        Some(f) => {
            f.fsi.set_coupling_scheme(s);
            1
        }
        None => -1,
    })
}

/// The last FSI exchange in mesh node order: count, then position, velocity, acceleration
/// and fluid force per node (absolute axes, SI).
#[no_mangle]
pub extern "C" fn sph_fsi_nodes() -> i32 {
    FSI.with_borrow(|slot| {
        let Some(f) = slot else { return -1 };
        let nodes = f.fsi.nodes();
        let mut out = Vec::with_capacity(1 + 12 * nodes.len());
        out.push(nodes.len() as f64);
        for (n, force) in nodes.iter().zip(f.fsi.node_forces()) {
            for v in [n.pos, n.vel, n.acc, force] {
                out.extend([v.x, v.y, v.z]);
            }
        }
        publish(out) as i32
    })
}

/// Publish the coupled system: time, co-simulation step, fluid and multibody steps, the number
/// of FSI bodies, fluid particles and wall markers, then per FSI body its multibody index,
/// position (m), quaternion, velocity (m/s), angular velocity (rad/s, absolute axes), and the
/// fluid force (N) and torque (N m, about the center of mass) of the last exchange (20 values),
/// then 19 values per marker as [sph_run_state]. Returns the number of values, or -1 without a
/// system.
#[no_mangle]
pub extern "C" fn sph_fsi_state() -> i32 {
    let out = FSI.with_borrow(|slot| {
        let f = slot.as_ref()?;
        let fluid = f.fsi.fluid();
        let a = fluid.state();
        let n = a.position.len();
        let mut out = Vec::new();
        out.try_reserve_exact(7 + 20 * f.fsi.bodies().count() + 19 * n)
            .ok()?;
        let (cfd, mbd) = f.fsi.step_sizes();
        out.extend([
            f.fsi.time(),
            f.step,
            cfd,
            mbd,
            f.fsi.bodies().count() as f64,
            fluid.num_fluid() as f64,
            fluid.num_wall() as f64,
        ]);
        for (i, id) in f.fsi.bodies().enumerate() {
            let b = f.system.body(id)?;
            let (force, torque) = f.fsi.body_load(i)?;
            let (p, q, v, w) = (
                b.position,
                f.com_rotation(id)?,
                b.velocity,
                b.angular_velocity,
            );
            out.extend([id as f64, p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z]);
            out.extend([
                w.x, w.y, w.z, force.x, force.y, force.z, torque.x, torque.y, torque.z,
            ]);
        }
        for i in 0..n {
            state_values(&mut out, a, i);
        }
        Some(out)
    });
    match out {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

/// Values before the body rows of [fsi_spring_create], values per body row, most bodies.
const SPRING_HEAD: usize = 15;
const SPRING_BODY: usize = 26;
const SPRING_STATE: usize = 23;
const SPRING_BODIES: usize = 64;

/// The coupling of [fsi_spring_create] and its multibody system.
pub(super) type Spring = (FsiSystem<crate::fsi::SpringFluid>, physics::System);

thread_local! {
    static SPRING: RefCell<Option<Spring>> = const { RefCell::new(None) };
}

pub(super) fn spring<R>(f: impl FnOnce(&Spring) -> R) -> Option<R> {
    SPRING.with_borrow(|slot| slot.as_ref().map(f))
}

thread_local! {
    /// The unfinished step of [fsi_spring_stage]; any other change of the system drops it.
    static SPRING_STEP: RefCell<Option<StagedStep<crate::fsi::SpringFluid>>> =
        const { RefCell::new(None) };
}

pub(super) fn spring_mut<R>(f: impl FnOnce(&mut Option<Spring>) -> R) -> R {
    SPRING_STEP.with_borrow_mut(|p| *p = None);
    SPRING.with_borrow_mut(f)
}

// Mass, inertia (3), position (3), quaternion (4), velocity (3), angular velocity (3), acceleration
// (3) and angular acceleration (3) of a free body, the vectors in absolute axes.
fn spring_body(r: &[f64]) -> Option<physics::Body> {
    let mut b = physics::Body::new(r[0], v3(&r[4..7])).ok()?;
    b.inertia = v3(&r[1..4]);
    b.orientation = Quat::new(r[7], r[8], r[9], r[10]);
    b.velocity = v3(&r[11..14]);
    b.angular_velocity = v3(&r[14..17]);
    b.acceleration = v3(&r[17..20]);
    b.angular_acceleration = v3(&r[20..23]);
    Some(b)
}

fn spring_create(v: &[f64]) -> Option<Spring> {
    use crate::fsi::SpringFluid;
    let head = v.get(..SPRING_HEAD)?;
    let n = index(head[14])?;
    if n > SPRING_BODIES
        || v.len() != SPRING_HEAD + SPRING_BODY * n
        || !v.iter().all(|x| x.is_finite())
    {
        return None;
    }
    let scheme = match index(head[0])? {
        0 => CouplingScheme::Concurrent,
        1 => CouplingScheme::Sequential,
        _ => return None,
    };
    let mut system = physics::System::new(v3(&head[3..6]));
    let mut anchors = Vec::with_capacity(n);
    for r in v[SPRING_HEAD..].as_chunks::<SPRING_BODY>().0 {
        system.add_body(spring_body(r)?);
        anchors.push(v3(&r[SPRING_STATE..]));
    }
    let fluid = SpringFluid::new(
        anchors,
        [head[6], head[7], head[8], head[9], head[10]],
        v3(&head[11..14]),
    )?;
    let ids: Vec<usize> = (0..n).collect();
    let mut fsi = FsiSystem::new(fluid, &mut system, &ids, head[1]).ok()?;
    fsi.set_coupling_scheme(scheme);
    if !fsi.set_step_size_mbd(head[2]) {
        return None;
    }
    Some((fsi, system))
}

/// The coupling of `ChFsiSystem` with the stub fluid of src/tests/rust/fsi-coupling.sh
/// ([crate::fsi::SpringFluid]) and free bodies of a [physics::System]. `mesh_values` holds the
/// scheme (0 CONCURRENT, 1 SEQUENTIAL), the fluid and multibody steps (s), the gravity (3), the
/// gains k, c, m_a, k_r, m_r, the torque axis (3) and the body count (at most 64), then per body
/// the mass (kg), inertia (3, kg m^2), position (3), quaternion (4), velocity (3), angular
/// velocity (3), acceleration (3), angular acceleration (3; all in absolute axes) and anchor (3). Returns the body count, or -1 (previous system
/// kept) for rejected input.
#[no_mangle]
pub extern "C" fn fsi_spring_create() -> i32 {
    let input = DATA.with_borrow_mut(std::mem::take);
    match spring_create(&input) {
        Some(s) => {
            let n = s.0.bodies().count() as i32;
            spring_mut(|slot| *slot = Some(s));
            n
        }
        None => -1,
    }
}

/// [sph_fsi_gravity] for the system of [fsi_spring_create].
#[no_mangle]
pub extern "C" fn fsi_spring_gravity(x: f64, y: f64, z: f64) -> i32 {
    spring_mut(|slot| match slot.as_mut() {
        Some((fsi, system)) => {
            if fsi.set_gravity(system, Vec3::new(x, y, z)) {
                1
            } else {
                -1
            }
        }
        None => -1,
    })
}

/// [sph_fsi_frame] for the system of [fsi_spring_create].
#[no_mangle]
pub extern "C" fn fsi_spring_frame(
    dx: f64,
    dy: f64,
    dz: f64,
    amplitude: f64,
    frequency: f64,
    phase: f64,
    shift: f64,
) -> i32 {
    let Some(frame) = sine_frame(Vec3::new(dx, dy, dz), [amplitude, frequency, phase, shift])
    else {
        return -1;
    };
    spring_mut(|slot| match slot.as_mut() {
        Some((fsi, _)) => {
            fsi.set_frame_acceleration(frame);
            1
        }
        None => -1,
    })
}

/// `ChFsiSystem::DoStepDynamics` of [fsi_spring_create] by `dt` (s). Returns 1, or -1 without a
/// system or for a refused or failed step (both phases unchanged).
#[no_mangle]
pub extern "C" fn fsi_spring_step(dt: f64) -> i32 {
    spring_mut(|slot| match slot.as_mut() {
        Some((fsi, system)) => {
            fsi.set_clock(None);
            match fsi.step(system, dt) {
                Ok(()) => 1,
                Err(_) => -1,
            }
        }
        None => -1,
    })
}

/// [sph_fsi_stage] for the system of [fsi_spring_create] (`dt` in s).
#[no_mangle]
pub extern "C" fn fsi_spring_stage(begin: bool, dt: f64, now: f64) -> i32 {
    SPRING.with_borrow_mut(|slot| {
        let Some((fsi, system)) = slot.as_mut() else {
            return -1;
        };
        let dt = begin.then_some(dt);
        SPRING_STEP.with_borrow_mut(|p| stage(fsi, system, p, dt, now))
    })
}

// The timers of the current batch of [sph_fsi_benchmark] and [fsi_spring_benchmark].
thread_local! {
    static BENCHMARK: Cell<BenchmarkTimers> = const { Cell::new(BenchmarkTimers {
        step: 0.,
        cfd: 0.,
        mbs: 0.,
        compiled_quirks: false,
    }) };
}

fn benchmark<F: FluidPhase>(fsi: &FsiSystem<F>, action: u32, quirks: bool) -> i32 {
    let mut t = BENCHMARK.get();
    t.compiled_quirks = quirks;
    match action {
        0 => t.reset(fsi),
        1 => t.update(fsi),
        2 => {
            let report = t.report().map(|c| c.1);
            return publish([&[t.step, t.cfd, t.mbs], &report[..]].concat()) as i32;
        }
        _ => return -1,
    }
    BENCHMARK.set(t);
    1
}

/// `ChFsiBenchmarkTest` (`fsi::benchmark::BenchmarkTimers`) on the system of
/// [sph_run_create_yaml]: `ResetTimers` (action 0), `UpdateTimers` (1) after a step with a clock, or
/// (2) publish the sums of the step, fluid and multibody timers (s) and the three counters of
/// `Report` (ms). One batch at a time per instance. Returns 1 or the value count, or -1 without a
/// system or for another action.
#[no_mangle]
pub extern "C" fn sph_fsi_benchmark(action: u32, quirks: bool) -> i32 {
    FSI.with_borrow(|slot| {
        slot.as_ref()
            .map_or(-1, |f| benchmark(&f.fsi, action, quirks))
    })
}

/// [sph_fsi_benchmark] for the system of [fsi_spring_create].
#[no_mangle]
pub extern "C" fn fsi_spring_benchmark(action: u32, quirks: bool) -> i32 {
    SPRING.with_borrow(|slot| {
        slot.as_ref()
            .map_or(-1, |(fsi, _)| benchmark(fsi, action, quirks))
    })
}

/// [sph_fsi_timers] for the system of [fsi_spring_create].
#[no_mangle]
pub extern "C" fn fsi_spring_timers() -> i32 {
    match SPRING.with_borrow(|slot| slot.as_ref().map(|(fsi, _)| timer_values(fsi))) {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

/// One setting of the system of [fsi_spring_create]: `SetRtf` (0, any number), `SetVerbose` (1,
/// 0 or 1; the module prints nothing) or `SetCouplingScheme` (2, 0 CONCURRENT or 1 SEQUENTIAL).
/// Returns 1, or -1 without a system or for another setting or value (unchanged).
#[no_mangle]
pub extern "C" fn fsi_spring_setting(what: u32, value: f64) -> i32 {
    let flag = index(value).filter(|&v| v <= 1);
    spring_mut(|slot| match (slot.as_mut(), what, flag) {
        (Some((fsi, _)), 0, _) if value.is_finite() => {
            fsi.set_rtf(value);
            1
        }
        (Some((fsi, _)), 1, Some(on)) => {
            fsi.set_verbose(on == 1);
            1
        }
        (Some((fsi, _)), 2, Some(scheme)) => {
            fsi.set_coupling_scheme(if scheme == 0 {
                CouplingScheme::Concurrent
            } else {
                CouplingScheme::Sequential
            });
            1
        }
        _ => -1,
    })
}

/// `AttachMultibodySystem` for the system of [fsi_spring_create]: replace its multibody system.
/// `mesh_values` holds the gravity (3) and per body the first 23 values of the body rows of
/// [fsi_spring_create]. Returns the body count, or -1 (system unchanged) without a system, for
/// another body count or for a rejected body.
#[no_mangle]
pub extern "C" fn fsi_spring_attach_bodies() -> i32 {
    let v = DATA.with_borrow_mut(std::mem::take);
    let read = || {
        let (rows, rest) = v.get(3..)?.as_chunks::<SPRING_STATE>();
        if !rest.is_empty() || !v.iter().all(|x| x.is_finite()) {
            return None;
        }
        let mut system = physics::System::new(v3(&v[..3]));
        for r in rows {
            system.add_body(spring_body(r)?);
        }
        Some((system, rows.len()))
    };
    let Some((mut new, n)) = read() else {
        return -1;
    };
    spring_mut(|slot| match slot.as_mut() {
        Some((fsi, system)) => {
            let ids: Vec<usize> = (0..n).collect();
            if !fsi.attach_multibody_system(&mut new, &ids) {
                return -1;
            }
            *system = new;
            n as i32
        }
        None => -1,
    })
}

/// `AttachFluidSystem` for the system of [fsi_spring_create]: replace the stub fluid.
/// `mesh_values` holds its gains k, c, m_a, k_r, m_r, the torque axis (3) and an anchor (3) per
/// body. Returns the body count, or -1 (system unchanged) without a system, for another body
/// count or for a rejected value.
#[no_mangle]
pub extern "C" fn fsi_spring_attach_fluid() -> i32 {
    let v = DATA.with_borrow_mut(std::mem::take);
    let read = || {
        let (rows, rest) = v.get(8..)?.as_chunks::<3>();
        if !rest.is_empty() || !v.iter().all(|x| x.is_finite()) {
            return None;
        }
        let anchors = rows.iter().map(|r| v3(r)).collect();
        crate::fsi::SpringFluid::new(anchors, [v[0], v[1], v[2], v[3], v[4]], v3(&v[5..8]))
    };
    let Some(fluid) = read() else {
        return -1;
    };
    spring_mut(|slot| match slot.as_mut() {
        Some((fsi, system)) => {
            if fsi.attach_fluid_system(fluid, system) {
                fsi.bodies().count() as i32
            } else {
                -1
            }
        }
        None => -1,
    })
}

/// `GetMultibodySystem` for the system of [fsi_spring_create]: publish its gravity (m/s²) and time
/// (s), then per body the mass (kg) and inertia (3, kg m²). Returns the number of values, or -1
/// without a system.
#[no_mangle]
pub extern "C" fn fsi_spring_multibody() -> i32 {
    let out = SPRING.with_borrow(|slot| {
        let (fsi, system) = slot.as_ref()?;
        let g = system.gravity;
        let mut out = vec![g.x, g.y, g.z, system.time()];
        for id in fsi.bodies() {
            let b = system.body(id)?;
            out.extend([b.mass(), b.inertia.x, b.inertia.y, b.inertia.z]);
        }
        Some(out)
    });
    match out {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

/// `compiled_quirks` of the system of [fsi_spring_create] (0 off, 1 on): the first multibody
/// sub-step of each coupling step takes the gravity of the previous one, as the compiled
/// ChFsiSystem does ([crate::fsi::FsiSystem::set_compiled_quirks]). Returns 1, or -1 without a
/// system or for another value.
#[no_mangle]
pub extern "C" fn fsi_spring_compiled_quirks(on: u32) -> i32 {
    spring_mut(|slot| match (slot.as_mut(), on) {
        (Some((fsi, _)), 0 | 1) => {
            fsi.set_compiled_quirks(on == 1);
            1
        }
        _ => -1,
    })
}

/// `SetStepSizeCFD` and `SetStepsizeMBD` of the system of [fsi_spring_create] after
/// construction (s). Returns 1, or -1 without a system or for a step that is not positive and
/// finite (both unchanged).
#[no_mangle]
pub extern "C" fn fsi_spring_step_sizes(cfd: f64, mbd: f64) -> i32 {
    spring_mut(|slot| match slot.as_mut() {
        Some((fsi, _)) if [cfd, mbd].iter().all(|h| h.is_finite() && *h > 0.) => {
            fsi.set_step_size_cfd(cfd);
            fsi.set_step_size_mbd(mbd);
            1
        }
        _ => -1,
    })
}

/// Largest number of multibody sub-steps that [fsi_spring_mbd_plan] accepts.
const MAX_MBD_PLAN: usize = 1 << 16;

/// `RegisterMBDCallback` of the system of [fsi_spring_create]: `on` 1 registers an
/// `MBDCallback::Advance` that takes the multibody sub-steps (s) in DATA, in order, in place of
/// `AdvanceMBS`; the wrapper writes the sub-steps that a JavaScript callback returns before each
/// coupling step. `on` 0 removes the callback. Returns 1, or -1 without a system, for more than
/// 65536 sub-steps or a sub-step that is not positive and finite (callback unchanged).
#[no_mangle]
pub extern "C" fn fsi_spring_mbd_plan(on: u32) -> i32 {
    use std::rc::Rc;
    let plan = DATA.with_borrow_mut(std::mem::take);
    let valid = plan.len() <= MAX_MBD_PLAN && plan.iter().all(|h| h.is_finite() && *h > 0.);
    spring_mut(|slot| match (slot.as_mut(), on) {
        (Some((fsi, _)), 0) => {
            fsi.set_mbd_callback(None);
            1
        }
        (Some((fsi, _)), 1) if valid => {
            let advance: Rc<crate::fsi::MbdAdvance> = Rc::new(
                move |s: &mut crate::physics::System, _step: f64, _threshold: f64| {
                    for &h in &plan {
                        s.step(h).map_err(crate::fsi::Error::Rigid)?;
                    }
                    Ok(())
                },
            );
            fsi.set_mbd_callback(Some(advance));
            1
        }
        _ => -1,
    })
}

/// Publish the system of [fsi_spring_create]: the coupling time, the fluid clock and step count,
/// then per body its position (m), quaternion, velocity (m/s), angular velocity (rad/s, absolute
/// axes), acceleration, angular acceleration (absolute axes) and the force (N, absolute axes)
/// and torque (N m, body axes) of its FSI force accumulator (25 values), then the gravity (m/s²)
/// that the fluid last received. Returns the number of values, or -1 without a system.
#[no_mangle]
pub extern "C" fn fsi_spring_state() -> i32 {
    let out = SPRING.with_borrow(|slot| {
        let (fsi, system) = slot.as_ref()?;
        let (clock, frames) = fsi.fluid().clock();
        let mut out = vec![fsi.time(), clock, frames as f64];
        for id in fsi.bodies() {
            let b = system.body(id)?;
            let acc = b.accumulator(0)?;
            let q = b.orientation;
            out.extend([b.position.x, b.position.y, b.position.z, q.w, q.x, q.y, q.z]);
            for v in [
                b.velocity,
                b.angular_velocity,
                b.acceleration,
                b.angular_acceleration,
                acc.force,
                acc.torque,
            ] {
                out.extend([v.x, v.y, v.z]);
            }
        }
        let g = fsi.fluid().gravity();
        out.extend([g.x, g.y, g.z]);
        Some(out)
    });
    match out {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

/// Advance by `dt` (s); with `record` the intermediate results are kept for
/// [sph_run_record]. A step ends the record of the step before it, also when it fails: two
/// records of the largest system would not stay below 96 MiB. Returns 1, or -1 without a system
/// or for a failed step (state unchanged).
#[no_mangle]
pub extern "C" fn sph_run_step(dt: f64, record: bool) -> i32 {
    RUN.with_borrow_mut(|slot| {
        let Some((s, last, _)) = slot.as_mut() else {
            return -1;
        };
        *last = None;
        match s.step_recorded(dt) {
            Ok(r) => {
                *last = record.then_some(r);
                1
            }
            Err(_) => -1,
        }
    })
}

/// Values of a body state as in [sph_run_set_body].
const STATE_VALUES: usize = 19;

// Body states for the multibody system of a vehicle: position, quaternion, velocity, acceleration
// (absolute axes), angular velocity and acceleration (body axes).
fn vehicle_states(rows: &[f64], count: usize) -> Option<Vec<physics::Body>> {
    if rows.len() != count * STATE_VALUES || !rows.iter().all(|x| x.is_finite()) {
        return None;
    }
    let (rows, _) = rows.as_chunks::<STATE_VALUES>();
    rows.iter()
        .map(|r| {
            let mut b = physics::Body::new(1., v3(r)).ok()?;
            b.orientation = Quat::new(r[3], r[4], r[5], r[6]);
            b.velocity = v3(&r[7..]);
            b.acceleration = v3(&r[10..]);
            b.angular_velocity = b.orientation.rotate(v3(&r[13..]));
            b.angular_acceleration = b.orientation.rotate(v3(&r[16..]));
            b.validate().ok()?;
            Some(b)
        })
        .collect()
}

/// `CRMTerrain` with a vehicle: move the moving patch of [sph_run_create] into the coupled system
/// ([sph_fsi_step], [sph_fsi_state]), with the fluid step `step_cfd` (s). DATA holds the state of
/// every FSI body, 19 values each as in [sph_run_set_body]. The vehicle that
/// [sph_fsi_vehicle] registers moves these bodies. The system of [sph_run_create] is gone after it.
/// Returns 1, or -1 (unchanged) without a moving patch with bodies or for a refused state or step.
#[no_mangle]
pub extern "C" fn sph_run_register_vehicle(step_cfd: f64) -> i32 {
    let rows = DATA.with_borrow_mut(std::mem::take);
    let bodies = RUN.with_borrow(|slot| match slot {
        Some((s, _, Some(_))) if s.num_bodies() > 0 => vehicle_states(&rows, s.num_bodies()),
        _ => None,
    });
    let Some(bodies) = bodies.filter(|_| step_cfd.is_finite() && step_cfd > 0.) else {
        return -1;
    };
    let Some((fluid, _, terrain)) = RUN.take() else {
        return -1;
    };
    let mut system = physics::System::new(Vec3::ZERO);
    let ids: Vec<_> = bodies.into_iter().map(|b| system.add_body(b)).collect();
    // The checks above leave no refusal: the states are finite and the slots are free.
    let Ok(fsi) = FsiSystem::new(fluid, &mut system, &ids, step_cfd) else {
        return -1;
    };
    let names = ids.iter().map(|&i| (String::new(), i)).collect();
    let coupled = SphFsi {
        fsi,
        system,
        ground: 0,
        bodies: names,
        removed: Vec::new(),
        step: step_cfd,
    };
    replace_fsi(Some(coupled), terrain);
    1
}

/// `RegisterVehicle` of the terrain of [sph_run_register_vehicle]: the vehicle of the next
/// coupling step ([CrmTerrain::register_vehicle]) leaves the FSI bodies in the states in DATA, 19
/// values each. Returns 1, or -1 (unchanged) without this terrain or for a refused state.
#[no_mangle]
pub extern "C" fn sph_fsi_vehicle() -> i32 {
    let rows = DATA.with_borrow_mut(std::mem::take);
    fsi_mut(|slot| {
        CRM.with_borrow(|terrain| {
            let (Some(f), Some(terrain)) = (slot.as_mut(), terrain) else {
                return -1;
            };
            let Some(states) = vehicle_states(&rows, f.bodies.len()) else {
                return -1;
            };
            let ids: Vec<_> = f.fsi.bodies().collect();
            let advance = move |s: &mut physics::System, _step: f64, _threshold: f64| {
                for (&id, state) in ids.iter().zip(&states) {
                    let b = s.body_mut(id).ok_or(crate::fsi::Error::InvalidInput)?;
                    b.position = state.position;
                    b.orientation = state.orientation;
                    b.velocity = state.velocity;
                    b.acceleration = state.acceleration;
                    b.angular_velocity = state.angular_velocity;
                    b.angular_acceleration = state.angular_acceleration;
                }
                Ok(())
            };
            terrain.register_vehicle(&mut f.fsi, std::rc::Rc::new(advance));
            1
        })
    })
}

/// `CRMTerrain::Synchronize` of the terrain of [sph_run_register_vehicle] with the monitored body
/// at `body_x` (m). Returns 1 when the patch moved, 0 when it did not, or -1 without this terrain
/// or for a non-finite position.
#[no_mangle]
pub extern "C" fn sph_fsi_synchronize(body_x: f64) -> i32 {
    fsi_mut(|slot| {
        CRM.with_borrow_mut(|terrain| match (slot.as_mut(), terrain) {
            (Some(f), Some(t)) if body_x.is_finite() => {
                i32::from(t.synchronize_system(f.fsi.fluid_mut(), body_x))
            }
            _ => -1,
        })
    })
}

/// Publish the fluid force (N) and torque (N m, about the center of mass) of each FSI body at the
/// last exchange, absolute axes, 6 values each. Returns their number, or -1 without a system.
#[no_mangle]
pub extern "C" fn sph_fsi_loads() -> i32 {
    let out = FSI.with_borrow(|slot| {
        let f = &slot.as_ref()?.fsi;
        (0..f.bodies().count())
            .map(|i| f.body_load(i).map(|(a, b)| [a.x, a.y, a.z, b.x, b.y, b.z]))
            .collect::<Option<Vec<_>>>()
    });
    match out {
        Some(v) => publish(v.concat()) as i32,
        None => -1,
    }
}

/// Set the state of body `id`: position (m), quaternion, velocity (m/s) and acceleration
/// (m/s^2) in absolute axes, angular velocity (rad/s) and acceleration (rad/s^2) in body axes.
/// Returns 1, or -1 (unchanged) without a system, for an unknown body or a non-finite state.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn sph_run_set_body(
    id: usize,
    x: f64,
    y: f64,
    z: f64,
    e0: f64,
    e1: f64,
    e2: f64,
    e3: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    wx: f64,
    wy: f64,
    wz: f64,
    bx: f64,
    by: f64,
    bz: f64,
) -> i32 {
    let state = BodyState {
        position: Vec3::new(x, y, z),
        orientation: Quat::new(e0, e1, e2, e3),
        velocity: Vec3::new(vx, vy, vz),
        acceleration: Vec3::new(ax, ay, az),
        angular_velocity: Vec3::new(wx, wy, wz),
        angular_acceleration: Vec3::new(bx, by, bz),
    };
    RUN.with_borrow_mut(
        |slot| match slot.as_mut().map(|(s, _, _)| s.set_body_state(id, state)) {
            Some(true) => 1,
            _ => -1,
        },
    )
}

/// `BCEShift` (`System::shift_walls`) of the wall markers by a vector (m). Returns 1, or -1.
#[no_mangle]
pub extern "C" fn sph_run_shift_walls(x: f64, y: f64, z: f64, quirks: bool) -> i32 {
    let moved = RUN.with_borrow_mut(|slot| {
        let (s, ..) = slot.as_mut()?;
        s.shift_walls(Vec3::new(x, y, z), quirks).then_some(1)
    });
    moved.unwrap_or(-1)
}

/// `SPHShift` (`System::shift_particles`): move the fluid particles of the current run by (x, y, z)
/// (m). Returns 1, or -1 with the system unchanged.
#[no_mangle]
pub extern "C" fn sph_run_shift_particles(x: f64, y: f64, z: f64, quirks: bool) -> i32 {
    let moved = RUN.with_borrow_mut(|slot| {
        let (s, ..) = slot.as_mut()?;
        s.shift_particles(Vec3::new(x, y, z), quirks).then_some(1)
    });
    moved.unwrap_or(-1)
}

/// `AddSphParticle` (`System::set_particle`) for fluid particle `i`, with 16 values of the input block
/// (`mesh_values`): position (m), velocity (m/s), density (kg/m³), pressure (Pa), viscosity (Pa s),
/// the stress XX, YY, ZZ, XY, XZ, YZ (Pa) and the consolidation pressure (Pa). 1, or -1 with the
/// system unchanged.
#[no_mangle]
pub extern "C" fn sph_run_set_particle(i: usize) -> i32 {
    let v = DATA.with_borrow_mut(std::mem::take);
    let Ok(v) = <&[f64; 16]>::try_from(v.as_slice()) else {
        return -1;
    };
    let particle = Particle {
        position: v3(&v[..3]),
        velocity: v3(&v[3..6]),
        density: v[6],
        pressure: v[7],
        viscosity: v[8],
        tau_diag: v3(&v[9..12]),
        tau_off: v3(&v[12..15]),
        consolidation_pressure: v[15],
    };
    RUN.with_borrow_mut(|slot| {
        let set = |(s, ..): &mut Run| s.set_particle(i, &particle);
        if slot.as_mut().is_some_and(set) {
            1
        } else {
            -1
        }
    })
}

/// `SPHMoveAABB2AABB` (`System::move_particles`, or `System::move_walls` with `walls`) with 13 values of the input block
/// (`mesh_values`): the source box (m), the destination box (grid indices) and the spacing (m).
/// Returns the number of moved particles, or -1 with the system unchanged.
#[no_mangle]
pub extern "C" fn sph_run_move_particles(walls: bool, quirks: bool) -> i32 {
    let v = DATA.with_borrow_mut(std::mem::take);
    let moved = (|| {
        let v = <&[f64; 13]>::try_from(v.as_slice()).ok()?;
        let cell = |x: f64| (f64::from(x as i32) == x).then_some(x as i32);
        let corner = |k: usize| Some([cell(v[k])?, cell(v[k + 1])?, cell(v[k + 2])?]);
        let dest = crate::geometry::IntAabb {
            min: corner(6)?,
            max: corner(9)?,
        };
        RUN.with_borrow_mut(|slot| {
            let (s, ..) = slot.as_mut()?;
            let (min, max) = (v3(&v[..3]), v3(&v[3..6]));
            if walls {
                s.move_walls(min, max, dest, v[12], quirks)
            } else {
                s.move_particles(min, max, dest, v[12], quirks)
            }
        })
    })();
    moved.map_or(-1, |n| n as i32)
}

/// `GetNumBCE`: the BCE markers of body `id`, or -1 for no such body.
#[no_mangle]
pub extern "C" fn sph_run_num_bce(id: usize) -> i32 {
    RUN.with_borrow(|slot| {
        let n = slot.as_ref().and_then(|(s, ..)| s.num_body_markers(id));
        n.map_or(-1, |n| n as i32)
    })
}

/// [sph_run_num_bce] for the coupled system and the multibody index `id`: -1 when that body is no
/// FSI solid (`IsFsiSolid`).
#[no_mangle]
pub extern "C" fn sph_fsi_num_bce(id: usize) -> i32 {
    FSI.with_borrow(|slot| {
        let n = slot.as_ref().and_then(|f| {
            let i = f.fsi.fsi_body(id)?;
            f.fsi.fluid().num_body_markers(i)
        });
        n.map_or(-1, |n| n as i32)
    })
}

/// `WriteReconstructedSurface` (`System::reconstructed_surface`) with the settings of
/// `SetSplashsurfParameters`. The byte buffer holds the executable, the folder and the name,
/// separated by NUL, and receives the name and the text of the particle file and the command.
/// Returns its length, or -1.
#[no_mangle]
pub extern "C" fn sph_run_surface(
    smoothing_length: f64,
    cube_size: f64,
    surface_threshold: f64,
    quiet: bool,
) -> i32 {
    let input = super::geometry::INPUT.with_borrow(Clone::clone);
    let text = (|| {
        let v: Vec<&str> = std::str::from_utf8(&input).ok()?.splitn(4, '\0').collect();
        let &[executable, dir, name] = v.as_slice() else {
            return None;
        };
        let settings = crate::sph::splashsurf::Splashsurf {
            smoothing_length,
            cube_size,
            surface_threshold,
            ..Default::default()
        };
        RUN.with_borrow(|slot| {
            let (s, ..) = slot.as_ref()?;
            let ((path, file), command) =
                s.reconstructed_surface(&settings, executable, dir, name, quiet)?;
            Some([path, file, command].join("\0"))
        })
    })();
    text.map_or(-1, super::mesh_io::text)
}

/// `CRMTerrain::Synchronize` of the moving patch with the monitored body at `body_x` (m), on the
/// system ([CrmTerrain::synchronize_system]). Returns 1 when the patch moved, 0 when it did not,
/// or -1 without a system built as a moving patch.
#[no_mangle]
pub extern "C" fn sph_run_synchronize(body_x: f64) -> i32 {
    RUN.with_borrow_mut(|slot| match slot.as_mut() {
        Some((s, _, Some(t))) => i32::from(t.synchronize_system(s, body_x)),
        _ => -1,
    })
}

/// `SetActiveDomain` of the system: the active box `(x, y, z)` (m) around every body without a box
/// of its own. Returns 1, or -1 without a system or for a negative or non-finite size (unchanged).
#[no_mangle]
pub extern "C" fn sph_run_active_domain(x: f64, y: f64, z: f64) -> i32 {
    RUN.with_borrow_mut(|slot| match slot.as_mut() {
        Some((s, _, _)) => {
            if s.set_active_domain(Vec3::new(x, y, z)) {
                1
            } else {
                -1
            }
        }
        None => -1,
    })
}

/// `SetActiveDomainBody` of the system: the active box of body `id` from `(x0, y0, z0)` to
/// `(x1, y1, z1)` in its frame (m). Returns 1, or -1 without a system, for an unknown body or for an
/// inverted or non-finite box (unchanged).
#[no_mangle]
pub extern "C" fn sph_run_active_domain_body(
    id: u32,
    x0: f64,
    y0: f64,
    z0: f64,
    x1: f64,
    y1: f64,
    z1: f64,
) -> i32 {
    RUN.with_borrow_mut(|slot| match slot.as_mut() {
        Some((s, _, _)) => {
            if s.set_active_domain_body(id as usize, Vec3::new(x0, y0, z0), Vec3::new(x1, y1, z1)) {
                1
            } else {
                -1
            }
        }
        None => -1,
    })
}

/// `SetFreeFlowDuration` of the system (s). Returns 1, or -1 without a system or for a negative or
/// non-finite duration (unchanged).
#[no_mangle]
pub extern "C" fn sph_run_free_flow_duration(duration: f64) -> i32 {
    RUN.with_borrow_mut(|slot| match slot.as_mut() {
        Some((s, _, _)) => {
            if s.set_free_flow_duration(duration) {
                1
            } else {
                -1
            }
        }
        None => -1,
    })
}

/// The ChTerrain queries of the moving patch at `(x, y, z)` (m): `GetHeight`, `GetPoint` (3),
/// `GetNormal` (3) and `GetCoefficientFriction` ([CrmTerrain::height] and the others), published
/// as 8 values. Returns 8, or -1 without a system built as a moving patch.
#[no_mangle]
pub extern "C" fn sph_run_terrain_query(x: f64, y: f64, z: f64) -> i32 {
    let out = RUN.with_borrow(|slot| match slot.as_ref() {
        Some((_, _, Some(t))) => {
            let loc = Vec3::new(x, y, z);
            let (p, n) = (t.point(loc), t.normal(loc));
            Some(vec![
                t.height(loc),
                p.x,
                p.y,
                p.z,
                n.x,
                n.y,
                n.z,
                f64::from(t.coefficient_friction(loc)),
            ])
        }
        _ => None,
    });
    match out {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

/// `ChFsiFluidSystemSPH::SetConsistentDerivativeDiscretization` of the system. Returns 1, or -1
/// without a system or after the first step (unchanged).
#[no_mangle]
pub extern "C" fn sph_run_consistent(gradient: bool, laplacian: bool) -> i32 {
    let set = RUN.with_borrow_mut(|slot| {
        let (s, ..) = slot.as_mut()?;
        s.set_consistent_discretization(gradient, laplacian)
            .then_some(1)
    });
    set.unwrap_or(-1)
}

/// `ChFsiFluidSystemSPH::SetBoundaryType` of the system: 0 Adami, 1 Holmes. Returns 1, or -1 without
/// a system, for another method or after the first step (unchanged).
#[no_mangle]
pub extern "C" fn sph_run_boundary_method(method: u32) -> i32 {
    use crate::sph::boundary::Method::{Adami, Holmes};
    RUN.with_borrow_mut(|slot| {
        let method = match method {
            0 => Adami,
            1 => Holmes,
            _ => return -1,
        };
        match slot.as_mut() {
            Some((s, _, _)) => {
                if s.set_boundary_method(method) {
                    1
                } else {
                    -1
                }
            }
            None => -1,
        }
    })
}

/// `use_variable_time_step` of the system (0 off, 1 on, 2 as it is), then publish the least Courant-viscous
/// and acceleration time steps of the last step and `GetCurrentStepSize` (s, -1 for the fixed
/// step), which logs a computed step (`System::next_step_size`). Returns 3, or -1 without a system or for another flag (unchanged).
#[no_mangle]
pub extern "C" fn sph_run_time_step(variable: u32) -> i32 {
    let out = RUN.with_borrow_mut(|slot| match (slot.as_mut(), variable) {
        (Some((s, _, _)), 0..=2) => {
            if variable < 2 {
                s.set_variable_time_step(variable == 1);
            }
            let (c, a) = s.time_step_limits();
            Some(vec![c, a, s.next_step_size().unwrap_or(-1.)])
        }
        _ => None,
    });
    match out {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

/// The step log of the system (`fsi` false) or of the fluid of the coupled system (true) as text in the
/// byte buffer: `PrintStats` (`which` 0) or `PrintTimeSteps` (1). Returns its length, the negative
/// length of the reason without logged time steps, or -1 without a system or for another `which`.
#[no_mangle]
pub extern "C" fn sph_run_log_text(fsi: bool, which: u32) -> i32 {
    let text = |s: &System| match which {
        0 => Some(Ok(s.step_log().stats_text())),
        1 => Some(s.step_log().time_steps_text()),
        _ => None,
    };
    let out = if fsi {
        FSI.with_borrow(|slot| slot.as_ref().and_then(|f| text(f.fsi.fluid())))
    } else {
        RUN.with_borrow(|slot| slot.as_ref().and_then(|run| text(&run.0)))
    };
    out.map_or(-1, super::sph_logging::reply)
}

fn state_values(out: &mut Vec<f64>, a: &Arrays, i: usize) {
    let (p, v, r) = (a.position[i], a.velocity[i], a.rho_pres_mu[i]);
    let (d, o, c) = (a.tau_diag[i], a.tau_off[i], a.pc_ev_sv[i]);
    out.extend([p.x, p.y, p.z, v.x, v.y, v.z, r[0], r[1], r[2], r[3]]);
    out.extend([d.x, d.y, d.z, o.x, o.y, o.z, c.x, c.y, c.z]);
}

/// Publish the system: time, marker mass, fluid, wall and body counts, the computational domain
/// (minimum and maximum corner, m), the load of each body
/// (force and torque, 6 values), then 19 values per marker in original order (position,
/// velocity, density, pressure, viscosity, code, diagonal and off-diagonal stress, MCC state).
/// Returns the number of values, or -1 without a system.
#[no_mangle]
pub extern "C" fn sph_run_state() -> i32 {
    let out = RUN.with_borrow(|slot| {
        let (s, _, _) = slot.as_ref()?;
        let a = s.state();
        let n = a.position.len();
        let mut out = Vec::new();
        out.try_reserve_exact(11 + 6 * s.num_bodies() + 19 * n)
            .ok()?;
        let (lo, hi) = (s.config().domain_min, s.config().domain_max);
        out.extend([
            s.time(),
            s.marker_mass(),
            s.num_fluid() as f64,
            s.num_wall() as f64,
            s.num_bodies() as f64,
            lo.x,
            lo.y,
            lo.z,
            hi.x,
            hi.y,
            hi.z,
        ]);
        for id in 0..s.num_bodies() {
            let (f, t) = s.body_load(id)?;
            out.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
        }
        for i in 0..n {
            state_values(&mut out, a, i);
        }
        Some(out)
    });
    match out {
        Some(v) => publish(v) as i32,
        None => -1,
    }
}

/// Publish part of the record of the last step taken with `record`, for force evaluation
/// `stage` (0 or 1), in original marker order: part 0 the state after the boundary kernel (19
/// values per marker as [sph_run_state]), 1 the rates (acceleration and density rate, shifting
/// velocity, stress rates: 13 values per marker), 2 the state after the RK2 half step (19 per
/// marker, stage ignored), 3 the body loads (6 per body), 4 the Jacobi solves of an implicit step
/// (iterations and last change of the velocity, then of the pressure; stage ignored). Returns the number of values, or -1
/// without a record or for a part or stage that the record lacks.
#[no_mangle]
pub extern "C" fn sph_run_record(part: u32, stage: usize) -> i32 {
    let out = RUN.with_borrow(|slot| {
        let r = slot.as_ref()?.1.as_ref()?;
        let mut out = Vec::new();
        match part {
            0 | 2 => {
                let a = if part == 0 {
                    r.boundary.get(stage)?
                } else {
                    r.half_step.as_ref()?
                };
                out.try_reserve_exact(19 * a.position.len()).ok()?;
                for i in 0..a.position.len() {
                    state_values(&mut out, a, i);
                }
            }
            1 => {
                let x = r.rates.get(stage)?;
                out.try_reserve_exact(13 * x.deriv_vel_rho.len()).ok()?;
                for i in 0..x.deriv_vel_rho.len() {
                    let (s, d, o) = (x.shift[i], x.d_tau_diag[i], x.d_tau_off[i]);
                    out.extend(x.deriv_vel_rho[i]);
                    out.extend([s.x, s.y, s.z, d.x, d.y, d.z, o.x, o.y, o.z]);
                }
            }
            3 => {
                for &(f, t) in r.loads.get(stage)? {
                    out.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
                }
            }
            4 => {
                let (v, p) = r.solves?;
                out.extend([
                    f64::from(v.iterations),
                    v.residual,
                    f64::from(p.iterations),
                    p.residual,
                    r.density_error?,
                ]);
            }
            _ => return None,
        }
        Some(out)
    });
    match out {
        Some(v) if !v.is_empty() => publish(v) as i32,
        _ => -1,
    }
}

/// `System::step_text` of the last step taken with `record`, for the characteristic length (m) and
/// the seconds of the three stages. Returns the length of the text, or -1.
#[no_mangle]
pub extern "C" fn sph_run_step_text(length: f64, first: f64, second: f64, third: f64) -> i32 {
    RUN.with_borrow(|slot| {
        let (s, record, _) = slot.as_ref()?;
        s.step_text(record.as_ref()?, length, [first, second, third])
    })
    .map_or(-1, super::mesh_io::text)
}

/// `System::active_counts` (`which` 0 and 1, one number each), or `System::strain_state` of the
/// implicit scheme (`which` 2): four numbers for each marker. Returns the number of values, or -1.
#[no_mangle]
pub extern "C" fn sph_run_markers(which: u32) -> i32 {
    let out = RUN.with_borrow(|slot| {
        let s = &slot.as_ref()?.0;
        match which {
            0 => Some(vec![s.active_counts().0 as f64]),
            1 => Some(vec![s.active_counts().1 as f64]),
            2 => Some(s.strain_state()?.into_flattened()),
            _ => None,
        }
    });
    match out {
        Some(v) if !v.is_empty() => publish(v) as i32,
        _ => -1,
    }
}

/// `SaveParticleData` of the running system at `OutputLevel` `level` and output frame `frame`: name and
/// text of each marker file in the byte buffer (`mesh_text`), NUL bytes between them; level 4 is
/// `WriteParticleFile`, one text without a name. Returns the length, or -1 without a system or for another
/// level.
#[no_mangle]
pub extern "C" fn sph_run_output(level: usize, frame: u32) -> i32 {
    RUN.with_borrow(|slot| {
        let s = &slot.as_ref()?.0;
        if level == 4 {
            return s.particle_file();
        }
        let level = *OutputLevel::ALL.get(level)?;
        super::sph_output::files_text(s.output_files(level, frame)?)
    })
    .map_or(-1, super::mesh_io::text)
}

/// `ChFsiFluidSystemSPH::FindParticlesInBox`: publish the indices of the markers of `MarkerGroup` `group`
/// inside the box of sizes `sx`, `sy` and `sz` (m) around (x, y, z), along the axes of the quaternion.
/// Returns their number, or -1 without a system or for rejected input.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn sph_run_find_in_box(
    group: usize,
    x: f64,
    y: f64,
    z: f64,
    q0: f64,
    q1: f64,
    q2: f64,
    q3: f64,
    sx: f64,
    sy: f64,
    sz: f64,
) -> i32 {
    RUN.with_borrow(|slot| {
        let s = &slot.as_ref()?.0;
        let frame = Frame::new(Vec3::new(x, y, z), Quat::new(q0, q1, q2, q3));
        let size = Vec3::new(sx, sy, sz);
        s.find_particles_in_box(*MarkerGroup::ALL.get(group)?, frame, size)
    })
    .map_or(-1, |v| {
        publish(v.iter().map(|&i| i as f64).collect()) as i32
    })
}

/// `ChFsiFluidSystemSPH::GetFreeSurfaceFlags`: publish the flags (0 or 1) of the markers of `MarkerGroup`
/// `group`. Returns their number, or -1 without a system or for an unknown group.
#[no_mangle]
pub extern "C" fn sph_run_free_surface(group: usize) -> i32 {
    RUN.with_borrow(|slot| {
        let flags = (slot.as_ref()?.0).free_surface_flags(*MarkerGroup::ALL.get(group)?);
        Some(publish(flags.into_iter().map(f64::from).collect()) as i32)
    })
    .unwrap_or(-1)
}

/// `GetPhysicsProblemString` and `GetSphIntegrationSchemeString`, separated by a line break, in the byte
/// buffer. Returns the length, or -1 without a system.
#[no_mangle]
pub extern "C" fn sph_run_labels() -> i32 {
    RUN.with_borrow(|slot| {
        let c = slot.as_ref()?.0.config();
        Some(format!(
            "{}\n{}",
            c.problem.name(),
            c.integrator.scheme().label()
        ))
    })
    .map_or(-1, super::mesh_io::text)
}

/// Publish the accelerations (m/s²), or with `force` the forces (N), of the markers of `MarkerGroup`
/// `group` in the last force evaluation: the first marker of the group, then 3 values each. Returns the
/// number of values, or -1 without a system or for an unknown group.
#[no_mangle]
pub extern "C" fn sph_run_group(group: usize, force: bool) -> i32 {
    RUN.with_borrow(|slot| {
        let s = &slot.as_ref()?.0;
        let group = *MarkerGroup::ALL.get(group)?;
        let v = if force {
            s.forces(group)
        } else {
            s.accelerations(group)
        };
        let mut out = vec![s.counts().range(group)?.start as f64];
        out.extend(v.iter().flat_map(|p| [p.x, p.y, p.z]));
        Some(out)
    })
    .map_or(-1, |v| publish(v) as i32)
}
