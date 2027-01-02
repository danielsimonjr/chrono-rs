//! Per-marker update kernels of `src/chrono_fsi/sph/physics/SphFluidDynamics.cu`:
//! the active domains (`inAABB`, `checkActivityD`, `UpdateActivityD`), the
//! fluid integration steps (`EulerStep_D`, `MidpointStep_D` with
//! `PositionEulerStep`, `PositionMidpointStep`, `VelocityEulerStep` and
//! `DensityEulerStep`), the inlet boundary (`ApplyInletBoundaryX_D`) and the
//! periodic boundaries (`ApplyPeriodicBoundaryX_D`, `..Y_D`, `..Z_D`).
//!
//! Every function updates one marker in place. Units are SI: m, s, kg, Pa.
//! `rho_pres_mu` holds density, pressure, viscosity and the marker code
//! (fluid -1, wall 0, solid 1 and above). The granular (CRM) branch of the
//! steps updates the stress with [super::crm::tau_euler_step]; these functions
//! cover the fluid (CFD) branch.
//!
//! The inlet kernel sets the velocity of every marker with x < x_in to the inlet
//! velocity and the pressure of every marker with x > -x_in to zero: the outlet
//! is the mirror image of the inlet position x_in, so the kernel needs a box that
//! is symmetric about x = 0 and a negative x_in. Upstream has no caller: the call
//! in ApplyBoundaryConditions (SphFluidDynamics.cu:1012) is commented out, and
//! `BCType::INLET_OUTLET` thus has no effect there.

use super::{is_bce, is_fluid, Eos};
use crate::math::Vec3;

/// One marker: position (m), velocity (m/s) and density, pressure, viscosity,
/// code.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Marker {
    pub position: Vec3,
    pub velocity: Vec3,
    pub rho_pres_mu: [f64; 4],
}

/// ActiveDomain of SphDataManager.cuh: the active and the extended active box
/// around a body or a mesh node. An inverted box changes no activity.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ActiveDomain {
    pub inverted: bool,
    pub active_min: Vec3,
    pub active_max: Vec3,
    pub extended_min: Vec3,
    pub extended_max: Vec3,
}

/// inAABB: the point lies in the closed box.
pub fn in_aabb(pos: Vec3, min: Vec3, max: Vec3) -> bool {
    (pos.x >= min.x && pos.x <= max.x)
        && (pos.y >= min.y && pos.y <= max.y)
        && (pos.z >= min.z && pos.z <= max.z)
}

/// checkActivityD: whether a point lies in any active box and in any extended
/// box. `domains` holds the boxes of the bodies, then of the 1-D nodes, then of
/// the 2-D nodes, as the kernel visits them.
pub fn check_activity(pos: Vec3, domains: &[ActiveDomain]) -> (bool, bool) {
    let (mut active, mut extended) = (false, false);
    for d in domains.iter().filter(|d| !d.inverted) {
        active |= in_aabb(pos, d.active_min, d.active_max);
        extended |= in_aabb(pos, d.extended_min, d.extended_max);
        if active && extended {
            break;
        }
    }
    (active, extended)
}

/// The fluid domain of UpdateActivityD: a box from `origin` with the size
/// `dims`, open along the periodic axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Domain {
    pub origin: Vec3,
    pub dims: Vec3,
    pub periodic: [bool; 3],
    /// No marker is inactive before this time (s).
    pub free_flow_duration: f64,
}

/// UpdateActivityD for one marker at `time`: the activity and the extended
/// activity (1 active, 0 asleep, -1 outside the fluid domain). With active
/// domains and after the free-flow duration, a marker outside every active box
/// sleeps and its velocity is cleared. A fluid marker outside the domain along
/// a non-periodic axis gets -1 for both and its velocity is cleared.
pub fn update_activity(
    m: &mut Marker,
    domain: &Domain,
    domains: Option<&[ActiveDomain]>,
    time: f64,
) -> (i32, i32) {
    let pos = m.position;
    let (mut active, mut extended) = (1, 1);
    if let Some(domains) = domains.filter(|_| time >= domain.free_flow_duration) {
        let (a, e) = check_activity(pos, domains);
        active = i32::from(a);
        extended = i32::from(e);
        if !a {
            m.velocity = Vec3::ZERO;
        }
    }
    if is_fluid(m.rho_pres_mu[3]) {
        let (o, d) = (domain.origin, domain.dims);
        let outside = |p: f64, o: f64, d: f64, periodic: bool| !periodic && (p < o || p > o + d);
        if outside(pos.x, o.x, d.x, domain.periodic[0])
            || outside(pos.y, o.y, d.y, domain.periodic[1])
            || outside(pos.z, o.z, d.z, domain.periodic[2])
        {
            active = -1;
            extended = -1;
            m.velocity = Vec3::ZERO;
        }
    }
    (active, extended)
}

/// Whether a fluid marker lies strictly more than `40 * h` outside the computational domain
/// along any non-periodic axis (`UpdateActivityD` in `SphFluidDynamics.cu`).
///
/// Markers outside by `40 * h` or less remain excluded without error, BCE markers are exempt,
/// and periodic axes are left to the neighbor search (`calcHashD`).
pub fn exceeds_domain_margin(m: &Marker, domain: &Domain, h: f64) -> bool {
    if !is_fluid(m.rho_pres_mu[3]) {
        return false;
    }
    let margin = 40.0 * h;
    let lo = domain.origin - Vec3::splat(margin);
    let hi = domain.origin + domain.dims + Vec3::splat(margin);
    let pos = m.position;
    (!domain.periodic[0] && (pos.x < lo.x || pos.x > hi.x))
        || (!domain.periodic[1] && (pos.y < lo.y || pos.y > hi.y))
        || (!domain.periodic[2] && (pos.z < lo.z || pos.z > hi.z))
}

/// The equation of state of the fluid steps (`Eos` with the reference
/// density, sound speed and base pressure).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub eos: Eos,
    pub rho0: f64,
    pub sound_speed: f64,
    pub base_pressure: f64,
}

/// The integration scheme of the fluid steps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// EulerStep_D: x += dt (v + v_xsph), v += dt a.
    Euler,
    /// MidpointStep_D with rates from the midpoint: x += dt (v + v_xsph) + dt^2 a / 2, v += dt a.
    Midpoint,
}

/// EulerStep_D or MidpointStep_D for one marker: position, velocity and the
/// density with its pressure from the equation of state. Boundary markers and
/// markers with an activity of zero or below stay unchanged. Returns whether
/// the marker changed, or `None` (with the marker unchanged) for a non-finite
/// result.
pub fn step(
    m: &mut Marker,
    kind: Step,
    eos: &State,
    dt: f64,
    xsph: Vec3,
    deriv_vel_rho: [f64; 4],
    activity: i32,
) -> Option<bool> {
    if is_bce(m.rho_pres_mu[3]) || activity <= 0 {
        return Some(false);
    }
    let acc = Vec3::new(deriv_vel_rho[0], deriv_vel_rho[1], deriv_vel_rho[2]);
    let mut next = *m;
    let vel = m.velocity + xsph;
    next.position += match kind {
        Step::Euler => dt * vel,
        Step::Midpoint => dt * vel + 0.5 * dt * dt * acc,
    };
    next.velocity += dt * acc;
    next.rho_pres_mu[0] += dt * deriv_vel_rho[3];
    next.rho_pres_mu[1] = eos.eos.pressure(
        next.rho_pres_mu[0],
        eos.rho0,
        eos.sound_speed,
        eos.base_pressure,
    );
    let finite = next.position.is_finite()
        && next.velocity.is_finite()
        && next.rho_pres_mu.iter().all(|x| x.is_finite());
    if !finite {
        return None;
    }
    *m = next;
    Some(true)
}

/// The box of the inlet and periodic kernels (`cMin`, `cMax`) with the
/// pressure jump across each pair of faces, the inlet velocity along x and the
/// inlet position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub min: Vec3,
    pub max: Vec3,
    pub delta_pressure: Vec3,
    pub inlet_velocity: f64,
    pub inlet_x: f64,
}

/// ApplyInletBoundaryX_D for one marker. Boundary markers stay unchanged. See
/// the module documentation for the outlet position.
pub fn apply_inlet_x(m: &mut Marker, b: &Bounds) {
    if is_bce(m.rho_pres_mu[3]) {
        return;
    }
    let inlet = Vec3::new(b.inlet_velocity, 0., 0.);
    let length = b.max.x - b.min.x;
    if m.position.x > b.max.x {
        m.position.x -= length;
        m.rho_pres_mu[1] += b.delta_pressure.x;
    }
    if m.position.x < b.min.x {
        m.position.x += length;
        m.velocity = inlet;
        m.rho_pres_mu[1] -= b.delta_pressure.x;
    }
    if m.position.x > -b.inlet_x {
        m.rho_pres_mu[1] = 0.;
    }
    if m.position.x < b.inlet_x {
        m.velocity = inlet;
    }
}

/// ApplyPeriodicBoundaryX_D, ..Y_D or ..Z_D (`axis` 0, 1 or 2) for one marker:
/// a fluid marker beyond the box moves by one box length and its pressure
/// jumps by the pressure difference of the axis. Boundary markers and an
/// invalid axis leave the marker unchanged.
pub fn apply_periodic(m: &mut Marker, b: &Bounds, axis: usize) {
    if is_bce(m.rho_pres_mu[3]) || axis > 2 {
        return;
    }
    let get = |v: Vec3| [v.x, v.y, v.z][axis];
    let (lo, hi, dp) = (get(b.min), get(b.max), get(b.delta_pressure));
    let mut p = [m.position.x, m.position.y, m.position.z];
    if p[axis] > hi {
        p[axis] -= hi - lo;
        m.rho_pres_mu[1] += dp;
    } else if p[axis] < lo {
        p[axis] += hi - lo;
        m.rho_pres_mu[1] -= dp;
    }
    m.position = Vec3::new(p[0], p[1], p[2]);
}
