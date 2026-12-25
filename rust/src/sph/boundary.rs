//! Boundary (BCE) marker methods of `src/chrono_fsi/sph/physics/SphForceWCSPH.cu`:
//! Adami extrapolation (`CfdAdamiBC_D`, `CrmAdamiBC_D`), the Holmes velocity
//! extrapolation (`CfdHolmesBC_D`, `CrmHolmesBC_D`) and the kernel support
//! sums behind it (`calcKernelSupport_D`).
//!
//! Every function takes plain slices and a neighbor list in the layout of the
//! upstream kernels: `start` holds n + 1 offsets into `list`, and the first
//! entry of each list is the marker itself. Units are SI. A boundary marker
//! has the marker code 0 (wall) or 1 and above (solid) in `rho_pres_mu[i][3]`;
//! fluid markers have a negative code and stay untouched.
//!
//! The Holmes kernels assign the extrapolated velocity once per fluid
//! neighbor, so the last fluid neighbor in the list alone sets the result. The
//! port keeps that behavior.

use super::{grid::periodic_distance, is_bce, is_fluid, length, Eos, Kernel, EPSILON};
use crate::math::Vec3;

/// IsBceSolidMarker of SphMarkerType.cuh: a moving solid, as opposed to a wall.
fn is_solid(code: f64) -> bool {
    code > 0.5
}

/// Weighted fluid sums of one boundary marker, as accumulated by CfdAdamiBC_D. The fluid solver
/// uses the same sums for its wall ghosts.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct AdamiSums {
    pub(crate) weight: f64,
    pub(crate) pressure: f64,
    pub(crate) velocity: Vec3,
    pub(crate) density_offset: Vec3,
}

impl AdamiSums {
    /// Add one fluid neighbor: kernel value `w`, its pressure, density and velocity, and the
    /// displacement `r` from the boundary marker to the neighbor.
    pub(crate) fn add(&mut self, w: f64, pressure: f64, density: f64, velocity: Vec3, r: Vec3) {
        self.weight += w;
        self.pressure += pressure * w;
        self.velocity += velocity * w;
        self.density_offset += r * density * w;
    }

    /// Velocity of the boundary marker: the prescribed value minus the weighted fluid mean (no slip).
    pub(crate) fn mirrored_velocity(self, prescribed: Vec3) -> Vec3 {
        prescribed - self.velocity / self.weight
    }

    /// The hydrostatic term of the extrapolation: `accel` is gravity minus the marker acceleration.
    pub(crate) fn hydrostatic(self, accel: Vec3) -> f64 {
        accel.dot(self.density_offset)
    }

    /// Pressure of the boundary marker.
    pub(crate) fn extrapolated_pressure(self, accel: Vec3) -> f64 {
        (self.pressure + self.hydrostatic(accel)) / self.weight
    }
}

/// Boundary method in the order of `BoundaryMethod`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    Adami,
    Holmes,
}

/// Physics problem in the order of `PhysicsProblem`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Problem {
    /// Fluid: extrapolate pressure and density.
    Cfd,
    /// Granular: extrapolate the stress.
    Crm,
}

impl Problem {
    /// `ChFsiFluidSystemSPH::GetPhysicsProblemString`.
    pub fn name(self) -> &'static str {
        match self {
            Self::Cfd => "CFD",
            Self::Crm => "CRM",
        }
    }
}

/// Parameters read by the boundary kernels.
#[derive(Clone, Copy, Debug)]
pub struct Params {
    pub kernel: Kernel,
    /// Kernel length h (m).
    pub h: f64,
    /// Support radius over h.
    pub h_multiplier: f64,
    /// `epsMinMarkersDis`: minimum marker distance over h.
    pub eps_min_dis: f64,
    pub gravity: Vec3,
    pub eos: Eos,
    pub rho0: f64,
    pub sound_speed: f64,
    pub base_pressure: f64,
    /// Box length of each periodic axis, zero for the others.
    pub periods: Vec3,
}

impl Params {
    /// Number of values in the layout of [Params::from_values].
    pub const VALUES: usize = 14;

    /// Decode: kernel (0..3), h, h multiplier, eps, gravity (3), equation of
    /// state (0 Tait, 1 isothermal), rho0, sound speed, base pressure, periods
    /// (3). Returns `None` for a wrong length, a non-finite value, an unknown
    /// code or a non-positive h, multiplier, rho0 or sound speed.
    pub fn from_values(v: &[f64]) -> Option<Self> {
        let v: &[f64; Self::VALUES] = v.try_into().ok()?;
        let code =
            |x: f64, n: usize| (x.fract() == 0.0 && x >= 0.0 && x < n as f64).then_some(x as usize);
        let params = Self {
            kernel: [
                Kernel::Quadratic,
                Kernel::CubicSpline,
                Kernel::QuinticSpline,
                Kernel::Wendland,
            ][code(v[0], 4)?],
            h: v[1],
            h_multiplier: v[2],
            eps_min_dis: v[3],
            gravity: Vec3::new(v[4], v[5], v[6]),
            eos: [Eos::Tait, Eos::Isothermal][code(v[7], 2)?],
            rho0: v[8],
            sound_speed: v[9],
            base_pressure: v[10],
            periods: Vec3::new(v[11], v[12], v[13]),
        };
        let positive = [
            params.h,
            params.h_multiplier,
            params.rho0,
            params.sound_speed,
        ];
        (v.iter().all(|x| x.is_finite()) && positive.iter().all(|&x| x > 0.0)).then_some(params)
    }
}

/// The state of all markers, one entry per marker.
#[derive(Clone, Copy, Debug)]
pub struct Markers<'a> {
    pub position: &'a [Vec3],
    pub velocity: &'a [Vec3],
    /// Density, pressure, viscosity, marker code.
    pub rho_pres_mu: &'a [[f64; 4]],
    pub tau_diag: &'a [Vec3],
    pub tau_off: &'a [Vec3],
    /// Acceleration of each boundary marker (m/s^2), zero for fluid markers.
    pub acceleration: &'a [Vec3],
}

/// State of one marker after a boundary kernel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Output {
    pub velocity: Vec3,
    pub density: f64,
    pub pressure: f64,
    pub tau_diag: Vec3,
    pub tau_off: Vec3,
}

/// Failure of a boundary function.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A slice length, a neighbor index or a parameter is invalid.
    InvalidInput,
}

fn check<'a>(
    m: &Markers,
    start: &[u32],
    list: &'a [u32],
    index: usize,
) -> Result<&'a [u32], Error> {
    let n = m.position.len();
    let sizes = [
        m.velocity.len(),
        m.rho_pres_mu.len(),
        m.tau_diag.len(),
        m.tau_off.len(),
        m.acceleration.len(),
    ];
    if sizes.iter().any(|&s| s != n) || start.len() != n + 1 || index >= n {
        return Err(Error::InvalidInput);
    }
    let (first, last) = (start[index] as usize, start[index + 1] as usize);
    let range = list.get(first..last).ok_or(Error::InvalidInput)?;
    if first > last || range.iter().any(|&j| j as usize >= n) {
        return Err(Error::InvalidInput);
    }
    Ok(range)
}

/// calcKernelSupport_D for the marker `index`: the sum of the kernel over the
/// neighbor list and the self term (all markers, and markers of the same code
/// within 0.001). The sums start with W(0), and the list begins with the marker,
/// so the marker counts twice.
pub fn kernel_support(
    p: &Params,
    m: &Markers,
    start: &[u32],
    list: &[u32],
    index: usize,
) -> Result<[f64; 2], Error> {
    let range = check(m, start, list, index)?;
    let w0 = p.kernel.value(0., p.h);
    let (mut all, mut same) = (w0, w0);
    let kind = m.rho_pres_mu[index][3];
    let min_distance = p.eps_min_dis * p.h;
    for &j in range {
        let j = j as usize;
        let (rij, _) = periodic_distance(m.position[index], m.position[j], p.periods, min_distance);
        let w = p.kernel.value(length(rij), p.h);
        all += w;
        if (kind - m.rho_pres_mu[j][3]).abs() < 0.001 {
            same += w;
        }
    }
    Ok([all, same])
}

/// `modifyPressure`: the pressure (Pa) of marker B seen by marker A in a periodic box with the
/// pressure drop `delta_pressure` along each axis. `separation` is the plain difference of the
/// positions, A minus B: more than half a box length means that B acts through its image on the
/// other side, where the pressure is lower (or higher) by the drop. The only call of the C++ is
/// commented out (SphForceWCSPH.cu:1531) and no setter gives a drop, so the step does not use it.
pub fn modify_pressure(
    pressure: f64,
    separation: Vec3,
    box_dims: Vec3,
    delta_pressure: Vec3,
) -> f64 {
    let axes = [
        (separation.x, box_dims.x, delta_pressure.x),
        (separation.y, box_dims.y, delta_pressure.y),
        (separation.z, box_dims.z, delta_pressure.z),
    ];
    axes.iter().fold(pressure, |p, &(d, l, drop)| {
        if d > 0.5 * l {
            p - drop
        } else if d < -0.5 * l {
            p + drop
        } else {
            p
        }
    })
}

/// One boundary kernel for the marker `index`. Returns `None` for a fluid
/// marker. `support` holds the result of [kernel_support] for every marker and
/// is read by the Holmes method only. The result carries the new state: the
/// fields that the upstream kernel does not write keep their input values.
#[allow(clippy::too_many_arguments)]
pub fn apply_marker(
    p: &Params,
    method: Method,
    problem: Problem,
    m: &Markers,
    support: &[[f64; 2]],
    start: &[u32],
    list: &[u32],
    index: usize,
) -> Result<Option<Output>, Error> {
    let range = check(m, start, list, index)?;
    if method == Method::Holmes && support.len() != m.position.len() {
        return Err(Error::InvalidInput);
    }
    let code = m.rho_pres_mu[index][3];
    if is_fluid(code) {
        return Ok(None);
    }
    let pos_a = m.position[index];
    let supp = p.h_multiplier * p.h;
    let min_distance = p.eps_min_dis * p.h;
    let mut sums = AdamiSums::default();
    let (mut sum_tau_d, mut sum_tau_o) = (Vec3::ZERO, Vec3::ZERO);
    // The Holmes method: perpendicular distance of a marker from its kernel support.
    let depth = |s: [f64; 2]| {
        let d = supp * (2. * (s[0] / s[1]) - 1.);
        if d < 0. {
            0.01 * supp
        } else {
            d
        }
    };
    let d_bce = if method == Method::Holmes {
        depth(support[index])
    } else {
        0.
    };
    let prescribed = if is_solid(code) {
        m.velocity[index]
    } else {
        Vec3::ZERO
    };
    let mut vel_new = Vec3::ZERO;
    for &j in range.iter().skip(1) {
        let j = j as usize;
        let b = m.rho_pres_mu[j];
        if is_bce(b[3]) {
            continue;
        }
        let (rij, _) = periodic_distance(pos_a, m.position[j], p.periods, min_distance);
        let w = p.kernel.value(length(rij), p.h);
        sums.add(w, b[1], b[0], m.velocity[j], rij);
        sum_tau_d += m.tau_diag[j] * w;
        sum_tau_o += m.tau_off[j] * w;
        if method == Method::Holmes {
            let ratio = d_bce / depth(support[j]);
            let ratio = if ratio > 0.5 { 0.5 } else { ratio };
            vel_new = (prescribed - m.velocity[j]) * ratio + prescribed;
        }
    }
    let old = Output {
        velocity: m.velocity[index],
        density: m.rho_pres_mu[index][0],
        pressure: m.rho_pres_mu[index][1],
        tau_diag: m.tau_diag[index],
        tau_off: m.tau_off[index],
    };
    let trusted = sums.weight > EPSILON;
    let velocity = match (method, trusted) {
        (Method::Adami, true) => sums.mirrored_velocity(prescribed * 2.),
        (Method::Adami, false) => Vec3::ZERO,
        (Method::Holmes, true) => vel_new,
        // The fluid problem clears the velocity, the granular one keeps the last extrapolation.
        (Method::Holmes, false) if problem == Problem::Cfd => Vec3::ZERO,
        (Method::Holmes, false) => vel_new,
    };
    let accel = p.gravity - m.acceleration[index];
    let out = match (problem, trusted) {
        (Problem::Cfd, true) => {
            let pressure = sums.extrapolated_pressure(accel);
            let density = p
                .eos
                .density(pressure, p.rho0, p.sound_speed, p.base_pressure);
            Output {
                velocity,
                density,
                pressure,
                ..old
            }
        }
        (Problem::Cfd, false) => Output {
            velocity,
            pressure: 0.,
            ..old
        },
        (Problem::Crm, true) => {
            let g = sums.hydrostatic(accel);
            Output {
                velocity,
                tau_diag: (sum_tau_d - Vec3::new(g, g, g)) / sums.weight,
                tau_off: sum_tau_o / sums.weight,
                ..old
            }
        }
        (Problem::Crm, false) => Output {
            velocity,
            tau_diag: Vec3::ZERO,
            tau_off: Vec3::ZERO,
            ..old
        },
    };
    Ok(Some(out))
}

/// Run the boundary kernel on every marker, with the kernel support first for
/// the Holmes method. The result holds the new state of every marker.
pub fn apply(
    p: &Params,
    method: Method,
    problem: Problem,
    m: &Markers,
    start: &[u32],
    list: &[u32],
) -> Result<Vec<Output>, Error> {
    let n = m.position.len();
    let support = if method == Method::Holmes {
        (0..n)
            .map(|i| kernel_support(p, m, start, list, i))
            .collect::<Result<Vec<_>, _>>()?
    } else {
        Vec::new()
    };
    (0..n)
        .map(|i| {
            let old = Output {
                velocity: m.velocity.get(i).copied().unwrap_or_default(),
                density: m.rho_pres_mu.get(i).map_or(0., |r| r[0]),
                pressure: m.rho_pres_mu.get(i).map_or(0., |r| r[1]),
                tau_diag: m.tau_diag.get(i).copied().unwrap_or_default(),
                tau_off: m.tau_off.get(i).copied().unwrap_or_default(),
            };
            Ok(apply_marker(p, method, problem, m, &support, start, list, i)?.unwrap_or(old))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> Params {
        let mut v = [1.0; Params::VALUES];
        v[0] = 1.;
        v[1] = 0.1;
        v[2] = 2.;
        v[3] = 0.01;
        v[4] = 0.;
        v[5] = 0.;
        v[6] = 0.;
        v[7] = 1.;
        v[8] = 1000.;
        v[9] = 10.;
        v[10] = 0.;
        v[11] = 0.;
        v[12] = 0.;
        v[13] = 0.;
        Params::from_values(&v).unwrap()
    }

    // One wall marker (code 0) with one fluid neighbor at rest.
    fn scene() -> ([Vec3; 2], [Vec3; 2], [[f64; 4]; 2], [Vec3; 2]) {
        (
            [Vec3::ZERO, Vec3::new(0., 0., 0.05)],
            [Vec3::new(1., 0., 0.), Vec3::new(0., 2., 0.)],
            [[1000., 500., 0., 0.], [1000., 500., 0., -1.]],
            [Vec3::ZERO; 2],
        )
    }

    #[test]
    fn adami_wall_mirrors_the_fluid_velocity_and_copies_the_pressure() {
        let p = params();
        let (position, velocity, rho_pres_mu, zero) = scene();
        let m = Markers {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
            tau_diag: &zero,
            tau_off: &zero,
            acceleration: &zero,
        };
        let out = apply(
            &p,
            Method::Adami,
            Problem::Cfd,
            &m,
            &[0, 2, 4],
            &[0, 1, 1, 0],
        )
        .unwrap();
        // The single fluid neighbor gives the weighted mean: the wall takes -v of the fluid.
        assert!((out[0].velocity.y + 2.).abs() < 1e-12 && out[0].velocity.x == 0.);
        assert!((out[0].pressure - 500.).abs() < 1e-9);
        assert_eq!(
            out[1],
            Output {
                velocity: velocity[1],
                density: 1000.,
                pressure: 500.,
                tau_diag: Vec3::ZERO,
                tau_off: Vec3::ZERO,
            }
        );
    }

    #[test]
    fn rejects_inconsistent_arrays_and_parameters() {
        let p = params();
        let (position, velocity, rho_pres_mu, zero) = scene();
        let m = Markers {
            position: &position,
            velocity: &velocity[..1],
            rho_pres_mu: &rho_pres_mu,
            tau_diag: &zero,
            tau_off: &zero,
            acceleration: &zero,
        };
        assert_eq!(
            apply(&p, Method::Adami, Problem::Crm, &m, &[0, 1, 2], &[0, 1]),
            Err(Error::InvalidInput)
        );
        assert!(Params::from_values(&[1.0; 13]).is_none());
        let mut v = [1.0; Params::VALUES];
        v[0] = 9.;
        assert!(Params::from_values(&v).is_none());
        v[0] = 1.;
        v[1] = 0.;
        assert!(Params::from_values(&v).is_none());
    }
}
