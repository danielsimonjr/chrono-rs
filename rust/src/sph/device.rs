//! Host half of the SPH kernels on a GPU, without any graphics API.
//!
//! `rust/gpu/shaders/sph.wgsl` is the device half. This module checks the f32
//! range, packs a marker state and its neighbor lists into the buffers of the
//! shader and checks the readback. The native driver in `rust/gpu/src/sph.rs`
//! and the browser driver in `rust/web/sph-gpu.mjs` only allocate buffers and
//! record commands.
//!
//! A driver
//!
//! 1. writes [Setup::parameters] to a uniform buffer of [PARAMETERS] floats and
//!    the four arrays of a [Setup] to storage buffers (bindings 1 to 4),
//! 2. dispatches `cfdRates` over `ceil(count / 64)` workgroups, writing
//!    `2 count` vec4 values to the rates buffer (binding 5),
//! 3. for shifting, dispatches `shifting`, which reads the position divergence
//!    from the rates and writes `count` vec4 values (binding 6),
//! 4. passes the readback to [rates] and [shifts].
//!
//! The shader evaluates CfdCalcRHS_D without the consistent operators, so a
//! parameter set with either consistency flag is rejected.
use super::{
    boundary,
    cfd::{self, Rates},
    crm::Viscosity,
    shifting::{self, Method},
    Eos, Kernel,
};
use crate::{dem::device::DeviceError, math::Vec3};

/// Floats in the uniform parameter block.
pub const PARAMETERS: usize = 32;

/// Markers per workgroup of every entry point.
pub const WORKGROUP: usize = 64;

/// The inputs of the shader in f32, ready to upload.
#[derive(Clone, Debug, PartialEq)]
pub struct Setup {
    pub count: usize,
    pub parameters: [f32; PARAMETERS],
    /// Four floats per marker: position and zero.
    pub position: Vec<f32>,
    /// Four floats per marker: velocity and zero.
    pub velocity: Vec<f32>,
    /// Four floats per marker: density, pressure, viscosity, marker code.
    pub rho_pres_mu: Vec<f32>,
    /// The `count + 1` offsets, then the neighbor lists, as exact f32 integers.
    pub neighbors: Vec<f32>,
}

impl Setup {
    /// Workgroups of one dispatch.
    pub fn groups(&self) -> usize {
        self.count.div_ceil(WORKGROUP)
    }
}

fn narrow(x: f64, what: &'static str) -> Result<f32, DeviceError> {
    let y = x as f32;
    // A positive value must stay normal: a device may flush subnormals to zero.
    if !y.is_finite() || (x != 0. && y.abs() < f32::MIN_POSITIVE) {
        return Err(DeviceError::Range(what));
    }
    Ok(y)
}

fn kernel_code(kernel: Kernel) -> f64 {
    match kernel {
        Kernel::Quadratic => 0.,
        Kernel::CubicSpline => 1.,
        Kernel::QuinticSpline => 2.,
        Kernel::Wendland => 3.,
    }
}

fn method_code(method: Method) -> f64 {
    match method {
        Method::Ppst => 1.,
        Method::Xsph => 2.,
        Method::PpstXsph => 3.,
        Method::Diffusion => 4.,
        Method::DiffusionXsph => 5.,
    }
}

/// Pack a marker state for `cfdRates` and, with `shift`, for `shifting`. The
/// shifting parameters must use the kernel, h, support multiple, marker mass,
/// minimum distance and periods of `p`. `start` holds the `n + 1` offsets of
/// the neighbor lists in `list`, and each list starts with the marker itself.
/// Every value must have a finite f32 approximation and every nonzero value a
/// normal one. The diffusion methods need AFSM > AFST.
pub fn pack(
    p: &cfd::Params,
    shift: Option<&shifting::Params>,
    s: &cfd::State,
    start: &[u32],
    list: &[u32],
) -> Result<Setup, DeviceError> {
    let n = s.position.len();
    if n == 0 || s.velocity.len() != n || s.rho_pres_mu.len() != n {
        return Err(DeviceError::Size("SPH marker arrays"));
    }
    check_lists(n, start, list)?;
    if !p.valid() || p.consistent_gradient || p.consistent_laplacian {
        return Err(DeviceError::Range("SPH fluid parameters"));
    }
    let mut q = [0.; PARAMETERS];
    q[..12].copy_from_slice(&[
        p.h,
        p.h_multiplier,
        p.marker_mass,
        p.volume0,
        p.rho0,
        p.mu0,
        p.sound_speed,
        p.density_delta,
        p.eps_min_dis,
        p.artificial_viscosity,
        p.free_surface_threshold,
        n as f64,
    ]);
    q[12] = kernel_code(p.kernel);
    q[13] = f64::from(u8::from(p.viscosity == Viscosity::ArtificialUnilateral));
    q[14] = f64::from(u8::from(p.use_delta_sph));
    let body = p.gravity + p.body_force;
    q[16..19].copy_from_slice(&[body.x, body.y, body.z]);
    q[20..23].copy_from_slice(&[p.periods.x, p.periods.y, p.periods.z]);
    if let Some(sp) = shift {
        let same = sp.kernel == p.kernel
            && sp.h == p.h
            && sp.h_multiplier == p.h_multiplier
            && sp.marker_mass == p.marker_mass
            && sp.eps_min_dis == p.eps_min_dis
            && sp.periods == p.periods;
        let taper =
            !matches!(sp.method, Method::Diffusion | Method::DiffusionXsph) || sp.afsm > sp.afst;
        if !same || !taper || !sp.valid() {
            return Err(DeviceError::Range("SPH shifting parameters"));
        }
        q[15] = method_code(sp.method);
        q[19] = f64::from(u8::from(sp.compiled_quirks));
        q[23] = sp.d0;
        q[24..30].copy_from_slice(&[
            sp.xsph_eps,
            sp.ppst_push,
            sp.ppst_pull,
            sp.diffusion_a,
            sp.afsm,
            sp.afst,
        ]);
        q[30] = sp.dt;
    }
    let mut parameters = [0_f32; PARAMETERS];
    for (out, x) in parameters.iter_mut().zip(q) {
        *out = narrow(x, "SPH parameters")?;
    }
    Ok(Setup {
        count: n,
        parameters,
        position: vectors(s.position, "SPH marker positions")?,
        velocity: vectors(s.velocity, "SPH marker velocities")?,
        rho_pres_mu: rho_pres_mu(s.rho_pres_mu)?,
        neighbors: start.iter().chain(list).map(|&k| k as f32).collect(),
    })
}

/// The neighbor lists of `n` markers: `n + 1` nondecreasing offsets, indices
/// below `n` and each list headed by its marker. Indices and offsets travel as
/// f32, which is exact up to 2^24.
fn check_lists(n: usize, start: &[u32], list: &[u32]) -> Result<(), DeviceError> {
    if start.len() != n + 1
        || n + 1 + list.len() > 1 << 24
        || start.windows(2).any(|w| w[0] > w[1])
        || start[n] as usize != list.len()
        || list.iter().any(|&j| j as usize >= n)
        || (0..n).any(|i| list.get(start[i] as usize) != Some(&(i as u32)))
    {
        return Err(DeviceError::Size("SPH neighbor lists"));
    }
    Ok(())
}

fn vectors(v: &[Vec3], what: &'static str) -> Result<Vec<f32>, DeviceError> {
    let mut out = Vec::with_capacity(4 * v.len());
    for x in v {
        out.extend([
            narrow(x.x, what)?,
            narrow(x.y, what)?,
            narrow(x.z, what)?,
            0.,
        ]);
    }
    Ok(out)
}

fn rho_pres_mu(r: &[[f64; 4]]) -> Result<Vec<f32>, DeviceError> {
    let mut out = Vec::with_capacity(4 * r.len());
    for r in r {
        if r[0] <= 0. {
            return Err(DeviceError::Range("SPH marker densities"));
        }
        for x in r {
            out.push(narrow(*x, "SPH marker densities")?);
        }
    }
    Ok(out)
}

/// The inputs of the boundary kernels `kernelSupport` and `boundary`: a
/// [Setup] (bindings 0 to 4) and three vec4 values per marker for binding 7
/// (stress diagonal, stress off-diagonal, boundary acceleration).
#[derive(Clone, Debug, PartialEq)]
pub struct BoundarySetup {
    pub setup: Setup,
    pub extra: Vec<f32>,
}

/// Pack a marker state for the boundary kernels of [boundary], with the
/// method and problem in the parameters. A driver dispatches
/// `kernelSupport` (writing `count` vec4 values to binding 8) for the Holmes
/// method, then `boundary`, which writes `4 count` vec4 values to binding 9
/// for [boundary_state]. The checks are those of [pack].
pub fn pack_boundary(
    p: &boundary::Params,
    method: boundary::Method,
    problem: boundary::Problem,
    m: &boundary::Markers,
    start: &[u32],
    list: &[u32],
) -> Result<BoundarySetup, DeviceError> {
    let n = m.position.len();
    let sizes = [
        m.velocity.len(),
        m.rho_pres_mu.len(),
        m.tau_diag.len(),
        m.tau_off.len(),
        m.acceleration.len(),
    ];
    if n == 0 || sizes.iter().any(|&k| k != n) {
        return Err(DeviceError::Size("SPH marker arrays"));
    }
    check_lists(n, start, list)?;
    let mut q = [0.; PARAMETERS];
    q[0] = p.h;
    q[1] = p.h_multiplier;
    q[4] = p.rho0;
    q[6] = p.sound_speed;
    q[8] = p.eps_min_dis;
    q[11] = n as f64;
    q[12] = kernel_code(p.kernel);
    q[16..19].copy_from_slice(&[p.gravity.x, p.gravity.y, p.gravity.z]);
    q[20..23].copy_from_slice(&[p.periods.x, p.periods.y, p.periods.z]);
    q[24] = f64::from(u8::from(p.eos == Eos::Isothermal));
    q[25] = p.base_pressure;
    q[26] = f64::from(u8::from(method == boundary::Method::Holmes));
    q[27] = f64::from(u8::from(problem == boundary::Problem::Crm));
    let mut parameters = [0_f32; PARAMETERS];
    for (out, x) in parameters.iter_mut().zip(q) {
        *out = narrow(x, "SPH boundary parameters")?;
    }
    let mut extra = Vec::with_capacity(12 * n);
    for i in 0..n {
        for v in [m.tau_diag[i], m.tau_off[i], m.acceleration[i]] {
            extra.extend(vectors(&[v], "SPH boundary stress or acceleration")?);
        }
    }
    Ok(BoundarySetup {
        setup: Setup {
            count: n,
            parameters,
            position: vectors(m.position, "SPH marker positions")?,
            velocity: vectors(m.velocity, "SPH marker velocities")?,
            rho_pres_mu: rho_pres_mu(m.rho_pres_mu)?,
            neighbors: start.iter().chain(list).map(|&k| k as f32).collect(),
        },
        extra,
    })
}

/// The new state of every marker from the first `16 count` floats of the
/// output of `boundary`. A non-finite value fails.
pub fn boundary_state(
    readback: &[f32],
    count: usize,
) -> Result<Vec<boundary::Output>, DeviceError> {
    let v = |x: &[f32]| Vec3::new(f64::from(x[0]), f64::from(x[1]), f64::from(x[2]));
    Ok(values(readback, 16, count, "SPH boundary readback")?
        .as_chunks::<16>()
        .0
        .iter()
        .map(|r| boundary::Output {
            velocity: v(&r[0..3]),
            density: f64::from(r[4]),
            pressure: f64::from(r[5]),
            tau_diag: v(&r[8..11]),
            tau_off: v(&r[12..15]),
        })
        .collect())
}

/// The kernel support sums (all, same code) of every marker from the first
/// `4 count` floats of the output of `kernelSupport`.
pub fn kernel_support(readback: &[f32], count: usize) -> Result<Vec<[f64; 2]>, DeviceError> {
    Ok(values(readback, 4, count, "SPH support readback")?
        .as_chunks::<4>()
        .0
        .iter()
        .map(|r| [f64::from(r[0]), f64::from(r[1])])
        .collect())
}

// The first `width * count` floats of a readback.
fn values<'a>(
    readback: &'a [f32],
    width: usize,
    count: usize,
    what: &'static str,
) -> Result<&'a [f32], DeviceError> {
    let values = width
        .checked_mul(count)
        .and_then(|n| readback.get(..n))
        .ok_or(DeviceError::Size(what))?;
    if values.iter().all(|x| x.is_finite()) {
        Ok(values)
    } else {
        Err(DeviceError::NonFinite)
    }
}

/// The rates of `cfdRates` from the first `8 count` floats of the rates
/// buffer. A non-finite value fails; the marker of an acceleration step of -1
/// gets an infinite step, as the f64 code gives.
pub fn rates(readback: &[f32], count: usize) -> Result<Vec<Rates>, DeviceError> {
    let (deriv, aux) = values(readback, 8, count, "SPH rates readback")?.split_at(4 * count);
    Ok(deriv
        .as_chunks::<4>()
        .0
        .iter()
        .zip(aux.as_chunks::<4>().0)
        .map(|(d, a)| Rates {
            deriv_vel_rho: d.map(f64::from),
            free_surface: a[0] != 0.,
            nabla_r: f64::from(a[1]),
            courant_dt: f64::from(a[2]),
            acceleration_dt: if a[3] == -1. {
                f64::INFINITY
            } else {
                f64::from(a[3])
            },
        })
        .collect())
}

/// The shifting velocities of `shifting` from the first `4 count` floats of
/// the shift buffer. A non-finite value fails.
pub fn shifts(readback: &[f32], count: usize) -> Result<Vec<Vec3>, DeviceError> {
    Ok(values(readback, 4, count, "SPH shifting readback")?
        .as_chunks::<4>()
        .0
        .iter()
        .map(|v| Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2])))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> cfd::Params {
        let mut v = [0.; cfd::Params::VALUES];
        v[0] = 1.;
        v[5..12].copy_from_slice(&[0.024, 2., 8e-3, 8e-6, 1000., 0.5, 30.]);
        v[18] = -9.81;
        cfd::Params::from_values(&v).unwrap()
    }

    #[test]
    fn packs_and_rejects() {
        let p = params();
        let position = [Vec3::ZERO, Vec3::new(0.02, 0., 0.)];
        let velocity = [Vec3::ZERO; 2];
        let rho = [[1000., 10., 0., -1.], [1000., 10., 0., 0.]];
        let s = cfd::State {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho,
        };
        let setup = pack(&p, None, &s, &[0, 2, 4], &[0, 1, 1, 0]).unwrap();
        assert_eq!(setup.neighbors, [0., 2., 4., 0., 1., 1., 0.]);
        assert_eq!(setup.parameters[18], -9.81);
        assert_eq!(setup.groups(), 1);
        // The list of marker 1 must start with marker 1.
        assert!(pack(&p, None, &s, &[0, 2, 4], &[0, 1, 0, 1]).is_err());
        assert!(pack(&p, None, &s, &[0, 2, 5], &[0, 1, 1, 0]).is_err());
        assert!(pack(&p, None, &s, &[0, 2, 4], &[0, 1, 1, 2]).is_err());
        let mut q = p;
        q.consistent_gradient = true;
        assert!(pack(&q, None, &s, &[0, 2, 4], &[0, 1, 1, 0]).is_err());
        // The shifting parameters must pass the checks of the f64 functions.
        let mut v = [0.; shifting::Params::VALUES];
        v[..7].copy_from_slice(&[1., 1., 0.024, 2., 0.02, 8e-3, 0.]);
        v[13] = 1e-4;
        let shift = shifting::Params::from_values(&v).unwrap();
        assert!(pack(&p, Some(&shift), &s, &[0, 2, 4], &[0, 1, 1, 0]).is_ok());
        for d0 in [0., -0.02] {
            let bad = shifting::Params { d0, ..shift };
            assert!(pack(&p, Some(&bad), &s, &[0, 2, 4], &[0, 1, 1, 0]).is_err());
        }
        let big = [Vec3::new(1e39, 0., 0.), Vec3::ZERO];
        let far = cfd::State {
            position: &big,
            ..s
        };
        assert_eq!(
            pack(&p, None, &far, &[0, 2, 4], &[0, 1, 1, 0]),
            Err(DeviceError::Range("SPH marker positions"))
        );
        let tiny = [Vec3::new(1e-40, 0., 0.), Vec3::ZERO];
        let flush = cfd::State {
            position: &tiny,
            ..s
        };
        assert!(pack(&p, None, &flush, &[0, 2, 4], &[0, 1, 1, 0]).is_err());
    }

    #[test]
    fn readback_checks() {
        let mut data = vec![0_f32; 16];
        data[15] = -1.;
        let r = rates(&data, 2).unwrap();
        assert_eq!(r[1].acceleration_dt, f64::INFINITY);
        data[0] = f32::NAN;
        assert_eq!(rates(&data, 2), Err(DeviceError::NonFinite));
        assert!(rates(&data[..15], 2).is_err());
        // 8 count and 4 count overflow to zero.
        assert!(rates(&data, usize::MAX / 8 + 1).is_err());
        assert!(shifts(&data, usize::MAX / 4 + 1).is_err());
        assert_eq!(
            shifts(&[0., 1., 2., 0.], 1).unwrap(),
            vec![Vec3::new(0., 1., 2.)]
        );
        assert!(shifts(&[f32::INFINITY, 0., 0., 0.], 1).is_err());
    }
}
