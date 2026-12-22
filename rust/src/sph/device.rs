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
    cfd::{self, Rates},
    crm::Viscosity,
    shifting::{self, Method},
    Kernel,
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
    if n == 0 || s.velocity.len() != n || s.rho_pres_mu.len() != n || start.len() != n + 1 {
        return Err(DeviceError::Size("SPH marker arrays"));
    }
    // Indices and offsets travel as f32, which is exact up to 2^24.
    let limit = 1 << 24;
    if n + 1 + list.len() > limit
        || start.windows(2).any(|w| w[0] > w[1])
        || start[n] as usize != list.len()
        || list.iter().any(|&j| j as usize >= n)
        || (0..n).any(|i| list.get(start[i] as usize) != Some(&(i as u32)))
    {
        return Err(DeviceError::Size("SPH neighbor lists"));
    }
    let valid = cfd::Params::from_values(&values(p)).is_some();
    if !valid || p.consistent_gradient || p.consistent_laplacian {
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
        if !same || !taper || sp.dt <= 0. {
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
    let vectors = |v: &[Vec3], what| -> Result<Vec<f32>, DeviceError> {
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
    };
    let mut rho_pres_mu = Vec::with_capacity(4 * n);
    for r in s.rho_pres_mu {
        if r[0] <= 0. {
            return Err(DeviceError::Range("SPH marker densities"));
        }
        for x in r {
            rho_pres_mu.push(narrow(*x, "SPH marker densities")?);
        }
    }
    Ok(Setup {
        count: n,
        parameters,
        position: vectors(s.position, "SPH marker positions")?,
        velocity: vectors(s.velocity, "SPH marker velocities")?,
        rho_pres_mu,
        neighbors: start.iter().chain(list).map(|&k| k as f32).collect(),
    })
}

// The flat layout of cfd::Params::from_values, to reuse its checks.
fn values(p: &cfd::Params) -> [f64; cfd::Params::VALUES] {
    [
        kernel_code(p.kernel),
        match p.viscosity {
            Viscosity::Laminar => 0.,
            Viscosity::ArtificialUnilateral => 1.,
            Viscosity::ArtificialBilateral => 2.,
        },
        f64::from(u8::from(p.use_delta_sph)),
        f64::from(u8::from(p.consistent_gradient)),
        f64::from(u8::from(p.consistent_laplacian)),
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
        p.gravity.x,
        p.gravity.y,
        p.gravity.z,
        p.body_force.x,
        p.body_force.y,
        p.body_force.z,
        p.periods.x,
        p.periods.y,
        p.periods.z,
    ]
}

/// The rates of `cfdRates` from the first `8 count` floats of the rates
/// buffer. A non-finite value fails; the marker of an acceleration step of -1
/// gets an infinite step, as the f64 code gives.
pub fn rates(readback: &[f32], count: usize) -> Result<Vec<Rates>, DeviceError> {
    if readback.len() < 8 * count {
        return Err(DeviceError::Size("SPH rates readback"));
    }
    if readback[..8 * count].iter().any(|x| !x.is_finite()) {
        return Err(DeviceError::NonFinite);
    }
    let (deriv, aux) = readback[..8 * count].split_at(4 * count);
    Ok(deriv
        .chunks_exact(4)
        .zip(aux.chunks_exact(4))
        .map(|(d, a)| Rates {
            deriv_vel_rho: [d[0], d[1], d[2], d[3]].map(f64::from),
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
    if readback.len() < 4 * count {
        return Err(DeviceError::Size("SPH shifting readback"));
    }
    let out: Vec<Vec3> = readback[..4 * count]
        .chunks_exact(4)
        .map(|v| Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2])))
        .collect();
    if out.iter().all(|v| v.is_finite()) {
        Ok(out)
    } else {
        Err(DeviceError::NonFinite)
    }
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
        assert_eq!(
            shifts(&[0., 1., 2., 0.], 1).unwrap(),
            vec![Vec3::new(0., 1., 2.)]
        );
        assert!(shifts(&[f32::INFINITY, 0., 0., 0.], 1).is_err());
    }
}
