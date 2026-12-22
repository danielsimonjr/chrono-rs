//! Granular SPH (CRM) kernels of chrono_fsi/sph. The caller writes the input
//! block with `mesh_values` and reads the result block with `output_buffer`.
//! Every function returns the number of result values, or zero for a rejected
//! input. The layout of a parameter block is that of `Params::from_values`.

use super::{
    geometry::DATA,
    sph::{block, marker_rho_pres_mu, marker_vectors, publish, vec3, Block},
};
use crate::{
    math::Vec3,
    sph::crm::{self, FrictionLaw, Params, State, Stress},
};

const RATE: usize = 15;
const STEP_INPUT: usize = Params::VALUES + 2 + 7 + 11;

/// One explicit stress update (TauEulerStep). Input: the parameter block, then
/// dt, the free-surface flag, the stress rates (diagonal, off-diagonal), the
/// density rate and the state (diagonal, off-diagonal, density, pressure, then
/// the MCC state). Result: the state in the same order and a failure flag.
#[no_mangle]
pub extern "C" fn sph_crm_tau_step() -> usize {
    let out = DATA.with_borrow(|v| {
        let v: &[f64; STEP_INPUT] = v.as_slice().try_into().ok()?;
        let p = Params::from_values(&v[..Params::VALUES])?;
        let w = &v[Params::VALUES..];
        let state = Stress {
            tau_diag: vec3(&w[9..]),
            tau_off: vec3(&w[12..]),
            rho_pressure: [w[15], w[16]],
            pc_ev_sv: vec3(&w[17..]),
        };
        let (next, failed) = crm::tau_euler_step(
            &p,
            w[0],
            vec3(&w[2..]),
            vec3(&w[5..]),
            w[8],
            w[1] != 0.,
            state,
        )?;
        Some(vec![
            next.tau_diag.x,
            next.tau_diag.y,
            next.tau_diag.z,
            next.tau_off.x,
            next.tau_off.y,
            next.tau_off.z,
            next.rho_pressure[0],
            next.rho_pressure[1],
            next.pc_ev_sv.x,
            next.pc_ev_sv.y,
            next.pc_ev_sv.z,
            f64::from(u8::from(failed)),
        ])
    });
    out.map_or(0, publish)
}

/// The rates of all markers (CrmCalcRHS_D). Input: the parameter block, `count`
/// markers of 19 values (position, velocity, density, pressure, viscosity,
/// marker code, stress diagonal, stress off-diagonal, MCC state), the `count + 1`
/// neighbor offsets and the neighbor list. Result: 15 values per marker
/// (acceleration and density rate, stress rates, MCC volumetric rate, free-surface
/// flag, position divergence, Courant and acceleration time steps).
#[no_mangle]
pub extern "C" fn sph_crm_rates(count: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        let n = count;
        let p = Params::from_values(v.get(..Params::VALUES)?)?;
        let Block { body, start, list } = block(v, Params::VALUES, n)?;
        let position = marker_vectors(body, n, 0);
        let velocity = marker_vectors(body, n, 3);
        let tau_diag = marker_vectors(body, n, 10);
        let tau_off = marker_vectors(body, n, 13);
        let pc_ev_sv = marker_vectors(body, n, 16);
        let rho_pres_mu = marker_rho_pres_mu(body, n);
        let state = State {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
            tau_diag: &tau_diag,
            tau_off: &tau_off,
            pc_ev_sv: &pc_ev_sv,
        };
        let mut out = Vec::with_capacity(n * RATE);
        for (i, pc) in pc_ev_sv.iter().enumerate() {
            let r = crm::rhs(&p, &state, &start, &list, i).ok()?;
            out.extend([
                r.deriv_vel_rho[0],
                r.deriv_vel_rho[1],
                r.deriv_vel_rho[2],
                r.deriv_vel_rho[3],
                r.d_tau_diag.x,
                r.d_tau_diag.y,
                r.d_tau_diag.z,
                r.d_tau_off.x,
                r.d_tau_off.y,
                r.d_tau_off.z,
                r.volumetric_rate.unwrap_or(pc.y),
                f64::from(u8::from(r.free_surface)),
                r.nabla_r,
                r.courant_dt,
                r.acceleration_dt,
            ]);
        }
        Some(out)
    });
    out.map_or(0, publish)
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn sph_crm_strain_rate(
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
    f: f64,
    g: f64,
    h: f64,
    i: f64,
) -> f64 {
    crm::strain_rate(Vec3::new(a, b, c), Vec3::new(d, e, f), Vec3::new(g, h, i))
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn sph_crm_tensor_norm(
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    e: f64,
    f: f64,
    g: f64,
    h: f64,
    i: f64,
) -> f64 {
    crm::tensor_norm(&[a, b, c, d, e, f, g, h, i])
}

#[no_mangle]
pub extern "C" fn sph_crm_sym_tensor_norm(a: f64, b: f64, c: f64, d: f64, e: f64, f: f64) -> f64 {
    crm::sym_tensor_norm(Vec3::new(a, b, c), Vec3::new(d, e, f))
}

#[no_mangle]
pub extern "C" fn sph_crm_inertia(rate: f64, rho: f64, p: f64, diameter: f64) -> f64 {
    crm::inertia_number(rate, rho, p, diameter)
}

#[no_mangle]
pub extern "C" fn sph_crm_mu_i(law: usize, i: f64, mu_s: f64, mu_2: f64, i0: f64, b: f64) -> f64 {
    [
        FrictionLaw::Constant,
        FrictionLaw::Linear,
        FrictionLaw::Nonlinear,
    ]
    .get(law)
    .map_or(f64::NAN, |&law| crm::mu_of_i(law, i, mu_s, mu_2, i0, b))
}

/// With `upstream` set, the function reproduces the `max` of the compiled mu_eff.
#[no_mangle]
pub extern "C" fn sph_crm_mu_eff(rate: f64, p: f64, mu_i: f64, mu_max: f64, upstream: bool) -> f64 {
    if upstream {
        crm::effective_viscosity_upstream(rate, p, mu_i, mu_max)
    } else {
        crm::effective_viscosity(rate, p, mu_i, mu_max)
    }
}

#[no_mangle]
pub extern "C" fn sph_crm_hb_stress(rate: f64, k: f64, n: f64, tau0: f64) -> f64 {
    crm::herschel_bulkley_stress(rate, k, n, tau0)
}

#[no_mangle]
pub extern "C" fn sph_crm_hb_mu_eff(rate: f64, k: f64, n: f64, tau0: f64, mu_max: f64) -> f64 {
    crm::herschel_bulkley_mu_eff(rate, k, n, tau0, mu_max)
}
