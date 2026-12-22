//! Fluid (CFD) right-hand side of chrono_fsi/sph. The caller writes the input
//! block with `mesh_values` and reads the result block with `output_buffer`.
//! Every function returns the number of result values, or zero for a rejected
//! input. The parameter block has the layout of `Params::from_values`, and each
//! marker the 19 values of the boundary and CRM blocks (the stress and MCC
//! entries are ignored).

use super::{
    geometry::DATA,
    sph::{block, marker_rho_pres_mu, marker_vectors, publish, Block},
};
use crate::sph::cfd::{self, Params, State};

const RATE: usize = 8;
const CORRECTION: usize = 19;

fn with_state<T>(
    count: usize,
    f: impl FnOnce(&Params, &State, &[u32], &[u32]) -> Option<T>,
) -> Option<T> {
    DATA.with_borrow(|v| {
        let p = Params::from_values(v.get(..Params::VALUES)?)?;
        let Block { body, start, list } = block(v, Params::VALUES, count)?;
        let position = marker_vectors(body, count, 0);
        let velocity = marker_vectors(body, count, 3);
        let rho_pres_mu = marker_rho_pres_mu(body, count);
        let state = State {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
        };
        f(&p, &state, &start, &list)
    })
}

/// The rates of all markers (CfdCalcRHS_D). Result: 8 values per marker
/// (acceleration and density rate, free-surface flag, position divergence,
/// Courant and acceleration time steps).
#[no_mangle]
pub extern "C" fn sph_cfd_rates(count: usize) -> usize {
    let out = with_state(count, |p, s, start, list| {
        let mut out = Vec::with_capacity(count * RATE);
        for i in 0..count {
            let r = cfd::rhs(p, s, start, list, i).ok()?;
            out.extend(r.deriv_vel_rho);
            out.extend([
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

/// The correction matrices of all markers (calc_G_Matrix, calc_A_Matrix and
/// calc_L_Matrix). Result: 19 values per marker: G (9, row-major), a flag that
/// is 1 where L exists and L (9, zero where the 6x6 system is singular).
#[no_mangle]
pub extern "C" fn sph_cfd_corrections(count: usize) -> usize {
    let out = with_state(count, |p, s, start, list| {
        let mut out = Vec::with_capacity(count * CORRECTION);
        for i in 0..count {
            let (g, l) = cfd::correction_matrices(p, s, start, list, i).ok()?;
            out.extend(g);
            out.push(f64::from(u8::from(l.is_some())));
            out.extend(l.unwrap_or([0.; 9]));
        }
        Some(out)
    });
    out.map_or(0, publish)
}
