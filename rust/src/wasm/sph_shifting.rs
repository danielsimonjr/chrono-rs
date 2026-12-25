//! Particle shifting and density re-initialisation of chrono_fsi/sph. The
//! caller writes the input block with `mesh_values` and reads the result block
//! with `output_buffer`. Every function returns the number of result values, or
//! zero for a rejected input. The parameter block has the layout of
//! `Params::from_values`, and each marker the 19 values of the boundary and
//! CRM blocks, with the position divergence in place of the first stress entry
//! (the other entries are ignored).

use super::{
    geometry::DATA,
    sph::{block, marker_rho_pres_mu, marker_vectors, publish, Block},
};
use crate::sph::shifting::{self, Params, State};

/// The shifting velocity of all markers (Calc_Shifting_D), 3 values per marker.
#[no_mangle]
pub extern "C" fn sph_shifting(count: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        let p = Params::from_values(v.get(..Params::VALUES)?)?;
        let Block { body, start, list } = block(v, Params::VALUES, count)?;
        let position = marker_vectors(body, count, 0);
        let velocity = marker_vectors(body, count, 3);
        let divergence: Vec<f64> = marker_vectors(body, count, 10)
            .iter()
            .map(|d| d.x)
            .collect();
        let rho_pres_mu = marker_rho_pres_mu(body, count);
        let s = State {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
        };
        let mut out = Vec::with_capacity(3 * count);
        for i in 0..count {
            let v = shifting::velocity(&p, &s, &divergence, &start, &list, i).ok()?;
            out.extend([v.x, v.y, v.z]);
        }
        Some(out)
    });
    out.map_or(0, publish)
}

/// The density of every marker after calcRho_kernel with the argument zero:
/// the Shepard sum for SPH markers, the input density for the others.
#[no_mangle]
pub extern "C" fn sph_density_reinit(count: usize) -> usize {
    let out: Option<Vec<f64>> = DATA.with_borrow(|v| {
        let p = Params::from_values(v.get(..Params::VALUES)?)?;
        let Block { body, start, list } = block(v, Params::VALUES, count)?;
        let position = marker_vectors(body, count, 0);
        let velocity = marker_vectors(body, count, 3);
        let rho_pres_mu = marker_rho_pres_mu(body, count);
        let s = State {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
        };
        (0..count)
            .map(|i| {
                let rho = shifting::reinitialized_density(&p, &s, &start, &list, i).ok()?;
                Some(rho.unwrap_or(rho_pres_mu[i][0]))
            })
            .collect()
    });
    out.map_or(0, publish)
}

/// `collideCellDensityReInit` for every marker, 2 values each: the density of ReCalcDensityD_F1 and
/// the volume fraction.
#[no_mangle]
pub extern "C" fn sph_density_sums(count: usize) -> usize {
    let out = DATA.with_borrow(|v| {
        let p = Params::from_values(v.get(..Params::VALUES)?)?;
        let Block { body, start, list } = block(v, Params::VALUES, count)?;
        let position = marker_vectors(body, count, 0);
        let velocity = marker_vectors(body, count, 3);
        let rho_pres_mu = marker_rho_pres_mu(body, count);
        let s = State {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
        };
        let mut out = Vec::with_capacity(2 * count);
        for i in 0..count {
            let (density, volume) = shifting::density_sums(&p, &s, &start, &list, i).ok()?;
            out.extend([density, volume]);
        }
        Some(out)
    });
    out.map_or(0, publish)
}
