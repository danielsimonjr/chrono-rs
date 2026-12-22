//! Boundary (BCE) marker kernels of chrono_fsi/sph. The caller writes the input
//! block with `mesh_values` and reads the result block with `output_buffer`.
//! Every function returns the number of result values, or zero for a rejected
//! input. The input block holds the parameters (`Params::from_values`), then
//! `count` markers of 19 values (position, velocity, density, pressure,
//! viscosity, marker code, stress diagonal, stress off-diagonal, boundary
//! acceleration), the `count + 1` neighbor offsets and the neighbor list.

use super::{
    geometry::DATA,
    sph::{block, marker_rho_pres_mu, marker_vectors, publish, Block},
};
use crate::sph::boundary::{self, Markers, Method, Params, Problem};

fn run(
    count: usize,
    compute: impl Fn(&Params, &Markers, &[u32], &[u32]) -> Option<Vec<f64>>,
) -> usize {
    let out = DATA.with_borrow(|v| {
        let p = Params::from_values(v.get(..Params::VALUES)?)?;
        let Block { body, start, list } = block(v, Params::VALUES, count)?;
        let position = marker_vectors(body, count, 0);
        let velocity = marker_vectors(body, count, 3);
        let tau_diag = marker_vectors(body, count, 10);
        let tau_off = marker_vectors(body, count, 13);
        let acceleration = marker_vectors(body, count, 16);
        let rho_pres_mu = marker_rho_pres_mu(body, count);
        let markers = Markers {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
            tau_diag: &tau_diag,
            tau_off: &tau_off,
            acceleration: &acceleration,
        };
        compute(&p, &markers, &start, &list)
    });
    out.map_or(0, publish)
}

/// The state of every marker after one boundary kernel. `holmes` selects the
/// Holmes method (Adami otherwise) and `crm` the granular problem (fluid
/// otherwise). Result: 11 values per marker, velocity, density, pressure,
/// stress diagonal and off-diagonal.
#[no_mangle]
pub extern "C" fn sph_boundary(count: usize, holmes: bool, crm: bool) -> usize {
    run(count, |p, m, start, list| {
        let method = if holmes {
            Method::Holmes
        } else {
            Method::Adami
        };
        let problem = if crm { Problem::Crm } else { Problem::Cfd };
        let out = boundary::apply(p, method, problem, m, start, list).ok()?;
        Some(
            out.iter()
                .flat_map(|o| {
                    [
                        o.velocity.x,
                        o.velocity.y,
                        o.velocity.z,
                        o.density,
                        o.pressure,
                        o.tau_diag.x,
                        o.tau_diag.y,
                        o.tau_diag.z,
                        o.tau_off.x,
                        o.tau_off.y,
                        o.tau_off.z,
                    ]
                })
                .collect(),
        )
    })
}

/// The kernel support sums of every marker (calcKernelSupport_D), two values each.
#[no_mangle]
pub extern "C" fn sph_boundary_support(count: usize) -> usize {
    run(count, |p, m, start, list| {
        (0..m.position.len())
            .map(|i| boundary::kernel_support(p, m, start, list, i).ok())
            .collect::<Option<Vec<_>>>()
            .map(|s| s.into_iter().flatten().collect())
    })
}
