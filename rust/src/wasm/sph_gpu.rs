//! Host half of the SPH kernels on WebGPU (chrono_rs::sph::device), for
//! `rust/web/sph-gpu.mjs`. The caller writes the input block with
//! `mesh_values` and reads the result block with `output_buffer`. Every
//! function returns the number of result values, or zero for a rejected input.

use super::{
    geometry::DATA,
    sph::{block, marker_rho_pres_mu, marker_vectors, publish, Block},
};
use crate::sph::{
    boundary::{self, Markers, Method, Problem},
    cfd::{self, State},
    device, shifting,
};

/// Pack a state for sph.wgsl. Input: the fluid parameter block of
/// `sph_cfd_rates`, with `shift` the shifting parameter block of
/// `sph_shifting`, then the markers and neighbor lists of `sph_cfd_rates`.
/// Result: the 32 parameters, then 4 floats per marker of position, velocity
/// and density, pressure, viscosity and code, then the offsets and lists. All
/// values are f32 values.
#[no_mangle]
pub extern "C" fn sph_gpu_pack(count: usize, shift: bool) -> usize {
    let out = DATA.with_borrow(|v| {
        let p = cfd::Params::from_values(v.get(..cfd::Params::VALUES)?)?;
        let mut head = cfd::Params::VALUES;
        let sp = if shift {
            let end = head + shifting::Params::VALUES;
            let sp = shifting::Params::from_values(v.get(head..end)?)?;
            head = end;
            Some(sp)
        } else {
            None
        };
        let Block { body, start, list } = block(v, head, count)?;
        let position = marker_vectors(body, count, 0);
        let velocity = marker_vectors(body, count, 3);
        let rho_pres_mu = marker_rho_pres_mu(body, count);
        let s = State {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
        };
        let setup = device::pack(&p, sp.as_ref(), &s, &start, &list).ok()?;
        let parts = [
            &setup.parameters[..],
            &setup.position,
            &setup.velocity,
            &setup.rho_pres_mu,
            &setup.neighbors,
        ];
        Some(
            parts
                .iter()
                .flat_map(|x| x.iter().map(|&y| f64::from(y)))
                .collect(),
        )
    });
    out.map_or(0, publish)
}

/// Check the `8 count` floats of the rates readback (written as f64). Result: 8
/// values per marker as in `sph_cfd_rates`, with an infinite acceleration step
/// where the shader marks one.
#[no_mangle]
pub extern "C" fn sph_gpu_rates(count: usize) -> usize {
    let out: Option<Vec<f64>> = DATA.with_borrow(|v| {
        let floats: Vec<f32> = v.iter().map(|&x| x as f32).collect();
        let rates = device::rates(&floats, count).ok()?;
        Some(
            rates
                .iter()
                .flat_map(|r| {
                    let [a, b, c, d] = r.deriv_vel_rho;
                    let flag = f64::from(u8::from(r.free_surface));
                    [a, b, c, d, flag, r.nabla_r, r.courant_dt, r.acceleration_dt]
                })
                .collect(),
        )
    });
    out.map_or(0, publish)
}

/// Check the `4 count` floats of the shifting readback (written as f64).
/// Result: 3 values per marker.
#[no_mangle]
pub extern "C" fn sph_gpu_shifts(count: usize) -> usize {
    let out: Option<Vec<f64>> = DATA.with_borrow(|v| {
        let floats: Vec<f32> = v.iter().map(|&x| x as f32).collect();
        let shifts = device::shifts(&floats, count).ok()?;
        Some(shifts.iter().flat_map(|s| [s.x, s.y, s.z]).collect())
    });
    out.map_or(0, publish)
}

/// Pack a state for the boundary kernels of sph.wgsl (`kernelSupport`,
/// `boundary`). Input: the block of `sph_boundary` (parameters, markers,
/// neighbor lists). Result: the 32 parameters, then 4 floats per marker of
/// position, velocity and density, pressure, viscosity and code, then 12
/// floats per marker of stress diagonal, stress off-diagonal and boundary
/// acceleration, then the offsets and lists. All values are f32 values.
#[no_mangle]
pub extern "C" fn sph_gpu_boundary_pack(count: usize, holmes: bool, crm: bool) -> usize {
    let out = DATA.with_borrow(|v| {
        let p = boundary::Params::from_values(v.get(..boundary::Params::VALUES)?)?;
        let Block { body, start, list } = block(v, boundary::Params::VALUES, count)?;
        let [position, velocity, tau_diag, tau_off, acceleration] =
            [0, 3, 10, 13, 16].map(|offset| marker_vectors(body, count, offset));
        let rho_pres_mu = marker_rho_pres_mu(body, count);
        let m = Markers {
            position: &position,
            velocity: &velocity,
            rho_pres_mu: &rho_pres_mu,
            tau_diag: &tau_diag,
            tau_off: &tau_off,
            acceleration: &acceleration,
        };
        let method = if holmes {
            Method::Holmes
        } else {
            Method::Adami
        };
        let problem = if crm { Problem::Crm } else { Problem::Cfd };
        let b = device::pack_boundary(&p, method, problem, &m, &start, &list).ok()?;
        let s = &b.setup;
        let parts = [
            &s.parameters[..],
            &s.position,
            &s.velocity,
            &s.rho_pres_mu,
            &b.extra,
            &s.neighbors,
        ];
        Some(
            parts
                .iter()
                .flat_map(|x| x.iter().map(|&y| f64::from(y)))
                .collect(),
        )
    });
    out.map_or(0, publish)
}

/// Check the `16 count` floats of the `boundary` readback (written as f64).
/// Result: 11 values per marker as in `sph_boundary`.
#[no_mangle]
pub extern "C" fn sph_gpu_boundary(count: usize) -> usize {
    let out: Option<Vec<f64>> = DATA.with_borrow(|v| {
        let floats: Vec<f32> = v.iter().map(|&x| x as f32).collect();
        let state = device::boundary_state(&floats, count).ok()?;
        Some(
            state
                .iter()
                .flat_map(|o| {
                    let (v, d, f) = (o.velocity, o.tau_diag, o.tau_off);
                    [
                        v.x, v.y, v.z, o.density, o.pressure, d.x, d.y, d.z, f.x, f.y, f.z,
                    ]
                })
                .collect(),
        )
    });
    out.map_or(0, publish)
}

/// Check the `4 count` floats of the `kernelSupport` readback (written as
/// f64). Result: 2 values per marker.
#[no_mangle]
pub extern "C" fn sph_gpu_support(count: usize) -> usize {
    let out: Option<Vec<f64>> = DATA.with_borrow(|v| {
        let floats: Vec<f32> = v.iter().map(|&x| x as f32).collect();
        let sums = device::kernel_support(&floats, count).ok()?;
        Some(sums.iter().flatten().copied().collect())
    });
    out.map_or(0, publish)
}
