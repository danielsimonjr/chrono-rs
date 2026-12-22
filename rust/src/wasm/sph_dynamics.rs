//! Per-marker update kernels of chrono_fsi/sph (SphFluidDynamics.cu). The
//! caller writes the input block with `mesh_values` and reads the result block
//! with `output_buffer`. The function returns the number of result values, or
//! zero for a rejected input.

use super::{geometry::DATA, sph::publish, sph::vec3};
use crate::sph::{
    dynamics::{self, ActiveDomain, Bounds, Domain, Marker, State, Step},
    Eos,
};

const SETTINGS: usize = 28;
const DOMAIN: usize = 13;
const MARKER: usize = 18;

/// One kernel on `count` markers. Input: eos (0 Tait, 1 isothermal), rho0,
/// sound speed, base pressure, dt, time, active-domain flag, free-flow
/// duration, periodic flags (3), origin (3), size (3), cMin (3), cMax (3),
/// pressure jumps (3), inlet velocity, inlet x; the number of active domains and
/// 13 values each (inverted flag, active min and max, extended min and max);
/// then 18 values per marker (position, velocity, density, pressure,
/// viscosity, code, XSPH velocity, acceleration, density rate, activity).
/// `op`: 0 UpdateActivityD (activity, extended activity, velocity), 1
/// EulerStep_D and 2 MidpointStep_D (position, velocity, density, pressure), 3
/// ApplyInletBoundaryX_D (position, velocity, pressure), 4 to 6 the periodic
/// kernels along x, y and z (position, pressure).
#[no_mangle]
pub extern "C" fn sph_dynamics(count: usize, op: u32) -> usize {
    let out: Option<Vec<f64>> = DATA.with_borrow(|v| {
        let s = v.get(..SETTINGS)?;
        if !s.iter().all(|x| x.is_finite()) || s[4] <= 0. {
            return None;
        }
        let eos = State {
            eos: [Eos::Tait, Eos::Isothermal]
                .get(usize::try_from(s[0] as i64).ok()?)
                .copied()?,
            rho0: s[1],
            sound_speed: s[2],
            base_pressure: s[3],
        };
        let flag = |x: f64| x != 0.;
        let domain = Domain {
            origin: vec3(&s[11..]),
            dims: vec3(&s[14..]),
            periodic: [flag(s[8]), flag(s[9]), flag(s[10])],
            free_flow_duration: s[7],
        };
        let bounds = Bounds {
            min: vec3(&s[17..]),
            max: vec3(&s[20..]),
            delta_pressure: vec3(&s[23..]),
            inlet_velocity: s[26],
            inlet_x: s[27],
        };
        let k = *v.get(SETTINGS)? as usize;
        let head = k.checked_mul(DOMAIN)?.checked_add(SETTINGS + 1)?;
        let domains: Vec<ActiveDomain> = v
            .get(SETTINGS + 1..head)?
            .as_chunks::<DOMAIN>()
            .0
            .iter()
            .map(|d| ActiveDomain {
                inverted: flag(d[0]),
                active_min: vec3(&d[1..]),
                active_max: vec3(&d[4..]),
                extended_min: vec3(&d[7..]),
                extended_max: vec3(&d[10..]),
            })
            .collect();
        let body = v.get(head..head.checked_add(count.checked_mul(MARKER)?)?)?;
        if body.len() != count * MARKER
            || head + body.len() != v.len()
            || !body.iter().all(|x| x.is_finite())
        {
            return None;
        }
        let mut out = Vec::new();
        for b in body.as_chunks::<MARKER>().0 {
            let mut m = Marker {
                position: vec3(b),
                velocity: vec3(&b[3..]),
                rho_pres_mu: [b[6], b[7], b[8], b[9]],
            };
            match op {
                0 => {
                    let ad = flag(s[6]).then_some(&domains[..]);
                    let (a, e) = dynamics::update_activity(&mut m, &domain, ad, s[5]);
                    out.extend([
                        f64::from(a),
                        f64::from(e),
                        m.velocity.x,
                        m.velocity.y,
                        m.velocity.z,
                    ]);
                }
                1 | 2 => {
                    let kind = if op == 1 { Step::Euler } else { Step::Midpoint };
                    let deriv = [b[13], b[14], b[15], b[16]];
                    dynamics::step(
                        &mut m,
                        kind,
                        &eos,
                        s[4],
                        vec3(&b[10..]),
                        deriv,
                        b[17] as i32,
                    )?;
                    out.extend([
                        m.position.x,
                        m.position.y,
                        m.position.z,
                        m.velocity.x,
                        m.velocity.y,
                        m.velocity.z,
                    ]);
                    out.extend(&m.rho_pres_mu[..2]);
                }
                3 => {
                    dynamics::apply_inlet_x(&mut m, &bounds);
                    out.extend([
                        m.position.x,
                        m.position.y,
                        m.position.z,
                        m.velocity.x,
                        m.velocity.y,
                        m.velocity.z,
                    ]);
                    out.push(m.rho_pres_mu[1]);
                }
                4..=6 => {
                    dynamics::apply_periodic(&mut m, &bounds, op as usize - 4);
                    out.extend([m.position.x, m.position.y, m.position.z, m.rho_pres_mu[1]]);
                }
                _ => return None,
            }
        }
        Some(out)
    });
    out.map_or(0, publish)
}
