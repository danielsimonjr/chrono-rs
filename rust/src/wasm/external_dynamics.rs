//! ChExternalDynamicsODE and ChExternalDynamicsDAE items of the world, with the built-in models of
//! `physics::external_dynamics` (a browser model cannot be a Rust callback). Parameters and results pass through the
//! values buffer of `mesh_values` and `output_buffer`.
use super::{geometry::DATA, WORLD};
use crate::physics::{
    DaeModel, External, ExternalDae, ExternalOde, LinearOde, OdeModel, PendulumDae, RotorDae,
    VanDerPolOde,
};

fn flag(x: f64) -> Option<bool> {
    match x {
        0. => Some(false),
        1. => Some(true),
        _ => None,
    }
}

fn ode_model(kind: u32, d: &[f64]) -> Option<Box<dyn OdeModel>> {
    match kind {
        // mu, amplitude, omega, x0, v0, stiff, analytic
        0 => {
            let &[mu, a, w, x, v, stiff, analytic] = d else {
                return None;
            };
            let model = VanDerPolOde::new(mu, [a, w], [x, v], flag(stiff)?, flag(analytic)?)?;
            Some(Box::new(model))
        }
        // n, stiff, analytic, omega, A (n²), b (n), c (n), y0 (n)
        1 => {
            let (&[n, stiff, analytic, omega], rest) = d.split_first_chunk::<4>()?;
            if !(1. ..=crate::physics::MAX_EXTERNAL_STATES as f64).contains(&n) || n.fract() != 0. {
                return None;
            }
            let n = n as usize;
            if rest.len() != n * n + 3 * n {
                return None;
            }
            let (a, rest) = rest.split_at(n * n);
            let (b, rest) = rest.split_at(n);
            let (c, y0) = rest.split_at(n);
            let model = LinearOde::new(a, b, c, omega, y0, (flag(stiff)?, flag(analytic)?))?;
            Some(Box::new(model))
        }
        _ => None,
    }
}

fn dae_model(kind: u32, d: &[f64]) -> Option<Box<dyn DaeModel>> {
    match kind {
        // mass, coupling, length, amplitude, omega, damping, drag, spring, gravity, theta, spin,
        // explicit, stiff, rheonomous, analytic
        0 => {
            let &[mass, coupling, length, amplitude, omega, damping, drag, spring, gravity, theta, spin, e, s, r, a] =
                d
            else {
                return None;
            };
            let model = PendulumDae {
                mass,
                coupling,
                length,
                amplitude,
                omega,
                damping,
                drag,
                spring,
                gravity,
                theta,
                spin,
                explicit: flag(e)?,
                stiff: flag(s)?,
                rheonomous: flag(r)?,
                analytic: flag(a)?,
            };
            model.valid().then(|| Box::new(model) as Box<dyn DaeModel>)
        }
        // stiffness, damping, torque, angle, speed
        1 => {
            let &[stiffness, damping, torque, angle, speed] = d else {
                return None;
            };
            let model = RotorDae {
                stiffness,
                damping,
                torque,
                angle,
                speed,
            };
            model.valid().then(|| Box::new(model) as Box<dyn DaeModel>)
        }
        _ => None,
    }
}

/// Add a ChExternalDynamicsODE item with model `kind` (0 Van der Pol, 1 linear) and the parameters in the values
/// buffer. Returns the item index, or -1 for invalid parameters or a full system.
#[no_mangle]
pub extern "C" fn external_ode_add(kind: u32) -> i32 {
    let Some(item) = DATA.with_borrow(|d| ExternalOde::new(ode_model(kind, d)?)) else {
        return -1;
    };
    WORLD.with_borrow_mut(|w| w.add_external_ode(item).map_or(-1, |id| id as i32))
}

/// Add a ChExternalDynamicsDAE item with model `kind` (0 pendulum, 1 rotor) and the parameters in the values
/// buffer. Returns the item index, or -1.
#[no_mangle]
pub extern "C" fn external_dae_add(kind: u32) -> i32 {
    let Some(item) = DATA.with_borrow(|d| ExternalDae::new(dae_model(kind, d)?)) else {
        return -1;
    };
    WORLD.with_borrow_mut(|w| w.add_external_dae(item).map_or(-1, |id| id as i32))
}

/// Write the state of item `id` to the values buffer and return its length, or -1. ODE: 0, n, states, right side.
/// DAE: 1, ny, nyd, nc, states, derivatives, accelerations, force, multipliers, explicit, stiff, rheonomous.
#[no_mangle]
pub extern "C" fn external_state(id: usize) -> i32 {
    let Some(out) = WORLD.with_borrow(|w| {
        Some(match w.external_items().get(id)? {
            External::Ode(o) => {
                let mut out = vec![0., o.num_states() as f64, f64::from(u8::from(o.is_stiff()))];
                out.extend(o.states().iter().chain(o.rhs()));
                out
            }
            External::Dae(d) => {
                let sizes = [
                    d.num_states(),
                    d.num_state_derivatives(),
                    d.num_constraints(),
                ];
                let mut out = vec![1.];
                out.extend(sizes.map(|n| n as f64));
                out.extend(
                    d.states()
                        .iter()
                        .chain(d.state_derivatives())
                        .chain(d.state_accelerations()),
                );
                out.extend(d.force().iter().chain(d.multipliers()));
                out.extend(
                    [d.in_explicit_form(), d.is_stiff(), d.is_rheonomous()]
                        .map(|b| f64::from(u8::from(b))),
                );
                out
            }
        })
    }) else {
        return -1;
    };
    let n = out.len() as i32;
    DATA.with(|d| d.replace(out));
    n
}

/// The terms of item `id` at its last update, for the factor `c` and the correction factors `c_a`, `c_v`, `c_x`,
/// with the values buffer holding `w` (velocities), `l` (multipliers), `x` (positions) and `dv` (velocities).
/// Writes `c F`, `c M w`, `c diag M`, (DAE only: `c C`, `c Ct`, `c Cqᵀ l`, `c Cq w`), the correction block
/// (row-major), `x ⊕ dv`, `(x ⊕ dv) ⊖ x` and the initial states (and derivatives), and returns the length, or -1.
/// An ODE takes no multipliers.
#[no_mangle]
pub extern "C" fn external_terms(id: usize, c: f64, c_a: f64, c_v: f64, c_x: f64) -> i32 {
    if ![c, c_a, c_v, c_x].iter().all(|v| v.is_finite()) {
        return -1;
    }
    let Some(item) = WORLD.with_borrow(|w| w.external_items().get(id).cloned()) else {
        return -1;
    };
    let out = DATA.with_borrow(|d| match item {
        External::Ode(o) => {
            let n = o.num_states();
            if d.len() != 3 * n {
                return None;
            }
            let (w, rest) = d.split_at(n);
            let (x, dv) = rest.split_at(n);
            let mut out = vec![0.; 3 * n];
            o.load_residual_f(&mut out[..n], c);
            o.load_residual_mv(&mut out[n..2 * n], w, c);
            o.load_lumped_mass(&mut out[2 * n..], c);
            out.extend(o.correction_matrix(c_a, c_v));
            out.extend(x.iter().zip(dv).map(|(x, d)| x + d));
            out.extend_from_slice(dv);
            out.extend(o.initial_states());
            Some(out)
        }
        External::Dae(mut e) => {
            let (ny, nv, m) = (
                e.num_states(),
                e.num_state_derivatives(),
                e.num_constraints(),
            );
            if d.len() != 2 * nv + m + ny {
                return None;
            }
            let (w, rest) = d.split_at(nv);
            let (l, rest) = rest.split_at(m);
            let (x, dv) = rest.split_at(ny);
            let mut f = vec![0.; nv];
            e.load_residual_f(&mut f, c);
            let mut mv = vec![0.; nv];
            e.load_residual_mv(&mut mv, w, c)?;
            let mut md = vec![0.; nv];
            e.load_lumped_mass(&mut md, c);
            let (mut qc, mut qt, mut cqv) = (vec![0.; m], vec![0.; m], vec![0.; m]);
            e.load_constraint_c(&mut qc, c);
            e.load_constraint_ct(&mut qt, c);
            e.load_constraint_cqv(&mut cqv, w, c);
            let mut cql = vec![0.; nv];
            e.load_residual_cql(&mut cql, l, c);
            let h = e.correction_matrix(c_a, c_v, c_x)?;
            let mut next = vec![0.; ny];
            e.int_state_increment(&mut next, x, dv)?;
            let mut back = vec![0.; nv];
            e.int_state_get_increment(&next, x, &mut back)?;
            let mut out = f;
            for part in [mv, md, qc, qt, cql, cqv, h, next, back] {
                out.extend(part);
            }
            out.extend(
                e.initial_states()
                    .iter()
                    .chain(&e.initial_state_derivatives()),
            );
            Some(out)
        }
    });
    let Some(out) = out else {
        return -1;
    };
    let n = out.len() as i32;
    DATA.with(|d| d.replace(out));
    n
}
