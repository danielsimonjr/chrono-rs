//! WebAssembly exports of the Kirchhoff shell materials (`crate::shell_material`): the elasticities, the Rayleigh
//! damping and the forward difference pieces with which JavaScript plasticity and damping laws get their tangent.
//! Arguments arrive in `mesh_values`; results leave there, as in `geometry`.

use super::geometry::{index, Input};
use crate::math::Vec3;
use crate::shell_material::{
    tangent_columns, tangent_points, KirchhoffElasticity, KirchhoffRayleigh, Matrix6,
};
use std::cell::RefCell;

/// Rayleigh dampings held by one instance.
const MAX_DAMPINGS: usize = 4096;

thread_local! {
    static DAMPINGS: RefCell<Vec<KirchhoffRayleigh>> = const { RefCell::new(Vec::new()) };
}

/// An elasticity from `[kind, values...]`: 0 isotropic (E, nu), 1 orthotropic (E_x, E_y, nu_xy, G_xy), 2 the
/// orthotropic (E, nu) constructor, 3 generic (36 values, row major). Returns it and the rest of the input.
pub(super) fn elasticity(input: &[f64]) -> Option<(KirchhoffElasticity, &[f64])> {
    let (&kind, rest) = input.split_first()?;
    let count = [2, 4, 2, 36].get(index(kind)?)?;
    let (v, rest) = rest.split_at_checked(*count)?;
    let e = match index(kind)? {
        0 => KirchhoffElasticity::isotropic(v[0], v[1])?,
        1 => KirchhoffElasticity::orthotropic(v[0], v[1], v[2], v[3])?,
        2 => KirchhoffElasticity::orthotropic_isotropic(v[0], v[1])?,
        _ => {
            let mut g = KirchhoffElasticity::generic();
            let mut m = [[0.; 6]; 6];
            m.iter_mut().flatten().zip(v).for_each(|(o, x)| *o = *x);
            g.set_ematrix(m)?;
            g
        }
    };
    Some((e, rest))
}

/// `[z_inf, z_sup, angle, eps (3), kur (3)]`.
fn layer_args(a: &[f64]) -> Option<(f64, f64, f64, Vec3, Vec3)> {
    (a.len() == 9).then_some(())?;
    Some((
        a[0],
        a[1],
        a[2],
        Vec3::new(a[3], a[4], a[5]),
        Vec3::new(a[6], a[7], a[8]),
    ))
}

fn flat(m: Matrix6) -> Vec<f64> {
    m.iter().flatten().copied().collect()
}

fn pair((n, m): (Vec3, Vec3)) -> Vec<f64> {
    vec![n.x, n.y, n.z, m.x, m.y, m.z]
}

fn elasticity_op(op: u32, input: &[f64]) -> Option<Vec<f64>> {
    let (e, a) = elasticity(input)?;
    match op {
        0..=2 => {
            let (zi, zs, angle, eps, kur) = layer_args(a)?;
            match op {
                0 => e.compute_stress(eps, kur, zi, zs, angle).map(pair),
                1 => e
                    .compute_stiffness_matrix(eps, kur, zi, zs, angle)
                    .map(flat),
                _ => e
                    .finite_difference_stiffness(eps, kur, zi, zs, angle)
                    .map(flat),
            }
        }
        3 if a.is_empty() => Some(match e {
            KirchhoffElasticity::Isotropic { .. } => vec![e.young_modulus()?, e.poisson_ratio()?],
            KirchhoffElasticity::Orthotropic { .. } => vec![
                e.young_modulus_x()?,
                e.young_modulus_y()?,
                e.poisson_ratio_xy()?,
                e.poisson_ratio_yx()?,
                e.shear_modulus_xy()?,
            ],
            KirchhoffElasticity::Generic(m) => flat(m),
        }),
        _ => None,
    }
}

/// Operation `op` of the elasticity at the head of `mesh_values`: 0 `ComputeStress` (n, m), 1
/// `ComputeStiffnessMatrix` and 2 the base forward difference matrix (36, row major), each of `[z_inf, z_sup,
/// angle, eps, kur]`, and 3 the getters. Returns the count of outputs, 0 when refused.
#[no_mangle]
pub extern "C" fn kirchhoff_elasticity_op(op: u32) -> usize {
    let input = Input::take();
    match elasticity_op(op, &input) {
        Some(out) => input.publish_within(out, 36),
        None => 0,
    }
}

/// The six strains of the forward difference of `[step, strain (6)]` (36 values), see
/// [crate::shell_material::tangent_points].
#[no_mangle]
pub extern "C" fn kirchhoff_tangent_points() -> usize {
    let input = Input::take();
    if input.len() != 7 || input.iter().any(|v| !v.is_finite()) || input[0] == 0. {
        return 0;
    }
    let mut strain = [0.; 6];
    strain.copy_from_slice(&input[1..]);
    let out = tangent_points(&strain, input[0])
        .iter()
        .flatten()
        .copied()
        .collect();
    input.publish_within(out, 36)
}

/// The forward difference matrix of `[step, stress at the strain (6), stresses at the six points (36)]`.
#[no_mangle]
pub extern "C" fn kirchhoff_tangent_columns() -> usize {
    let input = Input::take();
    if input.len() != 43 || input.iter().any(|v| !v.is_finite()) || input[0] == 0. {
        return 0;
    }
    let mut s0 = [0.; 6];
    s0.copy_from_slice(&input[1..7]);
    let mut s = [[0.; 6]; 6];
    s.iter_mut()
        .flatten()
        .zip(&input[7..])
        .for_each(|(o, x)| *o = *x);
    match tangent_columns(&s0, &s, input[0]) {
        Some(k) => input.publish_within(flat(k), 36),
        None => 0,
    }
}

/// `ChDampingKirchhoffRayleigh(elasticity, beta)` from `[elasticity..., beta]`. Returns the handle or -1.
#[no_mangle]
pub extern "C" fn kirchhoff_rayleigh_create() -> i32 {
    let input = Input::take();
    let Some((e, [beta])) = elasticity(&input) else {
        return -1;
    };
    let Some(d) = KirchhoffRayleigh::new(e, *beta) else {
        return -1;
    };
    DAMPINGS.with_borrow_mut(|list| {
        if list.len() >= MAX_DAMPINGS {
            return -1;
        }
        list.push(d);
        (list.len() - 1) as i32
    })
}

/// Remove every Rayleigh damping.
#[no_mangle]
pub extern "C" fn kirchhoff_rayleigh_clear() {
    DAMPINGS.with_borrow_mut(Vec::clear);
}

fn rayleigh_op(d: &mut KirchhoffRayleigh, op: u32, a: &[f64]) -> Option<Vec<f64>> {
    match op {
        0..=2 => {
            let (zi, zs, angle, de, dk) = layer_args(a)?;
            match op {
                0 => d.compute_stress(de, dk, zi, zs, angle).map(pair),
                1 => d.compute_damping_matrix(de, dk, zi, zs, angle).map(flat),
                _ => d.finite_difference_damping(de, dk, zi, zs, angle).map(flat),
            }
        }
        3 if a.is_empty() => Some(vec![d.beta()]),
        4 if a.len() == 1 => d.set_beta(a[0]).map(|_| vec![1.]),
        5 if a.len() == 1 => {
            d.set_compiled_quirks(a[0] != 0.);
            Some(vec![1.])
        }
        _ => None,
    }
}

/// Operation `op` of damping `handle` with the arguments in `mesh_values`: 0 `ComputeStress`, 1
/// `ComputeDampingMatrix`, 2 the base forward difference matrix (each of `[z_inf, z_sup, angle, deps, dkur]`), 3
/// `GetBeta`, 4 `SetBeta`, 5 the compiled quirks. A refused call (0) leaves the damping unchanged.
#[no_mangle]
pub extern "C" fn kirchhoff_rayleigh_op(handle: u32, op: u32) -> usize {
    let input = Input::take();
    DAMPINGS.with_borrow_mut(|list| {
        let Some(d) = list.get_mut(handle as usize) else {
            return 0;
        };
        let mut trial = *d;
        let Some(out) = rayleigh_op(&mut trial, op, &input) else {
            return 0;
        };
        let count = input.publish_within(out, 36);
        if count > 0 {
            *d = trial;
        }
        count
    })
}
