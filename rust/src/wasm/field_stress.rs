//! WebAssembly access to `crate::field::stress`, the stress materials of
//! ChMaterial3DStress and its subclasses.
//!
//! A material is a list of numbers: `[1 or 2, E, ν, density]` for St Venant
//! or Neo-Hookean, `[3, κ, n, μ₀, α₀, …]` for Ogden, `[4 or 5, ζ, μ]` for
//! the linear or Newtonian viscous law, `[6, A…, B…]` for two materials
//! in parallel and `[7, E, ν, density, yield strain]` for the von Mises
//! material with point data (its stress alone starts from an empty
//! history).
use super::geometry::{DATA, INPUT};
use crate::constrained_hht::ImplicitSettings;
use crate::field::deformation::{internal_loads, krm, FieldElement};
use crate::field::model::{
    DeformationModel, FacePressure, NewtonReport, MAX_NEWTON_ITERATIONS, MAX_PRESSURES,
};
use crate::field::stress::{
    Elastic, Ogden, StressMaterial, Viscous, VonMisesPlastic, MAX_OGDEN_TERMS, MAX_PARALLEL_DEPTH,
};
use crate::math::Vec3;
use crate::truss::{StaticAnalysis, StaticTolerance};

/// Largest accepted input, in f64 values: the material list, F, a flag and l.
pub const MAX_VALUES: usize = 4096;

pub(super) fn parse(
    values: &mut &[f64],
    depth: usize,
    compiled_quirks: bool,
) -> Option<StressMaterial> {
    let (&code, rest) = values.split_first()?;
    *values = rest;
    let mut take = |n: usize| -> Option<&[f64]> {
        let (head, tail) = values.split_at_checked(n)?;
        *values = tail;
        Some(head)
    };
    Some(match code {
        1. | 2. => {
            let p = take(3)?;
            let e = Elastic::with_quirks(p[0], p[1], p[2], compiled_quirks).ok()?;
            if code == 1. {
                StressMaterial::StVenant(e)
            } else {
                StressMaterial::NeoHookean(e)
            }
        }
        3. => {
            let p = take(2)?;
            let (kappa, n) = (p[0], p[1]);
            if !(n >= 0. && n <= MAX_OGDEN_TERMS as f64 && n.fract() == 0.) {
                return None;
            }
            let pairs: Vec<_> = take(2 * n as usize)?
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| (c[0], c[1]))
                .collect();
            StressMaterial::Ogden(Ogden::new(&pairs, kappa).ok()?)
        }
        4. | 5. => {
            let p = take(2)?;
            let v = Viscous::new(p[0], p[1]).ok()?;
            if code == 4. {
                StressMaterial::ViscoLinear(v)
            } else {
                StressMaterial::ViscoNewton(v)
            }
        }
        6. if depth < MAX_PARALLEL_DEPTH => {
            let a = parse(values, depth + 1, compiled_quirks)?;
            let b = parse(values, depth + 1, compiled_quirks)?;
            StressMaterial::parallel(a, b).ok()?
        }
        7. => {
            let p = take(5)?;
            let e = Elastic::new(p[0], p[1], p[2]).ok()?;
            if p[4] != 0. && p[4] != 1. {
                return None;
            }
            let law = VonMisesPlastic::new(e, p[3]).ok()?;
            StressMaterial::Plastic(law.with_elastic_tangent(p[4] == 1.))
        }
        _ => return None,
    })
}

fn matrix(v: &[f64]) -> [[f64; 3]; 3] {
    std::array::from_fn(|i| std::array::from_fn(|j| v[3 * i + j]))
}

/// Input: material, F row-major (9), then 1 and l row-major (9) or 0.
/// Output (117 values): S (6), C (36), D (36), the forward-difference
/// tangent of ChMaterial3DHyperelastic (36, NaN when not hyperelastic), the
/// energy density (NaN when not hyperelastic), the velocity-gradient flag and
/// the density. Zero means the call was rejected.
#[no_mangle]
pub extern "C" fn field_stress_evaluate(compiled_quirks: bool) -> usize {
    let Some(out) = INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        if !rest.is_empty() || chunks.len() > MAX_VALUES {
            return None;
        }
        let values: Vec<f64> = chunks.iter().map(|c| f64::from_le_bytes(*c)).collect();
        let mut cursor = values.as_slice();
        let material = parse(&mut cursor, 0, compiled_quirks)?;
        let (f, rest) = cursor.split_at_checked(9)?;
        let (&flag, rest) = rest.split_first()?;
        let l = match (flag, rest.len()) {
            (0., 0) => None,
            (1., 9) => Some(matrix(rest)),
            _ => return None,
        };
        let f = matrix(f);
        let s = material.stress(&f, l.as_ref()).ok()?;
        let (c, d) = material.tangent(&f, l.as_ref()).ok()?;
        let cg: [[f64; 3]; 3] = std::array::from_fn(|i| {
            std::array::from_fn(|j| f[0][i] * f[0][j] + f[1][i] * f[1][j] + f[2][i] * f[2][j])
        });
        let n = material
            .difference_tangent(&cg)
            .unwrap_or([[f64::NAN; 6]; 6]);
        let energy = material.energy(&f).unwrap_or(f64::NAN);
        let mut out = Vec::with_capacity(117);
        out.extend(s);
        out.extend(c.iter().chain(&d).chain(&n).flatten());
        out.extend([
            energy,
            f64::from(u8::from(material.needs_velocity_gradient())),
            material.density(),
        ]);
        Some(out)
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(out);
        data.len()
    })
}

/// G, λ, K, the P-wave modulus and the density of an isotropic elastic
/// material (5 values), then ν and λ after setting the shear modulus
/// `shear` when it is positive (2 more values). Zero means rejected.
#[no_mangle]
pub extern "C" fn field_elastic_moduli(
    young: f64,
    poisson: f64,
    density: f64,
    shear: f64,
    compiled_quirks: bool,
) -> usize {
    let Ok(mut e) = Elastic::with_quirks(young, poisson, density, compiled_quirks) else {
        return 0;
    };
    let mut out = vec![
        e.shear_modulus(),
        e.lame_first(),
        e.bulk_modulus(),
        e.p_wave_modulus(compiled_quirks),
        e.density(),
    ];
    if shear > 0. {
        if e.set_shear_modulus(shear).is_err() {
            return 0;
        }
        out.extend([e.poisson_ratio(), e.lame_first()]);
    }
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(out);
        data.len()
    })
}

// The getters of one material and its parts, in preorder.
fn properties(m: &StressMaterial, out: &mut Vec<f64>) {
    let code = match m {
        StressMaterial::StVenant(_) => 1.,
        StressMaterial::NeoHookean(_) => 2.,
        StressMaterial::Ogden(_) => 3.,
        StressMaterial::ViscoLinear(_) => 4.,
        StressMaterial::ViscoNewton(_) => 5.,
        StressMaterial::Parallel(..) => 6.,
        StressMaterial::Plastic(_) => 7.,
    };
    let nan = f64::NAN;
    let (young, poisson, shear, alpha, beta) = m.elastic().map_or((nan, nan, nan, nan, nan), |e| {
        let (alpha, beta) = e.rayleigh();
        (
            e.young_modulus(),
            e.poisson_ratio(),
            e.shear_modulus(),
            alpha,
            beta,
        )
    });
    let (volumetric, deviatoric) = m
        .viscous()
        .map_or((nan, nan), |v| (v.volumetric, v.deviatoric));
    out.extend([
        code,
        young,
        poisson,
        shear,
        m.density(),
        alpha,
        beta,
        volumetric,
        deviatoric,
    ]);
    if let (Some(a), Some(b)) = (m.material_a(), m.material_b()) {
        properties(a, out);
        properties(b, out);
    }
}

/// The getters of a material (as above) after its setters, in this order:
/// `young` calls SetYoungModulus, `shear` SetShearModulus, `alpha` and
/// `beta` SetRayleighDampingAlpha and SetRayleighDampingBeta and `density`
/// SetDensity on the material itself; NaN skips a setter.
/// Output, 9 values per material in preorder (a parallel
/// material, then its A and its B): the kind code, E, ν, G (Pa), the
/// density (kg/m³), α (1/s), β (s), the volumetric and the deviatoric
/// damping (Pa s), NaN where the class has no such getter. Zero means
/// rejected: a bad material, an elastic setter on a material without an
/// elastic part, or a rejected value.
#[no_mangle]
pub extern "C" fn field_stress_properties(
    young: f64,
    shear: f64,
    alpha: f64,
    beta: f64,
    density: f64,
    compiled_quirks: bool,
) -> usize {
    let Some(out) = INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        if !rest.is_empty() || chunks.len() > MAX_VALUES {
            return None;
        }
        let values: Vec<f64> = chunks.iter().map(|c| f64::from_le_bytes(*c)).collect();
        let mut cursor = values.as_slice();
        let mut material = parse(&mut cursor, 0, compiled_quirks)?;
        if !cursor.is_empty() {
            return None;
        }
        if !young.is_nan() {
            material.elastic_mut()?.set_young_modulus(young).ok()?;
        }
        if !shear.is_nan() {
            material.elastic_mut()?.set_shear_modulus(shear).ok()?;
        }
        if !alpha.is_nan() || !beta.is_nan() {
            let e = material.elastic_mut()?;
            let (a0, b0) = e.rayleigh();
            let pick = |v: f64, old: f64| if v.is_nan() { old } else { v };
            e.set_rayleigh(pick(alpha, a0), pick(beta, b0)).ok()?;
        }
        if !density.is_nan() {
            material.set_density(density).ok()?;
        }
        let mut out = Vec::new();
        properties(&material, &mut out);
        Some(out)
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(out);
        data.len()
    })
}

/// SetAsEquivalentNeoHookean: μ₀, μ₁, α₀, α₁ and κ. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_ogden_equivalent(young: f64, poisson: f64) -> usize {
    let Ok(o) = Ogden::equivalent_neo_hookean(young, poisson) else {
        return 0;
    };
    let c: Vec<_> = o.coefficients().collect();
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([c[0].0, c[1].0, c[0].1, c[1].1, o.kappa()]);
        data.len()
    })
}

/// ChFEModelDeformation on one element. Input: the node count (4 for
/// Tetrahedron4, 8 for Hexahedron8), reference positions, positions and
/// velocities (3n values each), then a material as above. `order` 0 uses
/// the default quadrature. Output: the internal loads (3n) and
/// k K + r R + m M row-major ((3n)²). Zero means rejected.
#[no_mangle]
pub extern "C" fn field_deformation_element(
    k: f64,
    r: f64,
    m: f64,
    order: usize,
    compiled_quirks: bool,
) -> usize {
    let Some(out) = INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        if !rest.is_empty() || chunks.len() > MAX_VALUES {
            return None;
        }
        let values: Vec<f64> = chunks.iter().map(|c| f64::from_le_bytes(*c)).collect();
        let (&count, rest) = values.split_first()?;
        let n = match count {
            4. => 4,
            8. => 8,
            _ => return None,
        };
        let (vectors, mut cursor) = rest.split_at_checked(9 * n)?;
        let material = parse(&mut cursor, 0, compiled_quirks)?;
        if !cursor.is_empty() {
            return None;
        }
        let points: Vec<Vec3> = vectors
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| Vec3::new(c[0], c[1], c[2]))
            .collect();
        let (reference, state) = points.split_at(n);
        let (x, v) = state.split_at(n);
        let element = if n == 4 {
            FieldElement::Tetrahedron4(std::array::from_fn(|i| reference[i]))
        } else {
            FieldElement::Hexahedron8(std::array::from_fn(|i| reference[i]))
        };
        let order = (order != 0).then_some(order);
        let mut out = internal_loads(&element, &material, x, v, order).ok()?;
        out.extend(krm(&element, &material, x, v, k, r, m, order).ok()?);
        Some(out)
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(out);
        data.len()
    })
}

/// Largest model input, in f64 values (8 MiB).
pub const MAX_MODEL_VALUES: usize = 1 << 20;
/// Most nodes and elements of one model through WebAssembly; with the
/// factor limit of `field::model` one call peaks at 58 MiB in the largest
/// accepted model measured (rust/tests/field_memory.mjs).
pub const MAX_MODEL_NODES: usize = 2000;
/// Largest model output, in f64 values (8 MiB).
pub const MAX_MODEL_OUTPUT: usize = 1 << 20;

pub(super) fn count(v: f64, limit: usize) -> Option<usize> {
    (v >= 0. && v.fract() == 0. && v <= limit as f64).then_some(v as usize)
}

// The node count n, n records of `width` values, the element count, per
// element 4 or 8 and its node indices, then with `orders` its quadrature
// order (0 keeps the default; 0 for every element without `orders`).
pub(super) type Mesh<'a> = (&'a [f64], Vec<(Vec<usize>, usize)>, &'a [f64]);

pub(super) fn mesh(values: &[f64], width: usize, orders: bool) -> Option<(usize, Mesh<'_>)> {
    let (&n, rest) = values.split_first()?;
    let n = count(n, MAX_MODEL_NODES)?;
    let (nodes, rest) = rest.split_at_checked(width * n)?;
    let (&e, mut rest) = rest.split_first()?;
    let e = count(e, MAX_MODEL_NODES)?;
    let mut elements = Vec::with_capacity(e);
    for _ in 0..e {
        let (&kind, tail) = rest.split_first()?;
        let size = match kind {
            4. => 4,
            8. => 8,
            _ => return None,
        };
        let (ids, tail) = tail.split_at_checked(size)?;
        let ids = ids
            .iter()
            .map(|&v| count(v, n.checked_sub(1)?))
            .collect::<Option<Vec<_>>>()?;
        let (order, tail) = if orders {
            let (&order, tail) = tail.split_first()?;
            (count(order, usize::MAX)?, tail)
        } else {
            (0, tail)
        };
        elements.push((ids, order));
        rest = tail;
    }
    Some((n, (nodes, elements, rest)))
}

// Optional tail after the stress material of both displacement-field models.
// Each record is [element, face, pressure in Pa, order, historical face 3 area].
pub(super) fn pressures(values: &[f64]) -> Option<Vec<FacePressure>> {
    if values.is_empty() {
        return Some(Vec::new());
    }
    let (&n, data) = values.split_first()?;
    let (records, tail) = data.as_chunks::<5>();
    if !tail.is_empty() || records.is_empty() || count(n, MAX_PRESSURES)? != records.len() {
        return None;
    }
    records
        .iter()
        .map(|r| {
            Some(FacePressure {
                element: count(r[0], MAX_MODEL_NODES)?,
                face: count(r[1], 5)?,
                pressure: r[2],
                order: count(r[3], 10)?,
                compiled_quirks: match r[4] {
                    0. => false,
                    1. => true,
                    _ => return None,
                },
            })
        })
        .collect()
}

pub(super) fn model(values: &[f64], compiled_quirks: bool) -> Option<DeformationModel> {
    let (_, (nodes, elements, rest)) = mesh(values, 7, false)?;
    let (head, mut cursor) = rest.split_at_checked(5)?;
    let mut material = parse(&mut cursor, 0, compiled_quirks)?;
    let loads = pressures(cursor)?;
    if head[4] != 0. {
        material.set_density(head[4]).ok()?;
    }
    let mut m = DeformationModel::new(material).ok()?;
    m.set_compiled_quirks(compiled_quirks);
    for c in nodes.as_chunks::<7>().0 {
        let id = m.add_node(Vec3::new(c[0], c[1], c[2])).ok()?;
        m.set_fixed(id, c[3] != 0.).ok()?;
        m.set_load(id, Vec3::new(c[4], c[5], c[6])).ok()?;
    }
    for (ids, _) in elements {
        if ids.len() == 4 {
            m.add_tetrahedron(std::array::from_fn(|i| ids[i])).ok()?;
        } else {
            m.add_hexahedron(std::array::from_fn(|i| ids[i])).ok()?;
        }
    }
    for load in loads {
        m.add_pressure(load).ok()?;
    }
    let points = count(head[0], usize::MAX)?;
    if points != 0 {
        m.set_automatic_gravity(Some((Vec3::new(head[1], head[2], head[3]), points)))
            .ok()?;
    }
    Some(m)
}

/// ChFEModelDeformation over a mesh, solved as a ChSystem with a sparse
/// direct solver. Input: the node count n, per node the reference position,
/// a fixed flag and a nodal load (7 values); the element count, per element
/// 4 or 8 and its node indices; the gravity points (0 off), the gravity
/// vector, a density (0 keeps the density of the material) and a material
/// as above, optionally followed by the pressure count and five values
/// per load. Then `statics` DoStaticLinear solves and `steps` steps of
/// `dt` of the linearized implicit Euler method. Output per state (the
/// initial one, then after each solve): time, positions, velocities and
/// residual (3n values each). Zero means rejected or failed.
#[no_mangle]
pub extern "C" fn field_deformation_model(
    statics: usize,
    steps: usize,
    dt: f64,
    compiled_quirks: bool,
) -> usize {
    let Some(out) = INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        if !rest.is_empty() || chunks.len() > MAX_MODEL_VALUES {
            return None;
        }
        let values: Vec<f64> = chunks.iter().map(|c| f64::from_le_bytes(*c)).collect();
        let mut m = model(&values, compiled_quirks)?;
        let states = statics.checked_add(steps)?.checked_add(1)?;
        let width = 1 + 9 * m.node_count();
        if states.checked_mul(width)? > MAX_MODEL_OUTPUT
            || !within_work(states - 1, 3 * m.node_count())
            || (steps > 0 && !(dt.is_finite() && dt > 0.))
        {
            return None;
        }
        let mut out = Vec::with_capacity(states * width);
        let mut record = |m: &DeformationModel| -> Option<()> {
            out.push(m.time());
            for list in [m.positions(), m.velocities(), &m.residual().ok()?] {
                out.extend(list.iter().flat_map(|p| [p.x, p.y, p.z]));
            }
            Some(())
        };
        record(&m)?;
        for _ in 0..statics {
            m.solve_static_linear().ok()?;
            record(&m)?;
        }
        for _ in 0..steps {
            m.step_euler_implicit_linearized(dt).ok()?;
            record(&m)?;
        }
        Some(out)
    }) else {
        return 0;
    };
    // Move the states: a copy would hold the output twice.
    DATA.with_borrow_mut(|data| {
        *data = out;
        data.len()
    })
}

/// Most operations of one [field_deformation_newton] call.
pub const MAX_NEWTON_OPERATIONS: usize = 1_000;
/// Most Newton iterations summed over the operations of one call.
pub const MAX_NEWTON_TOTAL: usize = 10_000;
/// Most linear solves times the square of the unknowns (temperatures and
/// links of a thermal model, three per node of a deformation model, four
/// per node of a thermo-deformation model) of one call: each solve
/// assembles and factors the system of every unknown, so a deformation
/// model of 2,000 nodes takes at most 16 solves, one of 13 nodes the
/// 10,000 iterations of [MAX_NEWTON_TOTAL].
pub const MAX_NEWTON_WORK: usize = 600_000_000;

pub(super) fn within_work(solves: usize, unknowns: usize) -> bool {
    solves
        .checked_mul(unknowns.max(1))
        .and_then(|w| w.checked_mul(unknowns.max(1)))
        .is_some_and(|w| w <= MAX_NEWTON_WORK)
}

/// ChFEModelDeformation over a mesh, solved by the Newton loops of a
/// ChSystem. Input: `operations` records of 8 values, then the model as for
/// [field_deformation_model]. A record is [kind, max iterations, tolerance,
/// dt, node, force x, y, z]: the force (N) replaces the nodal load of the
/// node first (node −1 changes nothing); kind 1 is DoStaticNonlinear with
/// the correction test (tolerance unused), 2 ChStaticNonLinearAnalysis with
/// the residual tolerance in N, 3 a step of ChTimestepperEulerImplicit of
/// `dt` with abstolS = tolerance in N s, 4 the same refusing a step that
/// does not converge, 5 DoStaticLinear and 6 a step of
/// ChTimestepperEulerImplicitLinearized of `dt` (both report one converged
/// iteration). Output per state (the initial one, then after each
/// operation): time, iterations, converged (1 or 0), positions, velocities
/// and residual (3n values each), then the committed point data of each
/// element in order (none without a plastic material). Zero means rejected
/// or failed.
#[no_mangle]
pub extern "C" fn field_deformation_newton(operations: usize, compiled_quirks: bool) -> usize {
    let Some(out) = INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        if !rest.is_empty() || chunks.len() > MAX_MODEL_VALUES || operations > MAX_NEWTON_OPERATIONS
        {
            return None;
        }
        let values: Vec<f64> = chunks.iter().map(|c| f64::from_le_bytes(*c)).collect();
        let (records, values) = values.split_at_checked(8 * operations)?;
        let records = records.as_chunks::<8>().0;
        let mut total = 0usize;
        for r in records {
            let ok = (1. ..=6.).contains(&r[0])
                && r[0].fract() == 0.
                && r[1] >= 0.
                && r[1] <= MAX_NEWTON_ITERATIONS as f64
                && r[1].fract() == 0.;
            if !ok {
                return None;
            }
            total += r[1] as usize;
        }
        if total > MAX_NEWTON_TOTAL {
            return None;
        }
        let mut m = model(values, compiled_quirks)?;
        if !within_work(total, 3 * m.node_count()) {
            return None;
        }
        let points: usize = (0..m.element_count())
            .map(|e| m.point_data(e).map_or(0, <[f64]>::len))
            .sum();
        let width = 3 + 9 * m.node_count() + points;
        if operations.saturating_add(1).checked_mul(width)? > MAX_MODEL_OUTPUT {
            return None;
        }
        let mut out = Vec::with_capacity(operations.saturating_add(1) * width);
        let mut record = |m: &DeformationModel, iterations: usize, converged: bool| -> Option<()> {
            out.extend([m.time(), iterations as f64, f64::from(u8::from(converged))]);
            for list in [m.positions(), m.velocities(), &m.residual().ok()?] {
                out.extend(list.iter().flat_map(|p| [p.x, p.y, p.z]));
            }
            for e in 0..m.element_count() {
                out.extend_from_slice(m.point_data(e)?);
            }
            Some(())
        };
        record(&m, 0, false)?;
        for r in records {
            if r[4] != -1. {
                if !(r[4] >= 0. && r[4].fract() == 0.) {
                    return None;
                }
                m.set_load(r[4] as usize, Vec3::new(r[5], r[6], r[7]))
                    .ok()?;
            }
            let max_iterations = r[1] as usize;
            let one = NewtonReport {
                iterations: 1,
                converged: true,
            };
            let report = match r[0] {
                1. | 2. => m
                    .solve_static(StaticAnalysis::Nonlinear {
                        max_iterations,
                        tolerance: if r[0] == 1. {
                            StaticTolerance::default()
                        } else {
                            StaticTolerance::Residual(r[2])
                        },
                    })
                    .ok()?,
                5. => {
                    m.solve_static_linear().ok()?;
                    one
                }
                6. => {
                    m.step_euler_implicit_linearized(r[3]).ok()?;
                    one
                }
                _ => {
                    let settings = ImplicitSettings {
                        max_iterations,
                        state_tolerance: r[2],
                        accept_terminated: r[0] == 3.,
                        ..ImplicitSettings::default()
                    };
                    m.step_euler_implicit(r[3], settings).ok()?
                }
            };
            record(&m, report.iterations, report.converged)?;
        }
        Some(out)
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        *data = out;
        data.len()
    })
}
