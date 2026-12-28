//! WebAssembly access to `crate::field::heat`: thermal materials, the older
//! scalar continua and the heat loaders on tetrahedra.
use super::field_stress::{
    count, mesh, parse, pressures, within_work, MAX_MODEL_NODES, MAX_MODEL_OUTPUT,
    MAX_MODEL_VALUES, MAX_NEWTON_TOTAL,
};
use super::geometry::{DATA, INPUT};
use crate::constrained_hht::ImplicitSettings;
use crate::field::builder::{Cells, Face, ModelSurface, VolumeBox, MAX_SURFACE_FACES};
use crate::field::deformation::FieldElement;
use crate::field::face::FieldFace;
use crate::field::heat::ThermoelasticMaterial;
use crate::field::heat::{
    face_load, hexa_face_normal, tetra_face_normal, volume_source, Continuum, HeatLoad,
    ThermalMaterial, MAX_CURVE_POINTS,
};
use crate::field::model::{MAX_NEWTON_ITERATIONS, MAX_NODES};
use crate::field::thermal_model::{
    ElementLoad, TemperatureLink, ThermalModel, ThermoDeformationModel, MAX_LINKS,
};
use crate::math::{Frame, Quat, Vec3};

pub(super) fn publish(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

// Reads the input as f64 values when it holds at most `limit` of them.
pub(super) fn values(limit: usize) -> Option<Vec<f64>> {
    INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        (rest.is_empty() && chunks.len() <= limit)
            .then(|| chunks.iter().map(|c| f64::from_le_bytes(*c)).collect())
    })
}

enum Property {
    Constant(f64),
    Table(Vec<(f64, f64)>),
}

fn property(cursor: &mut &[f64]) -> Option<Property> {
    let (&n, rest) = cursor.split_first()?;
    if !(n >= 0. && n <= MAX_CURVE_POINTS as f64 && n.fract() == 0.) {
        return None;
    }
    let size = if n == 0. { 1 } else { 2 * n as usize };
    let (head, tail) = rest.split_at_checked(size)?;
    *cursor = tail;
    Some(if n == 0. {
        Property::Constant(head[0])
    } else {
        Property::Table(
            head.as_chunks::<2>()
                .0
                .iter()
                .map(|p| (p[0], p[1]))
                .collect(),
        )
    })
}

// Density, conductivity and specific heat, each property as `0, value` or
// `n, (T, value) × n` with n ≤ 1024.
fn thermal_material(cursor: &mut &[f64]) -> Option<ThermalMaterial> {
    let (&density, rest) = cursor.split_first()?;
    *cursor = rest;
    let (k, c) = (property(cursor)?, property(cursor)?);
    match (k, c) {
        (Property::Constant(k), Property::Constant(c)) => {
            ThermalMaterial::linear(k, c, density).ok()
        }
        (k, c) => {
            let table = |p: Property| match p {
                Property::Constant(v) => vec![(0., v)],
                Property::Table(t) => t,
            };
            ThermalMaterial::nonlinear(&table(k), &table(c), density).ok()
        }
    }
}

/// Input: density, then conductivity and specific heat, each as `0, value`
/// or `n, (T, value) × n` with n ≤ 1024. Output (13 values): q, the
/// tangent row-major and ρ c(T). Zero means rejected.
#[no_mangle]
pub extern "C" fn field_thermal_evaluate(temperature: f64, gx: f64, gy: f64, gz: f64) -> usize {
    let Some(material) = values(1 + 2 * (1 + 2 * MAX_CURVE_POINTS)).and_then(|v| {
        let mut cursor = v.as_slice();
        let m = thermal_material(&mut cursor)?;
        cursor.is_empty().then_some(m)
    }) else {
        return 0;
    };
    let Ok(q) = material.heat_flux(Vec3::new(gx, gy, gz), temperature) else {
        return 0;
    };
    let tangent = material.tangent(temperature);
    publish(
        [q.x, q.y, q.z]
            .into_iter()
            .chain(tangent.into_iter().flatten())
            .chain([material.dt_multiplier(temperature)]),
    )
}

/// Kind 1: ChContinuumPoisson3D with density `a`; 2: ChContinuumThermal
/// with k = `a`, c = `b`, ρ = `c`; 3: ChContinuumElectrostatics with the
/// relative permittivity `a`. Output (11): matrix row-major, Z, density.
#[no_mangle]
pub extern "C" fn field_continuum(kind: u32, a: f64, b: f64, c: f64) -> usize {
    let continuum = match kind {
        1 => {
            let mut p = Continuum::poisson();
            p.set_density(a).ok().map(|_| p)
        }
        2 => ThermalMaterial::linear(a, b, c)
            .ok()
            .map(Continuum::Thermal),
        3 => Continuum::electrostatics_relative(a).ok(),
        4 => Continuum::electrostatics(a).ok(),
        _ => None,
    };
    let Some(continuum) = continuum else {
        return 0;
    };
    publish(continuum.matrix().into_iter().flatten().chain([
        continuum.dt_multiplier(),
        continuum.density(),
        continuum.constant(),
        continuum.specific_heat(),
    ]))
}

fn heat_load(kind: f64, a: f64, b: f64) -> Option<HeatLoad> {
    Some(match kind {
        1. => HeatLoad::Flux(a),
        2. => HeatLoad::Convection {
            coefficient: a,
            fluid: b,
        },
        3. => HeatLoad::Radiation {
            emissivity: a,
            environment: b,
        },
        _ => return None,
    })
}

/// The getters of the thermal classes after their setters.
///
/// Kind 1, ChMaterial3DThermalLinear or ChMaterial3DThermalNonlinear: the
/// input as for [field_thermal_evaluate]; output GetThermalConductivity
/// and GetSpecificHeatCapacity at the temperature `a` (K), then the
/// density.
///
/// Kind 2, a heat loader made with SetSurfaceHeatFlux (`b` = 1, flux `c`),
/// SetSurfaceConvectionCoeff and SetFluidTemperature (`b` = 2, `c` and
/// `d`), SetSurfaceEmissivity and SetEnvironmentTemperature (`b` = 3, `c`
/// and `d`) or SetVolumeHeatFlux (`b` = 4, `c`), and as constructed with
/// `a` = 1, which ignores `c` and `d`. Output: GetSurfaceHeatFlux,
/// GetSurfaceConvectionCoeff, GetFluidTemperature, GetSurfaceEmissivity,
/// GetEnvironmentTemperature and GetVolumeHeatFlux, NaN for the getters of
/// the other loaders.
///
/// Kind 3, ChMaterial3DThermalStress: input a stress material, then the
/// thermal material as for kind 1; SetThermalExpansionCoefficient(`a`),
/// SetRestTemperature(`b`) and SetDensity(`c`), NaN skipping a setter.
/// Output: the expansion coefficient (1/K), the rest temperature (K), the
/// densities of the material, its stress part and its thermal part, and
/// IsSpatialVelocityGradientNeeded (0 or 1).
///
/// Zero means rejected.
#[no_mangle]
pub extern "C" fn field_heat_properties(kind: u32, a: f64, b: f64, c: f64, d: f64) -> usize {
    let limit = super::field_stress::MAX_VALUES + 1 + 2 * (1 + 2 * MAX_CURVE_POINTS);
    match kind {
        1 => {
            let Some(m) = values(limit).and_then(|v| {
                let mut cursor = v.as_slice();
                let m = thermal_material(&mut cursor)?;
                cursor.is_empty().then_some(m)
            }) else {
                return 0;
            };
            if !a.is_finite() {
                return 0;
            }
            publish([m.conductivity(a), m.specific_heat(a), m.density()])
        }
        2 => {
            let defaults = a == 1.;
            let load = match b {
                4. => {
                    let source = if defaults { 0. } else { c };
                    if !source.is_finite() {
                        return 0;
                    }
                    let load = ElementLoad::Volume {
                        element: 0,
                        source,
                        order: 1,
                        compiled_quirks: false,
                    };
                    return publish(
                        [f64::NAN; 5]
                            .into_iter()
                            .chain([load.volume_heat_flux().unwrap_or(f64::NAN)]),
                    );
                }
                1. if defaults => HeatLoad::DEFAULT_FLUX,
                2. if defaults => HeatLoad::DEFAULT_CONVECTION,
                3. if defaults => HeatLoad::DEFAULT_RADIATION,
                _ => match heat_load(b, c, d).map(HeatLoad::checked) {
                    Some(Ok(load)) => load,
                    _ => return 0,
                },
            };
            let get = |v: Option<f64>| v.unwrap_or(f64::NAN);
            publish([
                get(load.surface_heat_flux()),
                get(load.surface_convection_coeff()),
                get(load.fluid_temperature()),
                get(load.surface_emissivity()),
                get(load.environment_temperature()),
                f64::NAN,
            ])
        }
        3 => {
            let Some(mut m) = values(limit).and_then(|v| {
                let mut cursor = v.as_slice();
                let stress = parse(&mut cursor, 0, false)?;
                let thermal = thermal_material(&mut cursor)?;
                cursor
                    .is_empty()
                    .then(|| ThermoelasticMaterial::new(stress, thermal))
            }) else {
                return 0;
            };
            let mut next = m.clone();
            let ok = (a.is_nan() || next.set_expansion(a).is_ok())
                && (b.is_nan() || next.set_rest_temperature(b).is_ok())
                && (c.is_nan() || next.set_density(c).is_ok());
            if !ok {
                return 0;
            }
            m = next;
            publish([
                m.expansion(),
                m.rest_temperature(),
                m.density(),
                m.stress.density(),
                m.thermal.density(),
                f64::from(u8::from(m.stress.needs_velocity_gradient())),
            ])
        }
        _ => 0,
    }
}

// A tetrahedron (12 values) or a hexahedron (24 values).
fn element(nodes: &[f64]) -> Option<FieldElement> {
    let p = |i: usize| Vec3::new(nodes[3 * i], nodes[3 * i + 1], nodes[3 * i + 2]);
    match nodes.len() {
        12 => Some(FieldElement::Tetrahedron4(std::array::from_fn(p))),
        24 => Some(FieldElement::Hexahedron8(std::array::from_fn(p))),
        _ => None,
    }
}

/// Input: four or eight reference nodes. Output: face-local element node IDs
/// followed by their pressure forces in xyz order. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_face_pressure(
    face: usize,
    pressure: f64,
    order: usize,
    compiled_quirks: bool,
) -> usize {
    let Some(f) = values(24).and_then(|v| FieldFace::new(element(&v)?, face)) else {
        return 0;
    };
    let Ok(q) = f.pressure_load(pressure, order, compiled_quirks) else {
        return 0;
    };
    publish(
        f.node_indices()
            .into_iter()
            .map(|i| i as f64)
            .chain(q.into_iter().flat_map(|v| [v.x, v.y, v.z])),
    )
}

/// Input: the four tetrahedron nodes (12 values) and their temperatures
/// (4), or the eight hexahedron nodes (24) and theirs (8). Load kind 1 flux
/// `a`; 2 convection with h = `a` and fluid temperature `b`; 3 radiation
/// with emissivity `a` and environment temperature `b`. Output: heat into
/// the three or four face nodes, in the order of the face, then the face
/// normal (at (1/4, 1/4) of a triangle, at the centre of a quadrilateral).
/// Zero means rejected.
#[no_mangle]
pub extern "C" fn field_heat_face_load(
    kind: u32,
    face: usize,
    order: usize,
    a: f64,
    b: f64,
    compiled_quirks: bool,
) -> usize {
    let Some(v) = values(32).filter(|v| v.len() == 16 || v.len() == 32) else {
        return 0;
    };
    let Some(load) = heat_load(f64::from(kind), a, b) else {
        return 0;
    };
    let (nodes, temperatures) = v.split_at(v.len() / 4 * 3);
    let Some(e) = element(nodes) else {
        return 0;
    };
    let normal = match &e {
        FieldElement::Tetrahedron4(x) => tetra_face_normal(x, face),
        FieldElement::Hexahedron8(x) => hexa_face_normal(x, face, 0., 0.),
    };
    let (Ok(q), Ok(n)) = (
        face_load(&e, temperatures, face, load, order, compiled_quirks),
        normal,
    ) else {
        return 0;
    };
    publish(q.into_iter().map(|(_, w)| w).chain([n.x, n.y, n.z]))
}

/// Input: the four tetrahedron nodes (12 values) or the eight hexahedron
/// nodes (24). Output: heat into the nodes. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_heat_volume_source(source: f64, order: usize) -> usize {
    let Some(e) = values(24).as_deref().and_then(element) else {
        return 0;
    };
    match volume_source(&e, source, order) {
        Ok(q) => publish(q),
        Err(_) => 0,
    }
}

// The load count and per load [kind (1 flux, 2 convection, 3 radiation,
// 4 volume source), element, face, a, b, order, compiled quirks (0 or 1)].
fn element_loads(cursor: &mut &[f64]) -> Option<Vec<ElementLoad>> {
    use crate::field::thermal_model::MAX_ELEMENT_LOADS;
    let (&count_value, rest) = cursor.split_first()?;
    let n = count(count_value, MAX_ELEMENT_LOADS)?;
    let (records, rest) = rest.split_at_checked(7 * n)?;
    *cursor = rest;
    records
        .as_chunks::<7>()
        .0
        .iter()
        .map(|r| {
            let element = count(r[1], usize::MAX)?;
            let order = count(r[5], usize::MAX)?;
            let compiled_quirks = match r[6] {
                0. => false,
                1. => true,
                _ => return None,
            };
            Some(if r[0] == 4. {
                ElementLoad::Volume {
                    element,
                    source: r[3],
                    order,
                    compiled_quirks,
                }
            } else {
                ElementLoad::Face {
                    element,
                    face: count(r[2], usize::MAX)?,
                    load: heat_load(r[0], r[3], r[4])?,
                    order,
                    compiled_quirks,
                }
            })
        })
        .collect()
}

pub(super) fn settings(
    max_iterations: usize,
    tolerance: f64,
    accept_terminated: bool,
) -> ImplicitSettings {
    ImplicitSettings {
        max_iterations,
        state_tolerance: tolerance,
        accept_terminated,
        ..ImplicitSettings::default()
    }
}

// Steps and iterations within the limits of one call.
pub(super) fn budget(steps: usize, max_iterations: usize) -> bool {
    (1..=MAX_NEWTON_ITERATIONS).contains(&max_iterations)
        && steps
            .checked_mul(max_iterations)
            .is_some_and(|t| t <= MAX_NEWTON_TOTAL)
}

/// ChFEModelThermal over a mesh of field elements, advanced by `steps`
/// steps of `dt` of ChTimestepperEulerImplicit with at most
/// `max_iterations` Newton iterations and abstolS `tolerance` (J).
/// Input: the node count n, per node the reference position, the
/// temperature, a fixed flag and a nodal heat in W (6 values); the element
/// count, per element 4 or 8, the node indices and the quadrature order (0
/// keeps the default); the element load count and per load 7 values: kind
/// (1 flux, 2 convection, 3 radiation, 4 volume source), element, face, a,
/// b (as for [field_heat_face_load]; a is the source in W/m³ for kind 4),
/// order and compiled quirks (0 or 1); the thermal material as for
/// [field_thermal_evaluate]. Output per state (the initial one, then after
/// each step): time, iterations, converged (1 or 0), temperatures and heat
/// residual (n values each). Zero means rejected or failed.
#[no_mangle]
pub extern "C" fn field_thermal_model(
    steps: usize,
    dt: f64,
    max_iterations: usize,
    tolerance: f64,
    accept_terminated: bool,
) -> usize {
    thermal_model(
        steps,
        dt,
        max_iterations,
        tolerance,
        accept_terminated,
        false,
    )
}

/// ChLinkField and ChLinkFieldField on the model of [field_thermal_model].
/// Input: that of [field_thermal_model], then the link count and per link
/// 5 values: kind (1 node, 2 pair), node a, node b (unused for kind 1),
/// offset in K and rate in K/s of the ramp. Output per state: that of
/// [field_thermal_model], then per link the multiplier (W), the violation
/// and the violation of the class (K). Zero means rejected or failed.
#[no_mangle]
pub extern "C" fn field_thermal_links(
    steps: usize,
    dt: f64,
    max_iterations: usize,
    tolerance: f64,
    accept_terminated: bool,
) -> usize {
    thermal_model(
        steps,
        dt,
        max_iterations,
        tolerance,
        accept_terminated,
        true,
    )
}

fn thermal_model(
    steps: usize,
    dt: f64,
    max_iterations: usize,
    tolerance: f64,
    accept_terminated: bool,
    with_links: bool,
) -> usize {
    let run = || -> Option<Vec<f64>> {
        if !budget(steps, max_iterations) {
            return None;
        }
        let v = values(MAX_MODEL_VALUES)?;
        let (n, (nodes, elements, mut rest)) = mesh(&v, 6, true)?;
        if !within_work(steps * max_iterations, n) {
            return None;
        }
        let loads = element_loads(&mut rest)?;
        let material = thermal_material(&mut rest)?;
        let links = if with_links {
            let (&k, tail) = rest.split_first()?;
            let k = count(k, MAX_LINKS)?;
            if !within_work(steps * max_iterations, n + k) {
                return None;
            }
            let (list, tail) = tail.split_at_checked(k.checked_mul(5)?)?;
            rest = tail;
            list.as_chunks::<5>()
                .0
                .iter()
                .map(|c| {
                    let node = |v: f64| count(v, n.checked_sub(1)?);
                    Some(match c[0] {
                        1. => TemperatureLink::Node {
                            node: node(c[1])?,
                            offset: c[3],
                            rate: c[4],
                        },
                        2. => TemperatureLink::Pair {
                            a: node(c[1])?,
                            b: node(c[2])?,
                            offset: c[3],
                            rate: c[4],
                        },
                        _ => return None,
                    })
                })
                .collect::<Option<Vec<_>>>()?
        } else {
            Vec::new()
        };
        let width = 3 + 2 * n + 3 * links.len();
        if !rest.is_empty() || steps.saturating_add(1).checked_mul(width)? > MAX_MODEL_OUTPUT {
            return None;
        }
        let mut m = ThermalModel::new(material);
        for c in nodes.as_chunks::<6>().0 {
            let id = m.add_node(Vec3::new(c[0], c[1], c[2]), c[3]).ok()?;
            m.set_fixed(id, c[4] != 0.).ok()?;
            m.set_load(id, c[5]).ok()?;
        }
        for (ids, order) in elements {
            let e = if ids.len() == 4 {
                m.add_tetrahedron(std::array::from_fn(|i| ids[i])).ok()?
            } else {
                m.add_hexahedron(std::array::from_fn(|i| ids[i])).ok()?
            };
            if order != 0 {
                m.set_quadrature_order(e, Some(order)).ok()?;
            }
        }
        for load in loads {
            m.add_element_load(load).ok()?;
        }
        for link in links {
            m.add_link(link).ok()?;
        }
        let mut out = Vec::with_capacity(steps.saturating_add(1) * width);
        let mut record = |m: &ThermalModel, iterations: usize, converged: bool| -> Option<()> {
            out.extend([m.time(), iterations as f64, f64::from(u8::from(converged))]);
            out.extend_from_slice(m.temperatures());
            out.extend(m.residual().ok()?);
            for l in 0..m.links().len() {
                out.extend([
                    m.link_reaction(l)?,
                    m.link_violation(l, false)?,
                    m.link_violation(l, true)?,
                ]);
            }
            Some(())
        };
        record(&m, 0, false)?;
        for _ in 0..steps {
            let r = m
                .step_euler_implicit(dt, settings(max_iterations, tolerance, accept_terminated))
                .ok()?;
            record(&m, r.iterations, r.converged)?;
        }
        Some(out)
    };
    match run() {
        // Move the states: a copy would hold the output twice.
        Some(out) => DATA.with_borrow_mut(|data| {
            *data = out;
            data.len()
        }),
        None => 0,
    }
}

pub(super) fn thermo_model(
    v: &[f64],
    iterations: usize,
    compiled_quirks: bool,
) -> Option<(usize, ThermoDeformationModel)> {
    let (n, (nodes, elements, mut rest)) = mesh(v, 10, true)?;
    // The temperature and the position solves of each iteration.
    if !within_work(iterations, 4 * n) {
        return None;
    }
    let loads = element_loads(&mut rest)?;
    let (head, mut rest) = rest.split_at_checked(7)?;
    let thermal = thermal_material(&mut rest)?;
    let stress = parse(&mut rest, 0, compiled_quirks)?;
    let pressure_loads = pressures(rest)?;
    let mut material = ThermoelasticMaterial::new(stress, thermal);
    if head[4] != 0. {
        material.set_density(head[4]).ok()?;
    }
    material.set_expansion(head[5]).ok()?;
    material.set_rest_temperature(head[6]).ok()?;
    let mut m = ThermoDeformationModel::new(&material).ok()?;
    m.set_compiled_quirks(compiled_quirks);
    for c in nodes.as_chunks::<10>().0 {
        let id = m.add_node(Vec3::new(c[0], c[1], c[2]), c[3]).ok()?;
        m.set_temperature_fixed(id, c[4] != 0.).ok()?;
        m.set_heat_load(id, c[5]).ok()?;
        m.set_fixed(id, c[6] != 0.).ok()?;
        m.set_load(id, Vec3::new(c[7], c[8], c[9])).ok()?;
    }
    for (ids, order) in elements {
        let e = if ids.len() == 4 {
            m.add_tetrahedron(std::array::from_fn(|i| ids[i])).ok()?
        } else {
            m.add_hexahedron(std::array::from_fn(|i| ids[i])).ok()?
        };
        if order != 0 {
            m.set_quadrature_order(e, Some(order)).ok()?;
        }
    }
    for load in loads {
        m.add_element_load(load).ok()?;
    }
    for load in pressure_loads {
        m.add_pressure(load).ok()?;
    }
    let points = count(head[0], usize::MAX)?;
    if points != 0 {
        m.set_automatic_gravity(Some((Vec3::new(head[1], head[2], head[3]), points)))
            .ok()?;
    }
    Some((n, m))
}

/// ChFEModelThermoDeformation over a mesh of field elements, advanced as
/// [field_thermal_model] (abstolS in mixed J and N s, as in the class).
/// Input: the node count n, per node the reference position, the
/// temperature, a temperature-fixed flag, a nodal heat in W, a
/// displacement-fixed flag and a nodal force in N (10 values); the elements
/// and the element loads as for [field_thermal_model]; the gravity points (0 off) and vector; the
/// density of the ChMaterial3DThermalStress (0 keeps the densities of the
/// parts), the expansion coefficient in 1/K and the rest temperature in K;
/// the thermal material as for [field_thermal_evaluate]; the stress
/// material as for `field_stress_evaluate`. Output: the point data length
/// of each element, then per state: time, iterations, converged,
/// temperatures and heat residual (n values each), positions, velocities
/// and residual (3n values each) and the committed point data of the
/// elements. Zero means rejected or failed.
#[no_mangle]
pub extern "C" fn field_thermo_model(
    steps: usize,
    dt: f64,
    max_iterations: usize,
    tolerance: f64,
    accept_terminated: bool,
    compiled_quirks: bool,
) -> usize {
    let run = || -> Option<Vec<f64>> {
        if !budget(steps, max_iterations) {
            return None;
        }
        let v = values(MAX_MODEL_VALUES)?;
        let (n, mut m) = thermo_model(&v, steps * max_iterations, compiled_quirks)?;
        let counts: Vec<usize> = (0..m.mechanics().element_count())
            .map(|e| m.mechanics().point_data(e).map_or(0, <[f64]>::len))
            .collect();
        let width = 3 + 11 * n + counts.iter().sum::<usize>();
        let size = steps.saturating_add(1).checked_mul(width)?;
        if size > MAX_MODEL_OUTPUT {
            return None;
        }
        let mut out = Vec::with_capacity(counts.len() + size);
        out.extend(counts.iter().map(|&c| c as f64));
        let mut record =
            |m: &ThermoDeformationModel, iterations: usize, converged: bool| -> Option<()> {
                out.extend([m.time(), iterations as f64, f64::from(u8::from(converged))]);
                out.extend_from_slice(m.heat().temperatures());
                out.extend(m.heat().residual().ok()?);
                for list in [
                    m.mechanics().positions(),
                    m.mechanics().velocities(),
                    &m.residual().ok()?,
                ] {
                    out.extend(list.iter().flat_map(|p| [p.x, p.y, p.z]));
                }
                for e in 0..counts.len() {
                    out.extend_from_slice(m.mechanics().point_data(e)?);
                }
                Some(())
            };
        record(&m, 0, false)?;
        for _ in 0..steps {
            let r = m
                .step_euler_implicit(dt, settings(max_iterations, tolerance, accept_terminated))
                .ok()?;
            record(&m, r.iterations, r.converged)?;
        }
        Some(out)
    };
    match run() {
        // Move the states: a copy would hold the output twice.
        Some(out) => DATA.with_borrow_mut(|data| {
            *data = out;
            data.len()
        }),
        None => 0,
    }
}

/// ChBuilderVolumeBox (`cells` 0) or ChBuilderVolumeBoxTetra (1). Input:
/// the layers along x, y and z, the sizes along x, y and z in m, the frame
/// position (3) and rotation quaternion w, x, y, z. Output: the node count
/// n, the positions (3n), the element count, the node indices of each
/// element (8 or 4), then for each side (x low, x high, y low, y high, z
/// low, z high) the face count and its (element, face) pairs. Zero means
/// rejected.
#[no_mangle]
pub extern "C" fn field_volume_box(cells: u32) -> usize {
    let Some(v) = values(13).filter(|v| v.len() == 13) else {
        return 0;
    };
    let cells = match cells {
        0 => Cells::Hexahedra,
        1 => Cells::Tetrahedra,
        _ => return 0,
    };
    let Some(layers) = (0..3)
        .map(|i| count(v[i], MAX_NODES))
        .collect::<Option<Vec<_>>>()
    else {
        return 0;
    };
    // A zero quaternion would normalize to the identity: refuse it.
    let rotation = Quat::new(v[9], v[10], v[11], v[12]);
    if rotation.norm().is_nan() || rotation.norm() <= 0. {
        return 0;
    }
    let frame = Frame::new(Vec3::new(v[6], v[7], v[8]), rotation);
    let Ok(b) = VolumeBox::new(
        cells,
        frame,
        [layers[0], layers[1], layers[2]],
        [v[3], v[4], v[5]],
    ) else {
        return 0;
    };
    let mut out = vec![b.nodes.len() as f64];
    out.extend(b.nodes.iter().flat_map(|p| [p.x, p.y, p.z]));
    out.push(b.elements.len() as f64);
    out.extend(b.elements.iter().flatten().map(|&n| n as f64));
    for side in &b.faces {
        out.push(side.len() as f64);
        out.extend(side.iter().flat_map(|f| [f.element as f64, f.face as f64]));
    }
    publish(out)
}

/// The face list of a ChSurfaceOfModel after one call. Input: the mesh as for
/// [field_thermal_model] but with 3 values per node (its position); the
/// count of the faces already in the list and their (element, face) pairs;
/// then for `operation` 0 the element and the face of AddFace, for 1 the
/// count and the indices of the node set of AddFacesFromNodeSet (the faces
/// whose nodes are all in the set), for 2 nothing: AddFacesFromBoundary (the
/// faces no other face shares), with `compiled_quirks` keyed on the first
/// node as the class. Output: the face count and the (element, face) pairs,
/// the new ones last and in element order. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_surface_faces(operation: u32, compiled_quirks: bool) -> usize {
    let Some(v) = values(MAX_MODEL_VALUES) else {
        return 0;
    };
    let Some(faces) = (|| {
        let (n, (nodes, elements, rest)) = mesh(&v, 3, true)?;
        let mut m = ThermalModel::new(ThermalMaterial::default());
        for p in nodes.as_chunks::<3>().0 {
            m.add_node(Vec3::new(p[0], p[1], p[2]), 0.).ok()?;
        }
        for (ids, _) in elements {
            if ids.len() == 8 {
                m.add_hexahedron(std::array::from_fn(|i| ids[i])).ok()?;
            } else {
                m.add_tetrahedron(std::array::from_fn(|i| ids[i])).ok()?;
            }
        }
        let face = |p: &[f64; 2]| {
            Some(Face {
                element: count(p[0], MAX_MODEL_NODES)?,
                face: count(p[1], 5)?,
            })
        };
        let (&k, rest) = rest.split_first()?;
        let (old, rest) = rest.split_at_checked(2 * count(k, MAX_SURFACE_FACES)?)?;
        let old = old.as_chunks::<2>().0.iter().map(face);
        let old = old.collect::<Option<Vec<_>>>()?;
        let mut surface = ModelSurface::with_faces(Some(&m), &old).ok()?;
        match operation {
            0 => surface.add_face(face(rest.try_into().ok()?)?).ok()?,
            1 => {
                let (&k, set) = rest.split_first()?;
                if set.len() != count(k, n)? {
                    return None;
                }
                let set = set
                    .iter()
                    .map(|&i| count(i, n.checked_sub(1)?))
                    .collect::<Option<Vec<_>>>()?;
                surface.add_faces_from_node_set(&set).ok()?;
            }
            2 if rest.is_empty() => surface.add_faces_from_boundary(compiled_quirks).ok()?,
            _ => return None,
        }
        Some(surface.faces().to_vec())
    })() else {
        return 0;
    };
    let mut out = vec![faces.len() as f64];
    out.extend(faces.iter().flat_map(|f| [f.element as f64, f.face as f64]));
    publish(out)
}
