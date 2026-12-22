//! WebAssembly access to `crate::field::heat`: thermal materials, the older
//! scalar continua and the heat loaders on tetrahedra.
use super::geometry::{DATA, INPUT};
use crate::field::heat::{
    tetra_face_load, tetra_face_normal, tetra_volume_source, Continuum, HeatLoad, ThermalMaterial,
    MAX_CURVE_POINTS,
};
use crate::math::Vec3;

fn publish(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

// Reads the input as f64 values when it holds at most `limit` of them.
fn values(limit: usize) -> Option<Vec<f64>> {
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

/// Input: density, then conductivity and specific heat, each as `0, value`
/// or `n, (T, value) × n` with n ≤ 1024. Output (13 values): q, the
/// tangent row-major and ρ c(T). Zero means rejected.
#[no_mangle]
pub extern "C" fn field_thermal_evaluate(temperature: f64, gx: f64, gy: f64, gz: f64) -> usize {
    let Some(material) = values(1 + 2 * (1 + 2 * MAX_CURVE_POINTS)).and_then(|v| {
        let (&density, mut cursor) = v.split_first()?;
        let (k, c) = (property(&mut cursor)?, property(&mut cursor)?);
        if !cursor.is_empty() {
            return None;
        }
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
        _ => None,
    };
    let Some(continuum) = continuum else {
        return 0;
    };
    publish(
        continuum
            .matrix()
            .into_iter()
            .flatten()
            .chain([continuum.dt_multiplier(), continuum.density()]),
    )
}

/// Input: the four tetrahedron nodes (12 values) and their temperatures
/// (4). Load kind 1 flux `a`; 2 convection with h = `a` and fluid
/// temperature `b`; 3 radiation with emissivity `a` and environment
/// temperature `b`. Output (6): heat into the three face nodes, then the
/// face normal. Zero means rejected.
#[no_mangle]
pub extern "C" fn field_heat_face_load(
    kind: u32,
    face: usize,
    order: usize,
    a: f64,
    b: f64,
    compiled_quirks: bool,
) -> usize {
    let Some(v) = values(16).filter(|v| v.len() == 16) else {
        return 0;
    };
    let load = match kind {
        1 => HeatLoad::Flux(a),
        2 => HeatLoad::Convection {
            coefficient: a,
            fluid: b,
        },
        3 => HeatLoad::Radiation {
            emissivity: a,
            environment: b,
        },
        _ => return 0,
    };
    let nodes = std::array::from_fn(|i| Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]));
    let temperatures = [v[12], v[13], v[14], v[15]];
    let (Ok(q), Ok(n)) = (
        tetra_face_load(&nodes, &temperatures, face, load, order, compiled_quirks),
        tetra_face_normal(&nodes, face),
    ) else {
        return 0;
    };
    publish(q.into_iter().chain([n.x, n.y, n.z]))
}

/// Input: the four tetrahedron nodes (12 values). Output: heat into the
/// four nodes (4). Zero means rejected.
#[no_mangle]
pub extern "C" fn field_heat_volume_source(source: f64, order: usize) -> usize {
    let Some(v) = values(12).filter(|v| v.len() == 12) else {
        return 0;
    };
    let nodes = std::array::from_fn(|i| Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2]));
    match tetra_volume_source(&nodes, source, order) {
        Ok(q) => publish(q),
        Err(_) => 0,
    }
}
