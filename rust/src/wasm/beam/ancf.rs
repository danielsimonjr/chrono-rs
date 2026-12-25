use super::DATA;
use crate::{
    beam::ancf::{
        cable_shape, cable_shape_derivatives, cable_shape_derivatives2, Cable, CableElement,
        CableSection, Node, Section,
    },
    fea::element_traits::BeamElement,
    math::Vec3,
};
use std::cell::RefCell;

thread_local! {
 static CABLE:RefCell<Option<Cable>>=const{RefCell::new(None)};
 static ELEMENT:RefCell<Option<CableElement>>=const{RefCell::new(None)};
}

fn block(values: &[f64]) -> [Vec3; 4] {
    std::array::from_fn(|i| Vec3::new(values[3 * i], values[3 * i + 1], values[3 * i + 2]))
}

/// One `ChElementCableANCF` with a `ChBeamSectionCableANCF`. Input: area,
/// inertia, Young's modulus, density, Rayleigh ratio, alpha, then the
/// reference position A, slope A, position B and slope B. Returns false and
/// keeps the previous element when the input is invalid.
#[no_mangle]
pub extern "C" fn ancf_cable_element_create() -> bool {
    let element = DATA.with_borrow(|data| {
        let &[area, inertia, young, density, rayleigh_damping, alpha] = data.get(..6)? else {
            return None;
        };
        if data.len() != 18 {
            return None;
        }
        let section = CableSection {
            area,
            inertia,
            young,
            density,
            rayleigh_damping,
            alpha,
        };
        CableElement::new(&section, block(&data[6..]))
    });
    let Some(element) = element else {
        return false;
    };
    ELEMENT.with_borrow_mut(|slot| *slot = Some(element));
    true
}

/// `SetRestLength` of the element made by `ancf_cable_element_create`, in m.
#[no_mangle]
pub extern "C" fn ancf_cable_element_rest_length(length: f64) -> bool {
    ELEMENT.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|e| BeamElement::set_rest_length(e, length))
    })
}

// Each query reads its vectors from DATA and writes its result there.
fn query(
    e: Option<&CableElement>,
    kind: u32,
    a: f64,
    b: f64,
    c: f64,
    data: &[f64],
) -> Option<Vec<f64>> {
    if kind == 7 {
        // SetDiameter: area and inertia of the circle of diameter a.
        let s = CableSection::with_diameter(a);
        return (data.is_empty() && a.is_finite() && a > 0.).then(|| vec![s.area, s.inertia]);
    }
    if kind == 6 {
        // Shape functions need no element: xi = a, length = b.
        if !data.is_empty() || !a.is_finite() || !(b.is_finite() && b > 0.) {
            return None;
        }
        let mut out = cable_shape(a, b).to_vec();
        out.extend(cable_shape_derivatives(a, b));
        out.extend(cable_shape_derivatives2(a, b));
        return Some(out);
    }
    let e = e?;
    let qv = |data: &[f64]| (data.len() == 24).then(|| (block(&data[..12]), block(&data[12..])));
    match kind {
        0 if data.is_empty() => {
            let mut out = vec![e.rest_length(), f64::from(u8::from(e.uses_damping()))];
            out.extend(e.mass_matrix().as_flattened());
            out.push(BeamElement::mass(e));
            Some(out)
        }
        1 if data.len() == 3 => Some(
            e.gravity_forces(Vec3::new(data[0], data[1], data[2]))?
                .to_vec(),
        ),
        2 => {
            let (q, v) = qv(data)?;
            Some(e.internal_forces(q, v)?.to_vec())
        }
        3 => {
            let (q, v) = qv(data)?;
            Some(e.krm(q, v, a, b, c)?.as_flattened().to_vec())
        }
        4 => {
            let (q, v) = qv(data)?;
            let (p, r) = e.section_frame(a, q)?;
            let w = e.section_velocity(a, v)?;
            let [axial, curvature] = e.section_strain(a, q)?;
            let [u, rot] = e.section_displacement(a)?;
            Some(vec![
                p.x, p.y, p.z, r.w, r.x, r.y, r.z, w.x, w.y, w.z, axial, curvature, u.x, u.y, u.z,
                rot.x, rot.y, rot.z,
            ])
        }
        5 if data.len() == 3 && (b == 0. || b == 1.) => {
            let (q, det) = e.load(a, Vec3::new(data[0], data[1], data[2]), b == 1.)?;
            let mut out = q.to_vec();
            out.push(det);
            Some(out)
        }
        8 if data.is_empty() => {
            let s = e.section();
            Some(vec![
                s.area,
                s.inertia,
                s.young,
                s.density,
                s.rayleigh_damping,
                s.alpha,
                e.linear_density(),
            ])
        }
        9 if data.len() == 12 => {
            let l = CableElement::current_length(block(data));
            l.is_finite().then(|| vec![l])
        }
        10 if data.len() == 18 && (b == 0. || b == 1.) => {
            let v = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
            let q = block(&data[..12]);
            let incoming = [v(12), v(15)];
            let [f, t] = if b == 1. {
                e.clone()
                    .with_compiled_quirks(true)
                    .section_force_torque(a, q, incoming)?
            } else {
                e.section_force_torque(a, q, incoming)?
            };
            Some(vec![f.x, f.y, f.z, t.x, t.y, t.z])
        }
        _ => None,
    }
}

/// Queries of the element made by `ancf_cable_element_create`: 0 rest
/// length, damping flag, mass matrix and total mass; 1 gravity forces of the
/// acceleration in DATA; 2 internal forces and 3 the KRM matrix with factors
/// a, b, c of q and v in DATA; 4 section point, quaternion, velocity,
/// strains, displacement and rotation at eta = a; 5 the generalized load of the force in DATA at u = a,
/// with b = 1 for the volume variant; 6 shape functions and their
/// derivatives at xi = a for length b; 7 area and inertia of the circular
/// section of diameter a; 8 the section (area, inertia, modulus, density,
/// Rayleigh damping, alpha) and the mass per metre; 9 the distance of the
/// ends for the coordinates in DATA; 10 force and torque of the section at
/// eta = a for the coordinates and the two vectors that the compiled body
/// returns unchanged (b = 1) in DATA. Returns the number of values written
/// to DATA, zero on failure.
#[no_mangle]
pub extern "C" fn ancf_cable_element_query(kind: u32, a: f64, b: f64, c: f64) -> usize {
    let result = ELEMENT
        .with_borrow(|slot| DATA.with_borrow(|data| query(slot.as_ref(), kind, a, b, c, data)));
    match result {
        Some(out) => DATA.with_borrow_mut(|data| {
            *data = out;
            data.len()
        }),
        None => 0,
    }
}

fn create(data: &[f64]) -> Option<Cable> {
    let (&[diameter, density, young, damping], rest) = data.split_first_chunk::<4>()?;
    let (rows, []) = rest.as_chunks::<7>() else {
        return None;
    };
    if rows.len() > Cable::MAX_NODES {
        return None;
    }
    let mut nodes = Vec::with_capacity(rows.len());
    for &[x, y, z, u, v, w, fixed] in rows {
        if fixed != 0. && fixed != 1. {
            return None;
        }
        nodes.push(Node {
            position: Vec3::new(x, y, z),
            slope: Vec3::new(u, v, w),
            fixed: fixed == 1.,
        });
    }
    Cable::new(
        &nodes,
        Section {
            diameter,
            density,
            young,
            damping,
        },
    )
}

#[no_mangle]
pub extern "C" fn ancf_cable_init() -> bool {
    let Some(cable) = DATA.with_borrow(|data| create(data)) else {
        return false;
    };
    CABLE.with_borrow_mut(|slot| *slot = Some(cable));
    true
}

#[no_mangle]
pub extern "C" fn ancf_cable_step(dt: f64) -> bool {
    CABLE.with_borrow_mut(|slot| {
        let Some(cable) = slot else { return false };
        DATA.with_borrow(|data| {
            let Some((&[x, y, z], rest)) = data.split_first_chunk::<3>() else {
                return false;
            };
            let (rows, []) = rest.as_chunks::<3>() else {
                return false;
            };
            if !rows.is_empty() && rows.len() != cable.nodes().len() {
                return false;
            }
            let forces = rows
                .iter()
                .map(|&[x, y, z]| Vec3::new(x, y, z))
                .collect::<Vec<_>>();
            cable.step(dt, Vec3::new(x, y, z), &forces).is_some()
        })
    })
}

#[no_mangle]
pub extern "C" fn ancf_cable_state() -> usize {
    CABLE.with_borrow(|slot| {
        let Some(cable) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(cable.time());
            for n in cable.nodes() {
                for p in [
                    n.position,
                    n.slope,
                    n.velocity,
                    n.slope_rate,
                    n.reaction,
                    n.slope_reaction,
                ] {
                    data.extend([p.x, p.y, p.z]);
                }
            }
            data.len()
        })
    })
}
