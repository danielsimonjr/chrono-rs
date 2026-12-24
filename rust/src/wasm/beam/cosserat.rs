use super::DATA;
use crate::beam::{
    cosserat::{Axes, Damping, Inertia, Material, Plasticity, Section},
    euler::Shape,
};
use std::cell::RefCell;

thread_local! {
    pub(super) static SECTION:RefCell<Option<Section>>=const{RefCell::new(None)};
}

fn parse_damping(law: &[f64]) -> Option<Damping> {
    match law {
        &[beta] => Some(Damping::Rayleigh(beta)),
        _ => Some(Damping::Linear(law.try_into().ok()?)),
    }
}

// Six axes values, elasticity parameters, then one Rayleigh coefficient
// or six diagonal damping coefficients in local section coordinates.
fn parse(kind: u32, data: &[f64]) -> Option<Section> {
    let (&[rotation, cy, cz, shear_rotation, sy, sz], rest) = data.split_first_chunk::<6>()?;
    let axes = Axes {
        rotation,
        centroid: [cy, cz],
        shear_rotation,
        shear_center: [sy, sz],
    };
    let n = match kind {
        0 => 3,
        1 => 4,
        2 => 6,
        3 => 36,
        _ => return None,
    };
    let (parameters, law) = rest.split_at_checked(n)?;
    let damping = parse_damping(law)?;
    match (kind, parameters) {
        (0, &[diameter, young, shear]) => {
            Section::solid(Shape::Circular { diameter }, young, shear, axes, damping)
        }
        (1, &[width_y, width_z, young, shear]) => Section::solid(
            Shape::Rectangular { width_y, width_z },
            young,
            shear,
            axes,
            damping,
        ),
        (2, p) => Section::principal(p.try_into().ok()?, axes, damping),
        (3, p) => Section::full(p.as_chunks::<6>().0.try_into().ok()?, axes, damping),
        _ => None,
    }
}

fn parse_mesh(shape: u32, nv: usize, nt: usize, nm: usize, data: &[f64]) -> Option<Section> {
    if nv > Section::MAX_MESH_ITEMS || nt > Section::MAX_MESH_ITEMS || nm > Section::MAX_MESH_ITEMS
    {
        return None;
    }
    let (mat, rest) = data.split_at_checked(nm * 2)?;
    let materials = mat
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&[young, shear]| Material { young, shear })
        .collect::<Vec<_>>();
    if shape != 0 {
        if nv != 0 || nt != 0 || nm != 1 {
            return None;
        }
        let (shape, law) = match (shape, rest) {
            (1, &[diameter, ref law @ ..]) => (Shape::Circular { diameter }, law),
            (2, &[width_y, width_z, ref law @ ..]) => {
                (Shape::Rectangular { width_y, width_z }, law)
            }
            _ => return None,
        };
        return Section::mesh_solid(shape, materials[0], parse_damping(law)?);
    }
    let (vertices, rest) = rest.split_at_checked(nv * 2)?;
    let (indices, law) = rest.split_at_checked(nt * 3)?;
    let damping = parse_damping(law)?;
    if !indices
        .iter()
        .all(|&id| id >= 0. && id < nv as f64 && id.fract() == 0.)
    {
        return None;
    }
    let triangles = indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|row| row.map(|id| id as usize))
        .collect::<Vec<_>>();
    Section::mesh(vertices.as_chunks::<2>().0, &triangles, &materials, damping)
}

#[no_mangle]
pub extern "C" fn cosserat_mesh(shape: u32, nv: usize, nt: usize, nm: usize) -> usize {
    install(|data| parse_mesh(shape, nv, nt, nm, data))
}

#[no_mangle]
pub extern "C" fn cosserat_section(kind: u32) -> usize {
    install(|data| parse(kind, data))
}

fn install(create: impl FnOnce(&[f64]) -> Option<Section>) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(section) = create(data) else {
            return 0;
        };
        data.clear();
        for m in [section.stiffness(), section.damping(), section.transform()] {
            data.extend_from_slice(m.as_flattened());
        }
        SECTION.with_borrow_mut(|slot| *slot = Some(section));
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn cosserat_resultants() -> usize {
    DATA.with_borrow_mut(|data| {
        let (&[strain, rate], []) = data.as_chunks::<6>() else {
            return 0;
        };
        let Some(s) = SECTION.with_borrow(|slot| slot.as_ref()?.evaluate(strain, rate)) else {
            return 0;
        };
        data.clear();
        for v in [s.force, s.torque, s.damping_force, s.damping_torque] {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}

#[no_mangle]
pub extern "C" fn cosserat_vertex_stresses() -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(stresses) = SECTION.with_borrow(|slot| {
            slot.as_ref()?
                .vertex_stresses(data.as_slice().try_into().ok()?)
        }) else {
            return 0;
        };
        data.clear();
        for v in stresses {
            data.extend([v.x, v.y, v.z]);
        }
        data.len()
    })
}

pub(super) fn read_inertia(kind: u32, properties: &[f64]) -> Option<Inertia> {
    match (kind, properties) {
        (0, &[rho, diameter]) => Inertia::solid(Shape::Circular { diameter }, rho),
        (1, &[rho, width_y, width_z]) => {
            Inertia::solid(Shape::Rectangular { width_y, width_z }, rho)
        }
        (2, &[rho, area, iyy, izz]) => Inertia::uniform(rho, area, iyy, izz),
        (3, &[mu, y, z, yy, zz, yz]) => Inertia::from_reference(mu, [y, z], [yy, zz, yz]),
        (4, &[mu, y, z, yy, zz, angle]) => Inertia::from_principal(mu, [y, z], [yy, zz, angle]),
        _ => None,
    }
}

// Geometry or mass properties followed by omega, angular acceleration
// and linear acceleration. Flags request damping, stiffness and forward
// differences respectively.
#[no_mangle]
pub extern "C" fn cosserat_inertia(kind: u32, flags: u32) -> usize {
    use crate::{beam::cosserat::InertiaOptions, math::Vec3};
    if flags > 7 {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        let Some((properties, &[wx, wy, wz, ax, ay, az, x, y, z])) = data.split_last_chunk::<9>()
        else {
            return 0;
        };
        let Some(model) = read_inertia(kind, properties) else {
            return 0;
        };
        let options = InertiaOptions {
            damping: flags & 1 != 0,
            stiffness: flags & 2 != 0,
            numerical: flags & 4 != 0,
        };
        let Some(r) = model.evaluate(
            Vec3::new(wx, wy, wz),
            Vec3::new(ax, ay, az),
            Vec3::new(x, y, z),
            options,
        ) else {
            return 0;
        };
        let mass = model.section_mass();
        let Some(transverse) = mass.transverse_inertia_per_length else {
            return 0;
        };
        data.clear();
        data.push(mass.mass_per_length);
        data.extend(model.reference());
        data.extend(model.principal());
        data.push(mass.polar_inertia_per_length);
        data.extend(mass.mass_center);
        data.extend(transverse);
        super::write_inertia(data, r);
        data.len()
    })
}

pub(super) fn read_plasticity(parameters: &[f64; 20]) -> Option<Plasticity> {
    let (&[yield_limits, isotropic, kinematic], &[tolerance, budget]) =
        parameters.as_slice().as_chunks::<6>()
    else {
        return None;
    };
    let law = Plasticity {
        yield_limits,
        isotropic,
        kinematic,
        tolerance,
        max_iterations: budget as usize,
    };
    if budget.fract() != 0. || !law.is_valid() {
        return None;
    }
    Some(law)
}

// Input is three hardening vectors, tolerance, iteration budget, and the
// 13-entry history. Trial and tangent calls append six total strains.
// The caller owns each history, allowing many points per elastic section.
#[no_mangle]
pub extern "C" fn cosserat_plastic(mode: u32) -> usize {
    use crate::beam::cosserat::PlasticState;
    DATA.with_borrow_mut(|data| {
        let Some((parameters, rest)) = data.split_first_chunk::<20>() else {
            return 0;
        };
        let Some((&block, tail)) = rest.split_first_chunk::<13>() else {
            return 0;
        };
        let Some(law) = read_plasticity(parameters) else {
            return 0;
        };
        let Some(state) = PlasticState::from_checkpoint(block) else {
            return 0;
        };
        if mode == 0 {
            if !tail.is_empty() {
                return 0;
            }
            data.clear();
            data.extend(state.checkpoint());
            return data.len();
        }
        let Ok(strain) = tail.try_into() else {
            return 0;
        };
        SECTION.with_borrow(|slot| {
            let Some(section) = slot else {
                return 0;
            };
            match mode {
                1 => {
                    let Some(r) = law.trial(section, state, strain) else {
                        return 0;
                    };
                    data.clear();
                    data.extend(r.stress);
                    data.extend(r.elastic);
                    data.extend(r.state.checkpoint());
                }
                2 => {
                    let Some(k) = law.stiffness(section, state, strain) else {
                        return 0;
                    };
                    data.clear();
                    data.extend_from_slice(k.as_flattened());
                }
                _ => return 0,
            }
            data.len()
        })
    })
}
