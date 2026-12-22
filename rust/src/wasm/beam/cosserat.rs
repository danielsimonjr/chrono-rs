use super::DATA;
use crate::beam::{
    cosserat::{Axes, Damping, Material, Section},
    euler::Shape,
};
use std::cell::RefCell;

thread_local! {
    static SECTION:RefCell<Option<Section>>=const{RefCell::new(None)};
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
