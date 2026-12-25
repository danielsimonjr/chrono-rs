//! WebAssembly access to `crate::tetra10::Corotational`, the element of
//! `ChElementTetraCorot_10`.
use super::geometry::DATA;
use crate::{
    fea::element_traits::{CorotationalElement, TetrahedronElement},
    math::Vec3,
    tetra10::{shape_functions, Corotational, Material},
};
use std::cell::RefCell;

thread_local! {
    static ELEMENT: RefCell<Option<Corotational>> = const { RefCell::new(None) };
}

fn points(values: &[f64]) -> [Vec3; 10] {
    std::array::from_fn(|i| Vec3::new(values[3 * i], values[3 * i + 1], values[3 * i + 2]))
}

/// Input in DATA: the ten reference positions. Returns false and keeps the
/// previous element when the material or the shape is invalid.
#[no_mangle]
pub extern "C" fn tetra10_corot_create(
    young: f64,
    poisson: f64,
    density: f64,
    rayleigh_alpha: f64,
    rayleigh_beta: f64,
    compiled_quirks: bool,
) -> bool {
    let material = Material {
        young,
        poisson,
        density,
        rayleigh_alpha,
        rayleigh_beta,
    };
    let element = DATA.with_borrow(|data| {
        (data.len() == 30)
            .then(|| Corotational::new(points(data), material, compiled_quirks).ok())?
    });
    let Some(element) = element else {
        return false;
    };
    ELEMENT.with_borrow_mut(|slot| *slot = Some(element));
    true
}

fn query(e: &Corotational, kind: u32, a: f64, b: f64, c: f64, data: &[f64]) -> Option<Vec<f64>> {
    match kind {
        0 if data.is_empty() => {
            let mut out = vec![e.volume()];
            out.extend(e.stiffness());
            Some(out)
        }
        1 if data.len() == 60 => {
            let (p, v) = (points(&data[..30]), points(&data[30..]));
            let mut out = e.rotation(&p).ok()?.as_flattened().to_vec();
            out.extend(e.internal_forces(&p, &v).ok()?);
            out.extend(e.krm(&p, a, b, c).ok()?);
            Some(out)
        }
        2 if data.len() == 30 => {
            let z = [1. - a - b - c, a, b, c];
            let (strain, stress) = e.strain_stress(&points(data), z).ok()?;
            Some([strain, stress].concat())
        }
        3 if data.len() == 3 => {
            let (q, det) = e.load(a, b, c, Vec3::new(data[0], data[1], data[2]))?;
            let mut out = q.to_vec();
            out.push(det);
            Some(out)
        }
        // ChElementCorotational::UpdateRotation of the positions in DATA.
        4 if data.len() == 30 => {
            let p: Vec<Vec3> = points(data).to_vec();
            Some(e.update_rotation(&p)?.as_flattened().to_vec())
        }
        // ChElementTetrahedron::GetTetrahedronNode(a): the reference corner.
        5 if data.is_empty() && (a == 0. || a == 1. || a == 2. || a == 3.) => {
            let x = e.tetrahedron_node(a as usize)?;
            Some(vec![x.x, x.y, x.z])
        }
        // ShapeFunctions at the volume coordinates a, b, c.
        6 if data.is_empty() && [a, b, c].iter().all(|x| x.is_finite()) => {
            Some(shape_functions(a, b, c).to_vec())
        }
        // GetMatrB(a), then the material: E, nu, density and the Rayleigh coefficients.
        7 if data.is_empty() && (a == 0. || a == 1. || a == 2. || a == 3.) => {
            let mut out = e.strain_matrix(a as usize)?.as_flattened().to_vec();
            let m = e.material();
            out.extend([
                m.young,
                m.poisson,
                m.density,
                m.rayleigh_alpha,
                m.rayleigh_beta,
            ]);
            Some(out)
        }
        _ => None,
    }
}

/// Queries of the element made by `tetra10_corot_create`, reading DATA and
/// writing the result there: 0 volume and the 30 x 30 stiffness; 1 the
/// rotation, internal forces and KRM matrix with factors a, b, c of the
/// positions and velocities in DATA; 2 strain and stress at the volume
/// coordinates a, b, c of nodes 1, 2, 3 for the positions in DATA; 3 the
/// generalized load of the force in DATA at u, v, w = a, b, c and its detJ;
/// 4 the rotation of `UpdateRotation` for the positions in DATA; 5 the
/// reference position of corner a (`GetTetrahedronNode`); 6 the shape functions
/// at a, b, c; 7 the 6 x 30 strain matrix of Gauss point a and the material.
/// Returns the count, zero on failure.
#[no_mangle]
pub extern "C" fn tetra10_corot_query(kind: u32, a: f64, b: f64, c: f64) -> usize {
    let out = ELEMENT
        .with_borrow(|slot| DATA.with_borrow(|data| query(slot.as_ref()?, kind, a, b, c, data)));
    match out {
        Some(out) => DATA.with_borrow_mut(|data| {
            *data = out;
            data.len()
        }),
        None => 0,
    }
}
