//! WebAssembly access to the corotational hexahedra of `crate::hexa`. One
//! element and one mesh live in each instance. Arrays cross the boundary as
//! little-endian f64 values in the shared input buffer; results are read
//! from the shared output buffer. A count of zero means the call failed and
//! left the stored state unchanged.
use super::geometry::{DATA, INPUT};
use crate::{
    fea::element_traits::CorotationalElement,
    hexa::{Element, Error, Jacobian, Kind, Material, Mesh},
    math::Vec3,
    tetra::Rayleigh,
};
use std::cell::RefCell;

struct Current {
    element: Element,
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
}

thread_local! {
    static ELEMENT: RefCell<Option<Current>> = const { RefCell::new(None) };
    static MESH: RefCell<Option<Mesh>> = const { RefCell::new(None) };
}

fn input() -> Vec<f64> {
    INPUT.with_borrow(|bytes| {
        bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect()
    })
}

fn vectors(values: &[f64]) -> Vec<Vec3> {
    values
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| Vec3::new(c[0], c[1], c[2]))
        .collect()
}

fn kind(code: u32) -> Option<Kind> {
    match code {
        0 => Some(Kind::Hexa8),
        1 => Some(Kind::Hexa20),
        _ => None,
    }
}

fn code(error: Error) -> i32 {
    match error {
        Error::InvalidMaterial => 1,
        Error::InvalidGeometry => 2,
        Error::InvalidRule => 3,
        Error::InvalidInput => 4,
        Error::Degenerate => 5,
        Error::NumericalFailure => 6,
        Error::SolveFailed => 7,
    }
}

fn material(
    young: f64,
    poisson: f64,
    density: f64,
    alpha: f64,
    beta: f64,
) -> Result<Material, Error> {
    Material::new(young, poisson, density)?.with_damping(Rayleigh { alpha, beta })
}

fn publish(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

fn flat(vectors: impl IntoIterator<Item = Vec3>) -> Vec<f64> {
    vectors.into_iter().flat_map(|v| [v.x, v.y, v.z]).collect()
}

fn with_element<T>(f: impl FnOnce(&Current) -> Result<T, Error>) -> Option<T> {
    ELEMENT.with_borrow(|slot| f(slot.as_ref()?).ok())
}

/// Create the current element. The input holds the reference node
/// coordinates. A zero `points` selects the default rule. Returns zero or an
/// error number.
#[no_mangle]
pub extern "C" fn hexa_create(
    family: u32,
    points: usize,
    young: f64,
    poisson: f64,
    density: f64,
    alpha: f64,
    beta: f64,
) -> i32 {
    let Some(family) = kind(family) else {
        return code(Error::InvalidGeometry);
    };
    let reference = vectors(&input());
    let built = material(young, poisson, density, alpha, beta)
        .and_then(|m| Element::new(family, &reference, m, (points != 0).then_some(points)));
    match built {
        Ok(element) => {
            let n = element.kind().nodes();
            ELEMENT.with_borrow_mut(|slot| {
                *slot = Some(Current {
                    positions: reference.clone(),
                    velocities: vec![Vec3::ZERO; n],
                    element,
                });
            });
            0
        }
        Err(e) => code(e),
    }
}

/// Output: shape functions, Jacobian (3 x 3, row `i` is `dX/dz_i`), the
/// derivative matrix `J1` (3 x n, row-major), `det J` and `B` (6 x 3n).
#[no_mangle]
pub extern "C" fn hexa_shape(z0: f64, z1: f64, z2: f64) -> usize {
    let z = Vec3::new(z0, z1, z2);
    with_element(|c| {
        let e = &c.element;
        let (b, det) = e.strain_matrix(z)?;
        let (rows, _) = e.jacobian(z);
        let derivatives = crate::hexa::shape_derivatives(e.kind(), z);
        let mut out = crate::hexa::shape_functions(e.kind(), z);
        out.extend(flat(rows));
        for axis in 0..3 {
            out.extend(derivatives.iter().map(|g| [g.x, g.y, g.z][axis]));
        }
        out.push(det);
        out.extend(b);
        Ok(out)
    })
    .map_or(0, publish)
}

/// Output: volume, lumped node mass, then the stiffness matrix.
#[no_mangle]
pub extern "C" fn hexa_stiffness() -> usize {
    with_element(|c| {
        let e = &c.element;
        let mut out = vec![e.volume(), e.lumped_node_mass()];
        out.extend_from_slice(e.stiffness());
        Ok(out)
    })
    .map_or(0, publish)
}

/// Input: node positions then node velocities. Stores them. Output: the
/// rotation (3 x 3), the local displacements and the world internal forces.
#[no_mangle]
pub extern "C" fn hexa_state() -> usize {
    let values = input();
    let mut result = 0;
    ELEMENT.with_borrow_mut(|slot| {
        let Some(c) = slot.as_mut() else { return };
        let n = c.element.kind().nodes();
        if values.len() != 6 * n {
            return;
        }
        let positions = vectors(&values[..3 * n]);
        let velocities = vectors(&values[3 * n..]);
        let Ok(state) = c.element.corotated(&positions, &velocities) else {
            return;
        };
        let mut out: Vec<f64> = state.rotation.iter().flatten().copied().collect();
        out.extend(state.displacement);
        out.extend(flat(state.forces));
        c.positions = positions;
        c.velocities = velocities;
        result = publish(out);
    });
    result
}

/// `UpdateRotation` (`ChElementCorotational`) of the element at the current
/// positions in the input buffer: the 3 x 3 rotation, row major. It leaves
/// the stored state unchanged.
#[no_mangle]
pub extern "C" fn hexa_update_rotation() -> usize {
    let values = input();
    let rotation = ELEMENT.with_borrow(|slot| {
        let c = slot.as_ref()?;
        (values.len() == 3 * c.element.kind().nodes())
            .then(|| CorotationalElement::update_rotation(&c.element, &vectors(&values)))?
    });
    rotation.map_or(0, |r| publish(r.into_iter().flatten()))
}

/// Output: strain then stress at natural coordinates for the stored positions.
#[no_mangle]
pub extern "C" fn hexa_strain(z0: f64, z1: f64, z2: f64) -> usize {
    let z = Vec3::new(z0, z1, z2);
    with_element(|c| {
        let mut out = c.element.strain(&c.positions, z)?.to_vec();
        out.extend(c.element.stress(&c.positions, z)?);
        Ok(out)
    })
    .map_or(0, publish)
}

/// Output: the global K, R, M matrix for the stored positions.
#[no_mangle]
pub extern "C" fn hexa_krm(kfactor: f64, rfactor: f64, mfactor: f64) -> usize {
    with_element(|c| c.element.krm(&c.positions, kfactor, rfactor, mfactor)).map_or(0, publish)
}

/// Output: nodal loads `N^T F` of a body force, then `detJ`.
#[no_mangle]
pub extern "C" fn hexa_load(z0: f64, z1: f64, z2: f64, fx: f64, fy: f64, fz: f64) -> usize {
    with_element(|c| {
        let (loads, det) = c
            .element
            .nodal_load(Vec3::new(z0, z1, z2), Vec3::new(fx, fy, fz))?;
        let mut out = flat(loads);
        out.push(det);
        Ok(out)
    })
    .map_or(0, publish)
}

/// Output: gravity nodal forces with `points` Gauss points per axis.
#[no_mangle]
pub extern "C" fn hexa_gravity(points: usize, gx: f64, gy: f64, gz: f64) -> usize {
    with_element(|c| {
        c.element
            .gravity_forces(Vec3::new(gx, gy, gz), points)
            .map(flat)
    })
    .map_or(0, publish)
}

fn face_corners(c: &Current, face: usize) -> Result<[Vec3; 4], Error> {
    let ids = crate::hexa::FACE_NODES
        .get(face)
        .ok_or(Error::InvalidInput)?;
    Ok(ids.map(|i| c.positions[i]))
}

/// Output: pressure forces of the four face corners for the stored
/// positions. The load sums to the pressure times the area. A non-zero
/// `chrono` selects Chrono's determinant, which gives four times that load.
#[no_mangle]
pub extern "C" fn hexa_face(face: usize, points: usize, pressure: f64, chrono: u32) -> usize {
    let jacobian = if chrono != 0 {
        Jacobian::Chrono
    } else {
        Jacobian::Exact
    };
    with_element(|c| {
        let corners = face_corners(c, face)?;
        let loads = crate::hexa::pressure_forces(corners, pressure, points, jacobian)?;
        Ok(flat(loads))
    })
    .map_or(0, publish)
}

/// Output: the Chrono face determinant and the unit normal.
#[no_mangle]
pub extern "C" fn hexa_face_geometry(face: usize, u: f64, v: f64) -> usize {
    with_element(|c| {
        let corners = face_corners(c, face)?;
        let det = crate::hexa::face_determinant(&corners, u, v, Jacobian::Chrono);
        let n = crate::hexa::face_normal(&corners);
        Ok(vec![det, n.x, n.y, n.z])
    })
    .map_or(0, publish)
}

#[no_mangle]
pub extern "C" fn hexa_mesh_new(gx: f64, gy: f64, gz: f64) -> bool {
    let Ok(mesh) = Mesh::new(Vec3::new(gx, gy, gz)) else {
        return false;
    };
    MESH.with_borrow_mut(|slot| *slot = Some(mesh));
    true
}

#[no_mangle]
pub extern "C" fn hexa_mesh_node(x: f64, y: f64, z: f64, fixed: u32) -> i32 {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|m| m.add_node(Vec3::new(x, y, z), fixed != 0).ok())
            .map_or(-1, |id| id as i32)
    })
}

/// Input: node numbers. Returns the element number, or a negative error number.
#[no_mangle]
pub extern "C" fn hexa_mesh_element(
    family: u32,
    points: usize,
    young: f64,
    poisson: f64,
    density: f64,
    alpha: f64,
    beta: f64,
) -> i32 {
    let Some(family) = kind(family) else {
        return -code(Error::InvalidGeometry);
    };
    let mut ids = Vec::new();
    for v in input() {
        if !(v >= 0. && v.fract() == 0. && v <= f64::from(u32::MAX)) {
            return -code(Error::InvalidGeometry);
        }
        ids.push(v as usize);
    }
    MESH.with_borrow_mut(|slot| {
        let Some(mesh) = slot.as_mut() else {
            return -code(Error::InvalidInput);
        };
        let added = material(young, poisson, density, alpha, beta)
            .and_then(|m| mesh.add_element(family, &ids, m, (points != 0).then_some(points)));
        match added {
            Ok(id) => id as i32,
            Err(e) => -code(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn hexa_mesh_load(id: usize, fx: f64, fy: f64, fz: f64) -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.set_load(id, Vec3::new(fx, fy, fz)).is_ok())
    })
}

/// A `ChLoaderPressure` of `pressure` Pa on face `face` of element `element` with `points` Gauss points per
/// direction; `flags` bit 0 makes it stiff and bit 1 gives the compiled load. Returns the load number, or -1.
#[no_mangle]
pub extern "C" fn hexa_mesh_face_pressure(
    element: u32,
    face: u32,
    pressure: f64,
    points: u32,
    flags: u32,
) -> i32 {
    if flags > 3 {
        return -1;
    }
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|m| {
                m.add_face_pressure(
                    element as usize,
                    face as usize,
                    pressure,
                    points as usize,
                    flags & 1 != 0,
                    flags & 2 != 0,
                )
                .ok()
            })
            .and_then(|id| i32::try_from(id).ok())
            .unwrap_or(-1)
    })
}

/// One linear static step (`DoStaticLinear`) with the sparse LU of the mixed mesh.
#[no_mangle]
pub extern "C" fn hexa_mesh_static() -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.solve_static_linear().is_ok())
    })
}

/// Replay the compiled linearized implicit Euler step (`set_compiled_quirks`), which damps a force with a damping
/// Jacobian twice: 1 on, 0 off (the default adds `dt R v`). False for another value or without a mesh, which keep
/// the setting.
#[no_mangle]
pub extern "C" fn hexa_mesh_compiled_quirks(on: u32) -> bool {
    on <= 1
        && MESH.with_borrow_mut(|slot| {
            slot.as_mut().is_some_and(|m| {
                m.set_compiled_quirks(on == 1);
                true
            })
        })
}

/// One linearized implicit Euler step of `dt` seconds.
#[no_mangle]
pub extern "C" fn hexa_mesh_step(dt: f64) -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.step_chrono_implicit(dt).is_ok())
    })
}

/// Output: time, then position and velocity of every node.
#[no_mangle]
pub extern "C" fn hexa_mesh_state() -> usize {
    MESH.with_borrow(|slot| {
        let Some(m) = slot.as_ref() else { return 0 };
        let mut out = vec![m.time()];
        for id in 0..m.node_count() {
            if let (Some(p), Some(v)) = (m.position(id), m.velocity(id)) {
                out.extend([p.x, p.y, p.z, v.x, v.y, v.z]);
            }
        }
        publish(out)
    })
}

/// Elasticity matrix of `ChMaterialHexaANCF`. Input: density, E (3), nu (3),
/// G (3). Output: the 6 x 6 matrix, row-major. Zero means the material is invalid.
#[no_mangle]
pub extern "C" fn hexa_ancf_material() -> usize {
    let v = input();
    if v.len() != 10 {
        return 0;
    }
    match crate::hexa_ancf::MaterialHexaAncf::orthotropic(
        v[0],
        [v[1], v[2], v[3]],
        [v[4], v[5], v[6]],
        [v[7], v[8], v[9]],
    ) {
        Ok(m) => publish(m.stiffness().iter().flatten().copied()),
        Err(_) => 0,
    }
}
