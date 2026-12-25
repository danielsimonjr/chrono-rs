//! WebAssembly access to the ANCF shell of `crate::shell_ancf`
//! (`ChElementShellANCF_3423`, `ChMaterialShellANCF`). One element and one
//! mesh live in each instance. Arrays cross the boundary as little-endian f64
//! values in the shared input buffer; results are read from the shared output
//! buffer. A count of zero means the call failed and left the stored state
//! unchanged.
//!
//! A layer is described by 13 values: thickness, fibre angle, material kind
//! (0 isotropic from `E_x` and `nu_xy`, 1 orthotropic), density, three
//! moduli, three Poisson ratios and three shear moduli. The 24 coordinates of
//! an element are the position and the slope of its nodes A, B, C and D.
use super::geometry::{DATA, INPUT};
use crate::shell_ancf::{Element, Error, Layer, Material, Mesh};
use std::cell::RefCell;

thread_local! {
    static ELEMENT: RefCell<Option<Element>> = const { RefCell::new(None) };
    static MESH: RefCell<Option<Mesh>> = const { RefCell::new(None) };
}

pub(super) fn input() -> Vec<f64> {
    INPUT.with_borrow(|bytes| {
        bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect()
    })
}

pub(super) fn code(error: Error) -> i32 {
    match error {
        Error::InvalidMaterial => 1,
        Error::InvalidLayer => 2,
        Error::InvalidGeometry => 3,
        Error::InvalidInput => 4,
        Error::Degenerate => 5,
        Error::NotEvaluated => 6,
        Error::NumericalFailure => 7,
        Error::SolveFailed => 8,
    }
}

pub(super) fn publish(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

pub(super) fn take<'a>(data: &mut &'a [f64], n: usize) -> Option<&'a [f64]> {
    let (head, rest) = data.split_at_checked(n)?;
    *data = rest;
    Some(head)
}

fn material(kind: f64, rho: f64, v: &[f64]) -> Result<Material, Error> {
    match kind {
        0. => Material::isotropic(rho, v[0], v[3]),
        1. => Material::orthotropic(
            rho,
            [v[0], v[1], v[2]],
            [v[3], v[4], v[5]],
            [v[6], v[7], v[8]],
        ),
        _ => Err(Error::InvalidMaterial),
    }
}

pub(super) fn layers(data: &mut &[f64], count: usize) -> Result<Vec<Layer>, Error> {
    let mut out = Vec::new();
    for _ in 0..count {
        let v = take(data, 13).ok_or(Error::InvalidLayer)?;
        out.push(Layer {
            thickness: v[0],
            angle: v[1],
            material: material(v[2], v[3], &v[4..13])?,
        });
    }
    Ok(out)
}

pub(super) fn flat<const C: usize>(m: &[[f64; C]]) -> Vec<f64> {
    m.iter().flatten().copied().collect()
}

fn build(data: &mut &[f64], layer_count: usize, reference: &[f64]) -> Result<Element, Error> {
    let head = take(data, 3).ok_or(Error::InvalidGeometry)?;
    let reference: &[f64; 24] = reference.try_into().map_err(|_| Error::InvalidGeometry)?;
    let l = layers(data, layer_count)?;
    Element::new(reference, head[0], head[1], &l, head[2])
}

/// Evaluate a material. Input: density, `E` (3), `nu` (3), `G` (3). Output: the
/// 6 x 6 matrix of elastic coefficients.
#[no_mangle]
pub extern "C" fn ancf_shell_material(kind: u32) -> usize {
    let values = input();
    let Some((rho, rest)) = values.split_first() else {
        return 0;
    };
    if rest.len() != 9 {
        return 0;
    }
    material(f64::from(kind), *rho, rest).map_or(0, |m| publish(flat(m.matrix())))
}

/// Create the current element. Input: the 24 reference coordinates, then
/// `len_x`, `len_y`, the damping coefficient and the layers. Returns zero or an
/// error number.
#[no_mangle]
pub extern "C" fn ancf_shell_create(layer_count: usize) -> i32 {
    let values = input();
    let mut data = values.as_slice();
    let Some(reference) = take(&mut data, 24) else {
        return code(Error::InvalidGeometry);
    };
    match build(&mut data, layer_count, reference) {
        Ok(element) => {
            ELEMENT.with_borrow_mut(|slot| *slot = Some(element));
            0
        }
        Err(e) => code(e),
    }
}

/// Input: coordinates (24) and velocities (24). Evaluates and stores them.
/// Output: internal forces (24), the stiffness, damping and mass matrices
/// (24 x 24 each) and the EAS parameters of every layer.
#[no_mangle]
pub extern "C" fn ancf_shell_state() -> usize {
    let values = input();
    let (Some(x), Some(v)) = (
        values
            .get(..24)
            .and_then(|s| <&[f64; 24]>::try_from(s).ok()),
        values
            .get(24..48)
            .and_then(|s| <&[f64; 24]>::try_from(s).ok()),
    ) else {
        return 0;
    };
    ELEMENT.with_borrow_mut(|slot| {
        let Some(e) = slot.as_mut() else { return 0 };
        let Ok(forces) = e.internal_forces(x, v) else {
            return 0;
        };
        let (Ok(k), Ok(r), Ok(m)) = (e.krm(1., 0., 0.), e.krm(0., 1., 0.), e.krm(0., 0., 1.))
        else {
            return 0;
        };
        let mut out = forces.to_vec();
        out.extend(flat(&k));
        out.extend(flat(&r));
        out.extend(flat(&m));
        out.extend(flat(e.eas_parameters()));
        publish(out)
    })
}

/// Output: `Kfactor K + Rfactor R + Mfactor M` for the stored state.
#[no_mangle]
pub extern "C" fn ancf_shell_krm(k_factor: f64, r_factor: f64, m_factor: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        e.krm(k_factor, r_factor, m_factor)
            .map_or(0, |h| publish(flat(&h)))
    })
}

/// Output: the generalised gravity force (24).
#[no_mangle]
pub extern "C" fn ancf_shell_gravity(gx: f64, gy: f64, gz: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .map_or(0, |e| publish(e.gravity_forces([gx, gy, gz])))
    })
}

/// Output: shape functions (8), their derivatives along the three directions
/// (8 each) and the determinant of the reference gradient.
#[no_mangle]
pub extern "C" fn ancf_shell_shape(x: f64, y: f64, z: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        let mut out = e.shape_functions(x, y, z).to_vec();
        out.extend(e.shape_derivative_x(x, y, z));
        out.extend(e.shape_derivative_y(x, y, z));
        out.extend(e.shape_derivative_z(x, y));
        out.push(e.reference_jacobian(x, y, z));
        publish(out)
    })
}

/// Input: the coordinates (24), then the force and moment (6). Output: the
/// generalised force (24) and the area factor (`volume` zero) or the
/// determinant of the Jacobian (`volume` non-zero).
#[no_mangle]
pub extern "C" fn ancf_shell_load(u: f64, v: f64, w: f64, volume: u32) -> usize {
    let values = input();
    let (Some(x), Some(f)) = (
        values
            .get(..24)
            .and_then(|s| <&[f64; 24]>::try_from(s).ok()),
        values
            .get(24..30)
            .and_then(|s| <&[f64; 6]>::try_from(s).ok()),
    ) else {
        return 0;
    };
    ELEMENT.with_borrow(|slot| {
        let Some(e) = slot.as_ref() else { return 0 };
        let result = if volume != 0 {
            e.volume_load(x, u, v, w, f)
        } else {
            e.surface_load(x, u, v, f)
        };
        result.map_or(0, |(q, det)| {
            publish(q.into_iter().chain(std::iter::once(det)))
        })
    })
}

/// Input: the coordinates (24). Output: the unit normal at `(u, v)`.
#[no_mangle]
pub extern "C" fn ancf_shell_normal(u: f64, v: f64) -> usize {
    let values = input();
    let Some(x) = values
        .get(..24)
        .and_then(|s| <&[f64; 24]>::try_from(s).ok())
    else {
        return 0;
    };
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|e| e.normal(u, v, x).ok())
            .map_or(0, publish)
    })
}

/// Output: strain (6) and stress (6) of a layer at a point of the stored state.
#[no_mangle]
pub extern "C" fn ancf_shell_section(layer: usize, x: f64, y: f64, z: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|e| e.section_strain_stress([x, y, z], layer).ok())
            .map_or(0, |(strain, stress)| {
                publish(strain.into_iter().chain(stress))
            })
    })
}

fn section_op(
    e: &Element,
    op: u32,
    u: f64,
    v: f64,
    quirks: bool,
    data: &[f64],
) -> Option<Vec<f64>> {
    let coordinates = || <&[f64; 24]>::try_from(data).ok();
    let quirky = || e.clone().with_compiled_quirks(quirks);
    match op {
        0 => Some(e.nodal_masses().to_vec()),
        1 => Some(e.section_point(coordinates()?, u, v).ok()?.to_vec()),
        2 => {
            let (p, q) = e.section_frame(coordinates()?, u, v).ok()?;
            Some(p.into_iter().chain([q.w, q.x, q.y, q.z]).collect())
        }
        3 => {
            let d = quirky().section_displacement(coordinates()?, u, v).ok()?;
            Some(d.as_flattened().to_vec())
        }
        4 => {
            let (rates, incoming) = data.split_first_chunk::<24>()?;
            let incoming = incoming.try_into().ok()?;
            let w = quirky().section_velocity_norm(rates, u, v, incoming).ok()?;
            Some(w.to_vec())
        }
        5 => Some(vec![e.deflection(coordinates()?).ok()?]),
        6 => Some(e.internal_state()),
        _ => None,
    }
}

/// Queries of the element at `(u, v)`. `op` 0: the mass of every node. 1: the position, 2: position and quaternion, 3:
/// displacement and rotation vector of the section; input: the coordinates (24). 4: the velocity of the point; input: the
/// rates (24) and the vector that `compiled_quirks` adds to. 5: the deflection; input: the coordinates. 6: the checkpoint
/// block of the enhanced strain parameters.
#[no_mangle]
pub extern "C" fn ancf_shell_section_query(op: u32, u: f64, v: f64, compiled_quirks: u32) -> usize {
    let values = input();
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .filter(|_| compiled_quirks <= 1)
            .and_then(|e| section_op(e, op, u, v, compiled_quirks == 1, &values))
            .map_or(0, publish)
    })
}

/// Input: a block of `ancf_shell_section_query` with `op` 6. Loads it into the element.
#[no_mangle]
pub extern "C" fn ancf_shell_load_state() -> bool {
    let values = input();
    ELEMENT.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|e| e.load_internal_state(&values).is_ok())
    })
}

/// Output: density, thickness, `len_x`, `len_y` and the number of layers.
#[no_mangle]
pub extern "C" fn ancf_shell_properties() -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref().map_or(0, |e| {
            publish([
                e.density(),
                e.thickness(),
                e.length_x(),
                e.length_y(),
                e.layer_count() as f64,
            ])
        })
    })
}

/// Create an empty mesh that feels the given gravity acceleration.
#[no_mangle]
pub extern "C" fn ancf_shell_mesh_new(gx: f64, gy: f64, gz: f64) -> bool {
    Mesh::new(6, [gx, gy, gz]).is_ok_and(|m| {
        MESH.with_borrow_mut(|slot| *slot = Some(m));
        true
    })
}

/// Input: coordinates (6), velocities (6) and the applied force (3). Returns
/// the node number, or -1.
#[no_mangle]
pub extern "C" fn ancf_shell_mesh_node(fixed: u32) -> i32 {
    let values = input();
    if values.len() != 15 {
        return -1;
    }
    MESH.with_borrow_mut(|slot| {
        let Some(m) = slot.as_mut() else { return -1 };
        let Ok(id) = m.add_node(&values[..6], &values[6..12], fixed != 0) else {
            return -1;
        };
        if m.set_force(id, [values[12], values[13], values[14]])
            .is_err()
        {
            return -1;
        }
        id as i32
    })
}

/// Input: `len_x`, `len_y`, the damping coefficient and the layers. The element
/// is set up on the current coordinates of its nodes. Returns the element
/// number, or a negative error number.
#[no_mangle]
pub extern "C" fn ancf_shell_mesh_element(
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    layer_count: usize,
) -> i32 {
    let values = input();
    let mut data = values.as_slice();
    MESH.with_borrow_mut(|slot| {
        let Some(mesh) = slot.as_mut() else {
            return -code(Error::InvalidInput);
        };
        let ids = [a, b, c, d];
        let built = mesh
            .gather(&ids)
            .and_then(|reference| build(&mut data, layer_count, &reference));
        match built.and_then(|e| mesh.add_element(&ids, e)) {
            Ok(id) => id as i32,
            Err(e) => -code(e),
        }
    })
}

/// One linear static step from the current state.
#[no_mangle]
pub extern "C" fn ancf_shell_mesh_static() -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.solve_static_linear().is_ok())
    })
}

/// Replay the compiled linearized implicit Euler step (`set_compiled_quirks`), which damps a force with a damping
/// Jacobian twice: 1 on, 0 off (the default adds `dt R v`). False for another value or without a mesh, which keep
/// the setting.
#[no_mangle]
pub extern "C" fn ancf_shell_mesh_compiled_quirks(on: u32) -> bool {
    on <= 1
        && MESH.with_borrow_mut(|slot| {
            slot.as_mut().is_some_and(|m| {
                m.set_compiled_quirks(on == 1);
                true
            })
        })
}

/// One step of the linearized implicit Euler integrator.
#[no_mangle]
pub extern "C" fn ancf_shell_mesh_step(dt: f64) -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.step_chrono_implicit(dt).is_ok())
    })
}

/// Input: velocities (6). Sets the velocities of a node. Returns false on failure.
#[no_mangle]
pub extern "C" fn ancf_shell_mesh_velocity(id: usize) -> bool {
    let values = input();
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.set_velocity(id, &values).is_ok())
    })
}

/// Output: time, then the coordinates (6) and velocities (6) of every node.
#[no_mangle]
pub extern "C" fn ancf_shell_mesh_state() -> usize {
    MESH.with_borrow(|slot| {
        let Some(m) = slot.as_ref() else { return 0 };
        let mut out = vec![m.time()];
        for id in 0..m.node_count() {
            if let Some((x, v)) = m.node(id) {
                out.extend_from_slice(x);
                out.extend_from_slice(v);
            }
        }
        publish(out)
    })
}
