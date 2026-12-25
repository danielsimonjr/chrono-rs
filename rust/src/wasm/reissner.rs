//! WebAssembly access to the Reissner shell of `crate::shell_reissner`
//! (`ChElementShellReissner4`, `ChMaterialShellReissner`). One element and one
//! mesh live in each instance. Arrays cross the boundary as little-endian f64
//! values in the shared input buffer; results are read from the shared output
//! buffer. A count of zero means the call failed and left the stored state
//! unchanged.
//!
//! A layer is described by thickness, fibre angle, elasticity kind (0
//! isotropic, 1 orthotropic, 2 orthotropic of an isotropic solid, 3 generic),
//! eight parameters `p`, density and damping `beta` (13 values), followed by
//! the 144 matrix values for kind 3. A node state is position (3), quaternion
//! w x y z (4), velocity (3) and angular velocity in the node frame (3).
use super::geometry::{DATA, INPUT};
use crate::{
    math::{Quat, Vec3},
    shell_reissner::{
        Elasticity, Element, Error, InternalData, Layer, Material, Mesh, Node, Plasticity,
        StressCap, EAS_DOFS, RETURN_ITERATIONS, RETURN_TOLERANCE,
    },
};
use std::cell::RefCell;

struct Current {
    element: Element,
    nodes: [Node; 4],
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

fn code(error: Error) -> i32 {
    match error {
        Error::InvalidMaterial => 1,
        Error::InvalidLayer => 2,
        Error::InvalidGeometry => 3,
        Error::InvalidInput => 4,
        Error::Degenerate => 5,
        Error::NumericalFailure => 6,
        Error::SolveFailed => 7,
    }
}

fn publish(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

fn flat<const C: usize>(m: &[[f64; C]]) -> Vec<f64> {
    m.iter().flatten().copied().collect()
}

fn take<'a>(data: &mut &'a [f64], n: usize) -> Option<&'a [f64]> {
    let (head, rest) = data.split_at_checked(n)?;
    *data = rest;
    Some(head)
}

fn elasticity(kind: f64, p: &[f64], data: &mut &[f64]) -> Result<Elasticity, Error> {
    match kind {
        0. => Elasticity::isotropic(p[0], p[2], p[6], p[7]),
        1. => Elasticity::orthotropic(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]),
        2. => Elasticity::orthotropic_isotropic(p[0], p[2], p[6], p[7]),
        3. => {
            let values = take(data, 144).ok_or(Error::InvalidMaterial)?;
            let mut m = [[0.; 12]; 12];
            for (row, chunk) in m.iter_mut().zip(values.chunks(12)) {
                row.copy_from_slice(chunk);
            }
            Elasticity::generic(m)
        }
        _ => Err(Error::InvalidMaterial),
    }
}

fn material(
    kind: f64,
    p: &[f64],
    density: f64,
    damping: f64,
    data: &mut &[f64],
) -> Result<Material, Error> {
    let e = elasticity(kind, p, data)?;
    Material::new(density, e, (damping > 0.).then_some(damping))
}

fn layers(data: &mut &[f64], count: usize) -> Result<Vec<Layer>, Error> {
    let mut out = Vec::new();
    for _ in 0..count {
        let head = take(data, 13).ok_or(Error::InvalidLayer)?;
        out.push(Layer {
            thickness: head[0],
            angle: head[1],
            material: material(head[2], &head[3..11], head[11], head[12], data)?,
        });
    }
    Ok(out)
}

fn node(v: &[f64]) -> Node {
    Node {
        position: Vec3::new(v[0], v[1], v[2]),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
        velocity: Vec3::new(v[7], v[8], v[9]),
        angular_velocity: Vec3::new(v[10], v[11], v[12]),
    }
}

fn nodes(data: &mut &[f64]) -> Option<[Node; 4]> {
    let v = take(data, 52)?;
    Some(std::array::from_fn(|i| node(&v[13 * i..13 * i + 13])))
}

fn node_values(n: &Node) -> [f64; 13] {
    [
        n.position.x,
        n.position.y,
        n.position.z,
        n.rotation.w,
        n.rotation.x,
        n.rotation.y,
        n.rotation.z,
        n.velocity.x,
        n.velocity.y,
        n.velocity.z,
        n.angular_velocity.x,
        n.angular_velocity.y,
        n.angular_velocity.z,
    ]
}

/// Evaluate a layer material. Input: parameters `p` (8), density, damping,
/// `z_inf`, `z_sup`, angle, strain (12), strain rate (12), then the matrix for
/// kind 3. Output: stress (12), tangent matrix (144), damping stress (12) and damping matrix (144).
#[no_mangle]
pub extern "C" fn reissner_material(kind: u32) -> usize {
    let values = input();
    let mut data = values.as_slice();
    let Some(head) = take(&mut data, 5 + 8) else {
        return 0;
    };
    let (p, rest) = head.split_at(8);
    let (Some(strain), Some(rate)) = (take(&mut data, 12), take(&mut data, 12)) else {
        return 0;
    };
    let Ok(mut m) = material(f64::from(kind), p, rest[0], rest[1], &mut data) else {
        return 0;
    };
    let (z_inf, z_sup, angle) = (rest[2], rest[3], rest[4]);
    let (Ok(strain), Ok(rate)): (Result<[f64; 12], _>, Result<[f64; 12], _>) =
        (strain.try_into(), rate.try_into())
    else {
        return 0;
    };
    let mut out = m.stress(&strain, z_inf, z_sup, angle).to_vec();
    out.extend(flat(&m.stiffness(z_inf, z_sup, angle)));
    out.extend(m.damping_stress(&rate, z_inf, z_sup, angle));
    out.extend(flat(&m.damping_matrix(z_inf, z_sup, angle)));
    publish(out)
}

/// `ChMaterialShellReissner` with the plasticity [StressCap] (`SetPlasticity`).
/// Input: parameters `p` (8), density, damping, `z_inf`, `z_sup`, angle,
/// yield norm, hardening, `has_data` (0 or 1), accumulated flow, strain (12),
/// then the matrix for kind 3. Output: stress (12), `has_data`, the updated
/// accumulated flow, the plastic flag of `ComputeStressWithReturnMapping`
/// (0 without data), the tangent (144), then the accumulated flow of
/// `CreatePlasticityData`, `nr_yeld_tolerance` and `nr_yeld_maxiters`.
#[no_mangle]
pub extern "C" fn reissner_plastic(kind: u32) -> usize {
    let values = input();
    let mut data = values.as_slice();
    let (Some(head), Some(strain)) = (take(&mut data, 17), take(&mut data, 12)) else {
        return 0;
    };
    let (p, rest) = head.split_at(8);
    let has_data = match rest[7] {
        0. => false,
        1. => true,
        _ => return 0,
    };
    let (Ok(m), Some(cap)) = (
        material(f64::from(kind), p, rest[0], rest[1], &mut data),
        StressCap::new(rest[5], rest[6]),
    ) else {
        return 0;
    };
    let Ok(strain) = <[f64; 12]>::try_from(strain) else {
        return 0;
    };
    let (z_inf, z_sup, angle) = (rest[2], rest[3], rest[4]);
    let point = InternalData {
        accumulated: rest[8],
    };
    if !data.is_empty() || !point.accumulated.is_finite() {
        return 0;
    }
    let state = has_data.then_some(&point);
    let Ok((stress, updated)) = m.stress_with(Some(&cap), &strain, state, z_inf, z_sup, angle)
    else {
        return 0;
    };
    let plastic = match state {
        Some(d) => match cap.return_mapping(m.elasticity(), &strain, d, z_inf, z_sup, angle) {
            Ok((_, _, flag)) => flag,
            Err(_) => return 0,
        },
        None => false,
    };
    let Ok(k) = m.stiffness_with(Some(&cap), &strain, state, z_inf, z_sup, angle) else {
        return 0;
    };
    let mut out = stress.to_vec();
    out.extend([
        f64::from(u8::from(has_data)),
        updated.map_or(0., |d| d.accumulated),
        f64::from(u8::from(plastic)),
    ]);
    out.extend(flat(&k));
    out.extend([
        cap.create_data().accumulated,
        RETURN_TOLERANCE,
        RETURN_ITERATIONS as f64,
    ]);
    publish(out)
}

/// Create the current element. Input: the four reference node states (52
/// values), then the layers. A non-zero `has_bottom` gives the z level of the
/// bottom of the first layer; otherwise the stack is centred. Returns zero or
/// an error number.
#[no_mangle]
pub extern "C" fn reissner_create(layer_count: usize, has_bottom: u32, z_bottom: f64) -> i32 {
    let values = input();
    let mut data = values.as_slice();
    let Some(reference) = nodes(&mut data) else {
        return code(Error::InvalidGeometry);
    };
    let built = layers(&mut data, layer_count)
        .and_then(|l| Element::new(&reference, l, (has_bottom != 0).then_some(z_bottom)));
    match built {
        Ok(element) => {
            ELEMENT.with_borrow_mut(|slot| {
                *slot = Some(Current {
                    element,
                    nodes: reference,
                });
            });
            0
        }
        Err(e) => code(e),
    }
}

/// Input: the four node states. Evaluates and stores them. Output: internal
/// forces (24), then the stiffness, damping and mass matrices (24 x 24 each).
#[no_mangle]
pub extern "C" fn reissner_state() -> usize {
    let values = input();
    let mut data = values.as_slice();
    let Some(state) = nodes(&mut data) else {
        return 0;
    };
    ELEMENT.with_borrow_mut(|slot| {
        let Some(c) = slot.as_mut() else { return 0 };
        let Ok(forces) = c.element.internal_forces(&state) else {
            return 0;
        };
        let Ok(m) = c.element.matrices(&state) else {
            return 0;
        };
        c.nodes = state;
        let mut out = forces.to_vec();
        out.extend(flat(&m.stiffness));
        out.extend(flat(&m.damping));
        out.extend(flat(&m.mass));
        publish(out)
    })
}

/// Output: `Kfactor K + Rfactor R + Mfactor M` for the stored state.
#[no_mangle]
pub extern "C" fn reissner_krm(k_factor: f64, r_factor: f64, m_factor: f64) -> usize {
    ELEMENT.with_borrow_mut(|slot| {
        let Some(c) = slot.as_mut() else { return 0 };
        c.element
            .krm(&c.nodes, k_factor, r_factor, m_factor)
            .map_or(0, |h| publish(flat(&h)))
    })
}

/// Output: shape functions (4), their derivatives along the first and second
/// direction (4 + 4), and the unit normal (3) for the stored state.
#[no_mangle]
pub extern "C" fn reissner_shape(x: f64, y: f64) -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(c) = slot.as_ref() else { return 0 };
        let n = crate::shell_reissner::shape_functions([x, y]);
        let d = crate::shell_reissner::shape_derivatives([x, y]);
        let normal = c.element.normal(&c.nodes, x, y);
        let mut out = n.to_vec();
        out.extend(d.iter().map(|v| v[0]));
        out.extend(d.iter().map(|v| v[1]));
        out.extend([normal.x, normal.y, normal.z]);
        publish(out)
    })
}

/// Input: the four node states. Output: the average rotation (4), the Gauss points (12), the node points (12) and the
/// number of enhanced strain parameters. The stored state stays.
#[no_mangle]
pub extern "C" fn reissner_points() -> usize {
    let values = input();
    let mut data = values.as_slice();
    let Some(state) = nodes(&mut data).filter(|_| data.is_empty()) else {
        return 0;
    };
    ELEMENT.with_borrow(|slot| {
        let Some(c) = slot.as_ref() else { return 0 };
        let e = &c.element;
        let (Ok(q), Ok(gauss), Ok(corners)) = (
            e.average_rotation(&state),
            e.gauss_points(&state),
            e.node_points(&state),
        ) else {
            return 0;
        };
        let mut out = vec![q.w, q.x, q.y, q.z];
        out.extend(gauss.iter().chain(&corners).flat_map(|p| [p.x, p.y, p.z]));
        out.push(EAS_DOFS as f64);
        publish(out)
    })
}

/// Input: the four node states, then nothing or, for the compiled results, the velocity that the output argument of
/// `EvaluateSectionVelNorm` holds. Output: point (3), rotation (4), displacement (3), rotation vector (3), velocity (3).
#[no_mangle]
pub extern "C" fn reissner_section(u: f64, v: f64) -> usize {
    let values = input();
    let mut data = values.as_slice();
    let Some(state) = nodes(&mut data) else {
        return 0;
    };
    let quirks = match *data {
        [] => None,
        [x, y, z] => Some(Vec3::new(x, y, z)),
        _ => return 0,
    };
    ELEMENT.with_borrow(|slot| {
        let Some(Ok(s)) = slot
            .as_ref()
            .map(|c| c.element.section(&state, u, v, quirks))
        else {
            return 0;
        };
        let q = s.rotation;
        let mut out = vec![s.point.x, s.point.y, s.point.z, q.w, q.x, q.y, q.z];
        for p in [s.displacement, s.rotation_vector, s.velocity] {
            out.extend([p.x, p.y, p.z]);
        }
        publish(out)
    })
}

/// Input: the four node states, which become the state of zero strain (`SetAsNeutral`). Returns zero or an error number.
#[no_mangle]
pub extern "C" fn reissner_neutral(compiled_quirks: bool) -> i32 {
    let values = input();
    let mut data = values.as_slice();
    let Some(state) = nodes(&mut data).filter(|_| data.is_empty()) else {
        return code(Error::InvalidGeometry);
    };
    ELEMENT.with_borrow_mut(|slot| {
        let Some(c) = slot.as_mut() else {
            return code(Error::InvalidInput);
        };
        c.element
            .set_as_neutral(&state, compiled_quirks)
            .map_or_else(code, |()| 0)
    })
}

/// Input: force and torque (6). Output: surface load (24), its Jacobian, volume load (24), its Jacobian.
#[no_mangle]
pub extern "C" fn reissner_load(u: f64, v: f64) -> usize {
    let values = input();
    let Ok(f) = <[f64; 6]>::try_from(values.as_slice()) else {
        return 0;
    };
    ELEMENT.with_borrow(|slot| {
        let Some(c) = slot.as_ref() else { return 0 };
        let (q2, d2) = c.element.nodal_load(u, v, &f, false);
        let (q3, d3) = c.element.nodal_load(u, v, &f, true);
        let mut out = q2.to_vec();
        out.push(d2);
        out.extend(q3);
        out.push(d3);
        publish(out)
    })
}

/// Output: thickness, average density, side lengths along the first and second direction.
#[no_mangle]
pub extern "C" fn reissner_properties() -> usize {
    ELEMENT.with_borrow(|slot| {
        let Some(c) = slot.as_ref() else { return 0 };
        let e = &c.element;
        publish([e.thickness(), e.density(), e.length_x(), e.length_y()])
    })
}

/// Output: the layer strain (12) at a Gauss point of the last evaluated state.
#[no_mangle]
pub extern "C" fn reissner_strain(point: usize) -> usize {
    ELEMENT.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|c| c.element.strain(point))
            .map_or(0, publish)
    })
}

#[no_mangle]
pub extern "C" fn reissner_mesh_new() -> bool {
    MESH.with_borrow_mut(|slot| *slot = Some(Mesh::new()));
    true
}

/// Input: the node state (13 values). Returns the node number, or -1.
#[no_mangle]
pub extern "C" fn reissner_mesh_node(fixed: u32) -> i32 {
    let values = input();
    if values.len() != 13 {
        return -1;
    }
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|m| m.add_node(node(&values), fixed != 0).ok())
            .map_or(-1, |id| id as i32)
    })
}

/// Input: the layers. The element is set up on the current node states.
/// Returns the element number, or a negative error number.
#[no_mangle]
pub extern "C" fn reissner_mesh_element(
    a: usize,
    b: usize,
    c: usize,
    d: usize,
    layer_count: usize,
    has_bottom: u32,
    z_bottom: f64,
) -> i32 {
    let values = input();
    let mut data = values.as_slice();
    MESH.with_borrow_mut(|slot| {
        let Some(mesh) = slot.as_mut() else {
            return -code(Error::InvalidInput);
        };
        let ids = [a, b, c, d];
        let mut reference = Vec::new();
        for &id in &ids {
            match mesh.node(id) {
                Some(n) => reference.push(n),
                None => return -code(Error::InvalidInput),
            }
        }
        let Ok(reference) = <[Node; 4]>::try_from(reference) else {
            return -code(Error::InvalidInput);
        };
        let built = layers(&mut data, layer_count)
            .and_then(|l| Element::new(&reference, l, (has_bottom != 0).then_some(z_bottom)))
            .and_then(|e| mesh.add_element(ids, e));
        match built {
            Ok(id) => id as i32,
            Err(e) => -code(e),
        }
    })
}

#[no_mangle]
pub extern "C" fn reissner_mesh_load(
    id: usize,
    fx: f64,
    fy: f64,
    fz: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut().is_some_and(|m| {
            m.set_load(id, Vec3::new(fx, fy, fz), Vec3::new(tx, ty, tz))
                .is_ok()
        })
    })
}

#[no_mangle]
pub extern "C" fn reissner_mesh_velocity(
    id: usize,
    vx: f64,
    vy: f64,
    vz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
) -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut().is_some_and(|m| {
            m.set_velocity(id, Vec3::new(vx, vy, vz), Vec3::new(wx, wy, wz))
                .is_ok()
        })
    })
}

#[no_mangle]
pub extern "C" fn reissner_mesh_static() -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.solve_static_linear().is_ok())
    })
}

/// Replay the compiled linearized implicit Euler step (`set_compiled_quirks`), which damps a force with a damping
/// Jacobian twice: 1 on, 0 off (the default adds `dt R v`). False for another value or without a mesh, which keep
/// the setting.
#[no_mangle]
pub extern "C" fn reissner_mesh_compiled_quirks(on: u32) -> bool {
    on <= 1
        && MESH.with_borrow_mut(|slot| {
            slot.as_mut().is_some_and(|m| {
                m.set_compiled_quirks(on == 1);
                true
            })
        })
}

#[no_mangle]
pub extern "C" fn reissner_mesh_step(dt: f64) -> bool {
    MESH.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.step_chrono_implicit(dt).is_ok())
    })
}

/// Output: time, then the 13 state values of every node.
#[no_mangle]
pub extern "C" fn reissner_mesh_state() -> usize {
    MESH.with_borrow(|slot| {
        let Some(m) = slot.as_ref() else { return 0 };
        let mut out = vec![m.time()];
        for id in 0..m.node_count() {
            if let Some(n) = m.node(id) {
                out.extend(node_values(&n));
            }
        }
        publish(out)
    })
}
