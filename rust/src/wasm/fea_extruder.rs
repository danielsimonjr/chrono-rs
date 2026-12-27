//! `ChExtruderBeamEuler` and `ChExtruderBeamIGA` over the shared number buffer, one for each instance.
use super::{
    fea_step::{id_result, with_mesh},
    geometry::{Input, DATA},
};
use crate::{
    ancf_core::Error,
    beam::{
        cosserat::{Damping, Inertia, Section},
        euler::{self, MemberSection, Shape},
    },
    fea::builder::{BeamExtruder, ExtrudedNode, ExtrudedSection, Extrusion, MeshExtruder},
    math::{Quat, Vec3},
};
use std::cell::RefCell;

thread_local! {
    static EXTRUDER: RefCell<Option<BeamExtruder>> = const { RefCell::new(None) };
    /// The extruders of the mesh of `fea_step_new`.
    static ON_MESH: RefCell<Vec<MeshExtruder>> = const { RefCell::new(Vec::new()) };
}

fn publish(out: Vec<f64>) -> usize {
    let count = out.len();
    DATA.set(out);
    count
}

fn vector(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn quaternion(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}

/// The most extruders of one mesh.
const MAX_ON_MESH: usize = 64;

/// Drop the extruders of the old mesh.
pub(super) fn forget_meshes() {
    ON_MESH.with_borrow_mut(Vec::clear);
}

/// The layout of an order from element length, speed, position and rotation of the outlet.
fn layout(order: usize, values: &[f64; 9], compiled_quirks: bool) -> Option<BeamExtruder> {
    let &[length, speed, x, y, z, qw, qx, qy, qz] = values;
    let outlet = (Vec3::new(x, y, z), Quat::new(qw, qx, qy, qz));
    match order {
        0 => BeamExtruder::euler(length, outlet, speed, compiled_quirks),
        _ => BeamExtruder::iga(order, length, outlet, speed, compiled_quirks),
    }
}

fn numbers(step: &Extrusion) -> Vec<f64> {
    let element = step.element.map_or(-1., |i| i as f64);
    let mut out = vec![step.node as f64, element, step.moved.len() as f64];
    out.extend(step.moved.iter().chain(&step.changed).map(|&i| i as f64));
    out
}

/// Put an extruder with its ground, first node and motor in the mesh of `fea_step_new`, from `mesh_values`: the numbers
/// of [`fea_extruder_new`], then the diameter (m), density (kg/m³), Young's and shear moduli (Pa) and the
/// stiffness-proportional damping (s) of a round section. Returns its index, or `-code` with the mesh unchanged.
#[no_mangle]
pub extern "C" fn fea_step_extruder(order: usize, compiled_quirks: bool) -> i32 {
    let input = Input::take();
    let add = || {
        let (values, section) = input.split_first_chunk::<9>()?;
        let &[diameter, density, young, shear, beta] = section else {
            return None;
        };
        let layout = layout(order, values, compiled_quirks)?;
        let shape = Shape::Circular { diameter };
        let section = if order == 0 {
            let section = euler::Section {
                shape,
                density,
                young,
                shear,
                alpha: 0.,
                beta,
            };
            ExtrudedSection::Euler(MemberSection::Homogeneous(section, Default::default()))
        } else {
            let damping = Damping::Rayleigh(beta);
            let section = Section::solid(shape, young, shear, Default::default(), damping)?;
            let inertia = Inertia::solid(shape, density)?;
            ExtrudedSection::Iga(Box::new((section, inertia, Default::default())))
        };
        Some((layout, section))
    };
    let made = add();
    id_result(with_mesh(|mesh| {
        let (layout, section) = made.ok_or(Error::InvalidInput)?;
        ON_MESH.with_borrow_mut(|all| {
            if all.len() >= MAX_ON_MESH {
                return Err(Error::InvalidInput);
            }
            all.push(MeshExtruder::new(mesh, layout, section)?);
            Ok(all.len() - 1)
        })
    }))
}

/// `Update` of the extruder `id` of the mesh after a step. Returns `-code` with the mesh unchanged, 0 when nothing was
/// added, else the count of the numbers of [`fea_extruder_update`].
#[no_mangle]
pub extern "C" fn fea_step_extruder_update(id: usize) -> i32 {
    id_result(with_mesh(|mesh| {
        ON_MESH.with_borrow_mut(|all| {
            let extruder = all.get_mut(id).ok_or(Error::InvalidInput)?;
            let step = extruder.update(mesh)?;
            Ok(step.map_or(0, |s| publish(numbers(&s))))
        })
    }))
}

/// Leave the fixed node of the ground and the link of the motor of the extruder `id`, the count of its nodes, its nodes
/// and its elements in the mesh. Returns the count of numbers, 0 for a missing extruder.
#[no_mangle]
pub extern "C" fn fea_step_extruder_get(id: usize) -> usize {
    ON_MESH.with_borrow(|all| {
        let Some(e) = all.get(id) else { return 0 };
        let (ground, motor) = e.support();
        let mut out = vec![ground, motor, e.nodes().len()];
        out.extend(e.nodes().iter().chain(e.elements()));
        publish(out.into_iter().map(|i| i as f64).collect())
    })
}

/// Make the extruder of an order (0: Euler beams) from `mesh_values`: element length, speed, position and rotation of
/// the outlet. Returns false, with the old extruder kept, for refused numbers.
#[no_mangle]
pub extern "C" fn fea_extruder_new(order: usize, compiled_quirks: bool) -> bool {
    let input = Input::take();
    let Ok(values) = input[..].try_into() else {
        return false;
    };
    let made = layout(order, values, compiled_quirks);
    let ok = made.is_some();
    if ok {
        EXTRUDER.set(made);
    }
    ok
}

/// `SetContact` with the radius of the contact spheres.
#[no_mangle]
pub extern "C" fn fea_extruder_set_contact(radius: f64) -> bool {
    EXTRUDER.with_borrow_mut(|e| e.as_mut().and_then(|e| e.set_contact(radius)).is_some())
}

/// `Update` with the position of the newest node. Returns -1 when refused and 0 when nothing was added. Otherwise
/// leaves the new node, the new element (-1: none), the count of moved nodes, these, and the changed elements, and
/// returns the count of numbers.
#[no_mangle]
pub extern "C" fn fea_extruder_update(x: f64, y: f64, z: f64) -> i32 {
    EXTRUDER.with_borrow_mut(|e| {
        let step = match e.as_mut().map(|e| e.update(Vec3::new(x, y, z))) {
            Some(Ok(Some(step))) => step,
            Some(Ok(None)) => return 0,
            _ => return -1,
        };
        publish(numbers(&step)) as i32
    })
}

/// Leave one part of the extruder and return its count of numbers, 0 when it is not there. `what` 0: the counts of
/// nodes and elements, the node, position, rotation, offset and speed of the motor, the contact radius (0: no cloud)
/// and the count of contact nodes; 1: position, rotation, velocity and reference position of the node `index`; 2: the
/// nodes, then the knots of the element `index`; 3: the contact nodes.
#[no_mangle]
pub extern "C" fn fea_extruder_get(what: u32, index: usize) -> usize {
    EXTRUDER.with_borrow(|e| {
        let read = || {
            let e = e.as_ref()?;
            Some(match what {
                0 => {
                    let (m, contact) = (e.motor(), e.contact());
                    let mut out = vec![e.nodes().len() as f64, e.elements().len() as f64];
                    out.push(m.node as f64);
                    out.extend(vector(m.position));
                    out.extend(quaternion(m.rotation));
                    out.extend([m.offset, m.speed]);
                    out.extend(contact.map_or([0.; 2], |(r, n)| [r, n.len() as f64]));
                    out
                }
                1 => {
                    let ExtrudedNode {
                        position,
                        rotation,
                        velocity,
                        reference,
                    } = *e.nodes().get(index)?;
                    let mut out = vector(position).to_vec();
                    out.extend(quaternion(rotation));
                    out.extend(vector(velocity));
                    out.extend(vector(reference));
                    out
                }
                2 => {
                    let e = e.elements().get(index)?;
                    let nodes = e.nodes.iter().map(|&n| n as f64);
                    nodes.chain(e.knots.iter().copied()).collect()
                }
                3 => e.contact()?.1.iter().map(|&n| n as f64).collect(),
                _ => return None,
            })
        };
        read().map_or(0, publish)
    })
}
