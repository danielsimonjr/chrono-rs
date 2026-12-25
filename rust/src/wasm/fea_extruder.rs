//! `ChExtruderBeamEuler` and `ChExtruderBeamIGA` over the shared number buffer, one for each instance.
use super::geometry::{Input, DATA};
use crate::fea::builder::{BeamExtruder, ExtrudedNode};
use crate::math::{Quat, Vec3};
use std::cell::RefCell;

thread_local! {
    static EXTRUDER: RefCell<Option<BeamExtruder>> = const { RefCell::new(None) };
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

/// Make the extruder of an order (0: Euler beams) from `mesh_values`: element length, speed, position and rotation of
/// the outlet. Returns false, with the old extruder kept, for refused numbers.
#[no_mangle]
pub extern "C" fn fea_extruder_new(order: usize, compiled_quirks: bool) -> bool {
    let input = Input::take();
    let &[length, speed, x, y, z, qw, qx, qy, qz] = &input[..] else {
        return false;
    };
    let outlet = (Vec3::new(x, y, z), Quat::new(qw, qx, qy, qz));
    let made = match order {
        0 => BeamExtruder::euler(length, outlet, speed, compiled_quirks),
        _ => BeamExtruder::iga(order, length, outlet, speed, compiled_quirks),
    };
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
        let element = step.element.map_or(-1., |i| i as f64);
        let mut out = vec![step.node as f64, element, step.moved.len() as f64];
        out.extend(step.moved.iter().chain(&step.changed).map(|&i| i as f64));
        publish(out) as i32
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
