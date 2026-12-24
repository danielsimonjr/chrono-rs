//! WebAssembly access to `crate::fea::node_load`, the loads of ChLoadsNodeXYZRot.h. Inputs are little-endian f64
//! values in the shared input buffer, with an exact count per call; results go to the shared output buffer. A node is
//! 13 values: position, rotation wxyz, velocity and the angular velocity in node axes. A count of zero means invalid
//! input. One bushing is kept; a rejected call keeps it and its plastic history.
use super::geometry::{DATA, INPUT};
use crate::{
    beam::euler::State,
    fea::node_load::{
        node_generalized_force, node_state, NodeBushing, NodeBushingLaw, NodeForce, Partner,
    },
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    physics::Body,
};
use std::cell::RefCell;

thread_local! {
    static BUSHING: RefCell<Option<(NodeBushing, bool)>> = const { RefCell::new(None) };
}

/// Input values of `node_bushing_init`: law, partner, frame, A, B, K, D, yield, neutral force, torque and frame.
const CREATE: usize = 2 + 7 + 13 + 13 + 36 + 36 + 3 + 3 + 3 + 7;

fn input(count: usize) -> Option<Vec<f64>> {
    INPUT
        .with_borrow(|bytes| {
            (bytes.len() == 8 * count).then(|| {
                bytes
                    .as_chunks::<8>()
                    .0
                    .iter()
                    .map(|c| f64::from_le_bytes(*c))
                    .collect::<Vec<_>>()
            })
        })
        .filter(|v| v.iter().all(|x| x.is_finite()))
}

fn publish(values: &[f64]) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend_from_slice(values);
        data.len()
    })
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

fn frame(v: &[f64]) -> Frame {
    Frame {
        position: vector(v),
        rotation: quat(&v[3..]),
    }
}

fn node(v: &[f64]) -> State {
    node_state(vector(v), quat(&v[3..]), vector(&v[7..]), vector(&v[10..]))
}

fn body(v: &[f64]) -> Option<Body> {
    let mut body = Body::new(1., vector(v)).ok()?;
    let rotation = quat(&v[3..]);
    body.orientation = rotation;
    body.velocity = vector(&v[7..]);
    body.angular_velocity = rotation.rotate(vector(&v[10..]));
    Some(body)
}

fn modulation(v: &[f64]) -> Option<Modulation> {
    Modulation::unpack(v[0], [v[1], v[2], v[3], v[4]])
}

/// `ChLoadNodeXYZRotForceAbs` after `Update(time)`. Input (22 values): base force, modulation kind (0 constant,
/// 1 ramp, 2 sine, 3 sine step) and four parameters as in `loads::Modulation`, time, node. Output: Q (6), GetForce.
#[no_mangle]
pub extern "C" fn node_load_force() -> usize {
    input(22)
        .and_then(|v| {
            let mut load = NodeForce::new(vector(&v));
            load.modulation = modulation(&v[3..8])?;
            let q = load.generalized(&node(&v[9..]), v[8])?;
            let f = load.force(v[8])?;
            let mut out = q.to_vec();
            out.extend([f.x, f.y, f.z]);
            Some(publish(&out))
        })
        .unwrap_or(0)
}

/// `ChLoadNodeXYZRot::ComputeQ` of a world force and torque. Input (19 values): node, force, torque. Output: Q (6).
#[no_mangle]
pub extern "C" fn node_load_generalized() -> usize {
    input(19)
        .and_then(|v| node_generalized_force(&node(&v), vector(&v[13..]), vector(&v[16..])))
        .map_or(0, |q| publish(&q))
}

fn law(kind: f64, k: [[f64; 6]; 6], d: [[f64; 6]; 6], y: Vec3) -> Option<NodeBushingLaw> {
    let diagonal =
        |m: &[[f64; 6]; 6], s: usize| Vec3::new(m[s][s], m[s + 1][s + 1], m[s + 2][s + 2]);
    let diagonal_only = |m: &[[f64; 6]; 6], n: usize| {
        (0..6).all(|i| (0..6).all(|j| m[i][j] == 0. || (i == j && i < n)))
    };
    let (rows, law) = match kind {
        0. => (
            3,
            NodeBushingLaw::Spherical {
                stiffness: diagonal(&k, 0),
                damping: diagonal(&d, 0),
            },
        ),
        1. => (
            3,
            NodeBushingLaw::Plastic {
                stiffness: diagonal(&k, 0),
                damping: diagonal(&d, 0),
                yield_force: y,
            },
        ),
        2. => (
            6,
            NodeBushingLaw::Mate {
                stiffness: diagonal(&k, 0),
                damping: diagonal(&d, 0),
                rotational_stiffness: diagonal(&k, 3),
                rotational_damping: diagonal(&d, 3),
            },
        ),
        3. => {
            return Some(NodeBushingLaw::Generic {
                stiffness: k,
                damping: d,
            })
        }
        _ => return None,
    };
    (diagonal_only(&k, rows) && diagonal_only(&d, rows) && (kind == 1. || y == Vec3::ZERO))
        .then_some(law)
}

/// Create the bushing. Input (`CREATE` = 123 values): law (0 spherical, 1 plastic, 2 mate, 3 generic), partner (0 node,
/// 1 body), world application frame, A, B, stiffness and damping matrices (row-major 6×6; the diagonal laws read the
/// diagonal and require zeros elsewhere), yield force (zero unless plastic), then the neutral force, torque and
/// displacement frame of the generic law (zero and identity otherwise). Returns true, or false and keeps the old bushing.
#[no_mangle]
pub extern "C" fn node_bushing_init() -> bool {
    let Some(v) = input(CREATE) else {
        return false;
    };
    let matrix = |s: usize| std::array::from_fn(|i| std::array::from_fn(|j| v[s + 6 * i + j]));
    let created = (|| {
        let law = law(v[0], matrix(35), matrix(71), vector(&v[107..]))?;
        let on_body = match v[1] {
            0. => false,
            1. => true,
            _ => return None,
        };
        let a = node(&v[9..]);
        let b_body = body(&v[22..])?;
        let b_node = node(&v[22..]);
        let partner = if on_body {
            Partner::Body(&b_body)
        } else {
            Partner::Node(&b_node)
        };
        let mut bushing = NodeBushing::new(law, frame(&v[2..]), &a, partner)?;
        let neutral = (vector(&v[110..]), vector(&v[113..]), frame(&v[116..]));
        if matches!(law, NodeBushingLaw::Generic { .. }) {
            bushing
                .set_neutral(neutral.0, neutral.1, neutral.2)
                .then_some(())?;
        } else if neutral != (Vec3::ZERO, Vec3::ZERO, Frame::IDENTITY) {
            return None;
        }
        Some((bushing, on_body))
    })();
    created.is_some_and(|b| {
        BUSHING.with(|cell| cell.replace(Some(b)));
        true
    })
}

/// Evaluate the bushing at A and B (26 values). `commit` 1 is `ComputeQ`, which moves a plastic history; 0 leaves it.
/// Output (35 values): Q (12), GetForce, GetTorque, GetPlasticDeformation after the call, GetAbsoluteFrameA and B.
#[no_mangle]
pub extern "C" fn node_bushing_evaluate(commit: u32) -> usize {
    let Some(v) = input(26).filter(|_| commit <= 1) else {
        return 0;
    };
    BUSHING
        .with_borrow_mut(|cell| {
            let (bushing, on_body) = cell.as_mut()?;
            let a = node(&v);
            let b_body = body(&v[13..])?;
            let b_node = node(&v[13..]);
            let partner = if *on_body {
                Partner::Body(&b_body)
            } else {
                Partner::Node(&b_node)
            };
            let e = if commit == 1 {
                bushing.evaluate(&a, partner)
            } else {
                bushing.response(&a, partner)
            }?;
            let p = bushing.plastic_deformation();
            let mut out = e.q.to_vec();
            for x in [e.force, e.torque, p, e.frame_a.position] {
                out.extend([x.x, x.y, x.z]);
            }
            let r = e.frame_a.rotation;
            out.extend([r.w, r.x, r.y, r.z]);
            let (x, r) = (e.frame_b.position, e.frame_b.rotation);
            out.extend([x.x, x.y, x.z, r.w, r.x, r.y, r.z]);
            Some(publish(&out))
        })
        .unwrap_or(0)
}

/// The code of a law at creation: 0 spherical, 1 plastic, 2 mate, 3 generic.
fn law_code(law: NodeBushingLaw) -> f64 {
    match law {
        NodeBushingLaw::Spherical { .. } => 0.,
        NodeBushingLaw::Plastic { .. } => 1.,
        NodeBushingLaw::Mate { .. } => 2.,
        NodeBushingLaw::Generic { .. } => 3.,
    }
}

fn with_bushing<R>(f: impl FnOnce(&mut NodeBushing) -> Option<R>) -> Option<R> {
    BUSHING.with_borrow_mut(|cell| f(&mut cell.as_mut()?.0))
}

/// The bushing (107 values): law (0 spherical, 1 plastic, 2 mate, 3 generic), stiffness and damping matrices
/// (row-major 6×6), yield force (zero unless plastic), application frames A and B in the axes of A and B
/// (position, rotation wxyz), neutral force, torque and displacement frame, plastic deformation and
/// `SupportsCheckpoint`.
#[no_mangle]
pub extern "C" fn node_bushing_query() -> usize {
    with_bushing(|b| {
        let law = b.law();
        let (k, d, y) = law.matrices();
        let mut out = vec![law_code(law)];
        out.extend(k.iter().chain(&d).flatten());
        let y = y.unwrap_or(Vec3::ZERO);
        let (fa, fb) = b.application_frames();
        let (nf, nt, nd) = b.neutral();
        let p = b.plastic_deformation();
        out.extend([y.x, y.y, y.z]);
        for f in [fa, fb] {
            let (x, r) = (f.position, f.rotation);
            out.extend([x.x, x.y, x.z, r.w, r.x, r.y, r.z]);
        }
        out.extend([nf.x, nf.y, nf.z, nt.x, nt.y, nt.z]);
        out.extend([nd.position.x, nd.position.y, nd.position.z]);
        out.extend([nd.rotation.w, nd.rotation.x, nd.rotation.y, nd.rotation.z]);
        out.extend([p.x, p.y, p.z, b.supports_checkpoint() as u8 as f64]);
        Some(publish(&out))
    })
    .unwrap_or(0)
}

/// Change the bushing: `what` 0 sets the law of the same kind from the stiffness and damping matrices and the yield
/// force (75 values, read as at creation), 1 the application frames A and B (14), 2 the neutral force, torque and
/// displacement frame of the generic law (13). Returns false and keeps the bushing for a rejected change.
#[no_mangle]
pub extern "C" fn node_bushing_set(what: u32) -> bool {
    let count = [75, 14, 13];
    let Some(v) = count.get(what as usize).and_then(|&n| input(n)) else {
        return false;
    };
    with_bushing(|b| {
        let ok = match what {
            0 => {
                let matrix =
                    |s: usize| std::array::from_fn(|i| std::array::from_fn(|j| v[s + 6 * i + j]));
                b.set_law(law(
                    law_code(b.law()),
                    matrix(0),
                    matrix(36),
                    vector(&v[72..]),
                )?)
            }
            1 => b.set_application_frames(frame(&v), frame(&v[7..])),
            _ => b.set_neutral(vector(&v), vector(&v[3..]), frame(&v[6..])),
        };
        ok.then_some(())
    })
    .is_some()
}

/// `SupportsCheckpoint` of `ChLoadNodeXYZRotForceAbs`: 1.
#[no_mangle]
pub extern "C" fn node_load_supports_checkpoint() -> u32 {
    NodeForce::new(Vec3::ZERO).supports_checkpoint() as u32
}
