//! WebAssembly access to the node-to-node loads of ChLoadsNodeXYZ (`crate::loads::NodeSpring`, `NodeBushing` and
//! `node_force`).
use super::geometry::{DATA, INPUT};
use crate::{
    loads::{node_force, node_pair_loads, Modulation, NodeBushing, NodeSpring},
    math::Vec3,
};

/// A law code and its parameters: 0 constant(a), 1 ramp(a, b), 2 sine(a, b, c, d), 3 sine step(a, b, c, d).
fn law(code: f64, p: &[f64]) -> Option<Modulation> {
    Some(match code {
        0. => Modulation::Constant(p[0]),
        1. => Modulation::Ramp {
            intercept: p[0],
            slope: p[1],
        },
        2. => Modulation::Sine {
            amplitude: p[0],
            frequency_hz: p[1],
            phase: p[2],
            shift: p[3],
        },
        3. => Modulation::SineStep {
            start: p[0],
            from: p[1],
            end: p[2],
            to: p[3],
        },
        _ => return None,
    })
}

/// Input: 25 f64 values: twelve parameters, node A position, node B position, node A velocity, node B velocity and
/// the time. `kind` 0 is the spring (K, R, d0), 1 the bushing (per axis a law code 0, 1 or 2 with two parameters,
/// then the damping xyz), 2 the absolute node force (base xyz, a law code 0 to 3 and four parameters, at the time).
/// Output: the loads on nodes A and B (kind 2: the force and zeros). Returns 6, or 0 for invalid input.
#[no_mangle]
pub extern "C" fn node_load_evaluate(kind: u32) -> usize {
    let v: Vec<f64> = INPUT.with_borrow(|bytes| {
        if bytes.len() != 25 * 8 {
            return Vec::new();
        }
        bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect()
    });
    if v.len() != 25 {
        return 0;
    }
    let vec = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
    let (p, relative, rate) = (&v[..12], vec(12) - vec(15), vec(18) - vec(21));
    let loads = match kind {
        0 => NodeSpring {
            stiffness: p[0],
            damping: p[1],
            rest_length: p[2],
        }
        .force(relative, rate)
        .map(node_pair_loads),
        1 => (|| {
            let mut force = [Modulation::Constant(0.); 3];
            for (i, f) in force.iter_mut().enumerate() {
                let code = p[3 * i];
                if !matches!(code, 0. | 1. | 2.) {
                    return None;
                }
                *f = law(code, &[p[3 * i + 1], p[3 * i + 2], 0., 0.])?;
            }
            let bushing = NodeBushing {
                force,
                damping: vec(9),
            };
            bushing.force(relative, rate).map(node_pair_loads)
        })(),
        2 => law(p[3], &p[4..8])
            .and_then(|m| node_force(vec(0), m, v[24]))
            .map(|f| [f, Vec3::ZERO]),
        _ => None,
    };
    let Some([a, b]) = loads else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([a.x, a.y, a.z, b.x, b.y, b.z]);
        data.len()
    })
}
