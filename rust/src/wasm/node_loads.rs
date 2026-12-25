//! WebAssembly access to the loads of ChLoadsNodeXYZ: the laws `crate::loads::NodeSpring`, `NodeBushing` and `node_force`,
//! and the load object `crate::loads::NodeLoad`.
use super::geometry::{index, DATA, INPUT};
use super::load_hooks::{body_loadable, flag, vec3, MAX_SYSTEM};
use super::loaders::{nodes, Reader};
use crate::{
    loads::{
        node_force, node_pair_loads, Modulation, NodeBushing, NodeForceFn, NodeLaw, NodeLoad,
        NodeSpring,
    },
    math::{Frame, Quat, Vec3},
};
use std::sync::{Arc, Mutex};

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

/// The law of a record: 0 the absolute force (force, a modulation of 5 values), 1 the spring (K, R, rest length), 2 the
/// bushing (a modulation for each axis, damping), 3 `custom`.
fn node_law(code: f64, p: &[f64; 18], custom: NodeForceFn) -> Option<NodeLaw> {
    let modulation = |i: usize| Modulation::unpack(p[i], [p[i + 1], p[i + 2], p[i + 3], p[i + 4]]);
    Some(match code {
        0. => NodeLaw::Absolute {
            base: vec3(p),
            modulation: modulation(3)?,
        },
        1. => NodeLaw::Spring(NodeSpring {
            stiffness: p[0],
            damping: p[1],
            rest_length: p[2],
        }),
        2. => NodeLaw::Bushing(NodeBushing {
            force: [modulation(0)?, modulation(5)?, modulation(10)?],
            damping: vec3(&p[15..]),
        }),
        3. => NodeLaw::Custom(custom),
        _ => return None,
    })
}

/// A load after its update at the time of the record, and the rest of the record.
fn updated<'a>(d: &'a [f64], custom: NodeForceFn) -> Option<(NodeLoad, Reader<'a>)> {
    let mut r = Reader(d);
    let &[kind, law, stiff, quirks, time, own_frame] = r.take(6)? else {
        return None;
    };
    let own_frame = flag(own_frame)?;
    let (position, q) = (r.vec3()?, r.take(4)?);
    let law = node_law(law, r.take(18)?.try_into().ok()?, custom)?;
    let mut on = nodes(&mut r, 1 + usize::from(kind == 1.), kind == 3.)?.0;
    let mut load = match kind {
        0. | 3. => NodeLoad::on_node(on.pop()?, law),
        1. => {
            let b = on.pop()?;
            NodeLoad::between_nodes(on.pop()?, b, law)
        }
        2. => {
            let body = body_loadable(r.take(21)?.try_into().ok()?)?;
            NodeLoad::on_body(on.pop()?, body, law)
        }
        _ => None,
    }?;
    if own_frame {
        load.set_application_frame_b(Frame {
            position,
            rotation: Quat::new(q[0], q[1], q[2], q[3]),
        })?;
    }
    load.set_compiled_quirks(flag(quirks)?);
    load.set_stiff(flag(stiff)?);
    load.update(time)?;
    Some((load, r))
}

/// `NodeLoad`, a load object of ChLoadsNodeXYZ.h, after `Update`. The values buffer has: kind (0 one node, 1 two nodes, 2 a
/// node and a body, 3 one node with a slope), law, stiff, compiled quirks, time, 1 for an own application frame and that
/// frame (7), 18 law values (see `node_law`), the nodes (position, the slope of kind 3, velocity, the slope rate of kind 3,
/// reference position, offset, free), the body (21 values of
/// `load_hooks`), then the length of the residual (0 for none), its factor and the K, R and M factors of the KRM block, and for the
/// law 3 the forces of the samples (3 each).
///
/// `op` 0 gives the samples at which that law is evaluated: 6 values each, position and velocity. `op` 1 gives the
/// numbers of position and velocity coordinates, stiff, `SupportsCheckpoint`, the application frame (7), the absolute
/// frame with its velocity and world angular velocity (13; zeros without a body), GetForce, the force in the axes of the
/// frame, Q, the residual, and for a stiff load K, R, M and the KRM block. Returns the number of values, or -1.
#[no_mangle]
pub extern "C" fn node_load_object(op: u32) -> i32 {
    let answer = DATA.with_borrow(|d| match op {
        0 => {
            let samples = Arc::new(Mutex::new(Vec::new()));
            let seen = samples.clone();
            let probe: NodeForceFn = Arc::new(move |x, v| {
                if let Ok(mut s) = seen.lock() {
                    s.extend([x.x, x.y, x.z, v.x, v.y, v.z]);
                }
                Vec3::ZERO
            });
            let (_, mut rest) = updated(d, probe)?;
            rest.take(5)?;
            rest.0.is_empty().then_some(())?;
            let out = samples.lock().ok()?.clone();
            Some(out)
        }
        1 => {
            // The length of the record of `updated` for each kind.
            let head = match d.first()? {
                0. => 42,
                1. => 53,
                2. => 63,
                3. => 48,
                _ => return None,
            };
            let mut rest = Reader(d.get(head..)?);
            let &[size, c, kf, rf, mf] = rest.take(5)? else {
                return None;
            };
            // The answers of the caller in the order of the samples; one too many or too few is refused.
            let used = Arc::new(Mutex::new(0));
            let next = used.clone();
            let forces = rest.0.to_vec();
            let count = forces.len();
            let answers: NodeForceFn = Arc::new(move |_, _| {
                let Ok(mut at) = next.lock() else {
                    return Vec3::new(f64::NAN, 0., 0.);
                };
                *at += 3;
                forces
                    .get(*at - 3..*at)
                    .map_or(Vec3::new(f64::NAN, 0., 0.), vec3)
            });
            let (load, _) = updated(d, answers)?;
            (*used.lock().ok()? == count).then_some(())?;
            let hooks = load.load();
            let flags = [load.is_stiff(), load.supports_checkpoint()];
            let mut out = vec![
                hooks.num_coords_pos_level() as f64,
                hooks.num_coords_vel_level() as f64,
            ];
            out.extend(flags.map(|b| f64::from(u8::from(b))));
            match (load.application_frame_b(), load.absolute_frame_b()) {
                (Some(local), Some(world)) => {
                    for f in [local, world.frame] {
                        let (p, q) = (f.position, f.rotation);
                        out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
                    }
                    for v in [world.velocity, world.angular_velocity] {
                        out.extend([v.x, v.y, v.z]);
                    }
                }
                _ => out.extend([0.; 20]),
            }
            for v in [load.force(), load.local_force()] {
                out.extend([v.x, v.y, v.z]);
            }
            out.extend(hooks.q());
            let size = index(size).filter(|&n| n <= MAX_SYSTEM)?;
            let mut residual = vec![0.; size];
            if size > 0 {
                hooks.load_residual_f(&mut residual, c)?;
            }
            out.extend(residual);
            if let Some(j) = hooks.jacobians() {
                for m in [&j.k, &j.r, &j.m] {
                    out.extend(m);
                }
                out.extend(hooks.load_krm(kf, rf, mf)?);
            }
            Some(out)
        }
        _ => None,
    });
    let Some(out) = answer.filter(|v| v.iter().all(|x| x.is_finite())) else {
        return -1;
    };
    let n = out.len() as i32;
    DATA.set(out);
    n
}
