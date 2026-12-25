use super::{
    cosserat::{read_inertia, read_plasticity, SECTION},
    DATA,
};
use crate::{
    beam::{
        cosserat::{
            iga::{Acceleration, Iga, Krm, Motion, Node, Options},
            Inertia, Section,
        },
        euler::Load,
    },
    bspline::Basis,
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;

thread_local! {
    static MOTION:RefCell<Option<Motion>>=const{RefCell::new(None)};
    static BEAM:RefCell<Option<Iga>>=const{RefCell::new(None)};
}

fn frame(&[x, y, z, w, i, j, k]: &[f64; 7]) -> Frame {
    Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(w, i, j, k),
    }
}

struct Definition {
    reference: Vec<Frame>,
    knots: Option<Vec<f64>>,
    section: Section,
    inertia: Inertia,
    options: Options,
}

fn definition(
    n: usize,
    degree: usize,
    points: usize,
    flags: u32,
    kind: u32,
    data: &[f64],
) -> Option<Definition> {
    if !(2..=Motion::MAX_NODES).contains(&n) || degree == 0 || degree >= n || flags > 31 {
        return None;
    }
    let curve = flags & 16 != 0;
    let (references, tail) = data.split_at_checked(if curve { 3 * (n + 1) } else { 7 * n })?;
    let (knots, tail) = if flags & 1 != 0 {
        let (values, tail) = tail.split_at_checked(n + degree + 1)?;
        (Some(values.to_vec()), tail)
    } else {
        (None, tail)
    };
    let reference = if curve {
        let (controls, &[x, y, z]) = references.split_last_chunk::<3>()?;
        let controls = controls
            .as_chunks::<3>()
            .0
            .iter()
            .map(|&[x, y, z]| Vec3::new(x, y, z))
            .collect::<Vec<_>>();
        let basis = Basis::new(degree, n, knots.clone())?;
        Motion::spline_frames(&controls, &basis, Vec3::new(x, y, z))?
    } else {
        references
            .as_chunks::<7>()
            .0
            .iter()
            .map(frame)
            .collect::<Vec<_>>()
    };
    let (section, inertia, options) = material(points, flags, kind, tail)?;
    Some(Definition {
        reference,
        knots,
        section,
        inertia,
        options,
    })
}

fn material(
    points: usize,
    flags: u32,
    kind: u32,
    tail: &[f64],
) -> Option<(Section, Inertia, Options)> {
    let (plasticity, tail) = if flags & 2 != 0 {
        let (parameters, tail) = tail.split_first_chunk::<20>()?;
        (Some(read_plasticity(parameters)?), tail)
    } else {
        (None, tail)
    };
    let options = Options {
        integration_points: (points != 0).then_some(points),
        gyroscopic: flags & 4 != 0,
        lumped_mass: flags & 8 != 0,
        plasticity,
    };
    let inertia = read_inertia(kind, tail)?;
    let section = SECTION.with_borrow(Clone::clone)?;
    Some((section, inertia, options))
}

fn create(n: usize, points: usize, flags: u32, kind: u32, data: &[f64]) -> Option<Iga> {
    if !(2..=20).contains(&n) || flags > 15 {
        return None;
    }
    let d = definition(n, n - 1, points, flags, kind, data)?;
    Iga::new(&d.reference, d.knots, d.section, d.inertia, d.options)
}

#[no_mangle]
pub extern "C" fn iga_beam(n: usize, points: usize, flags: u32, kind: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        let Some(beam) = create(n, points, flags, kind, data) else {
            return 0;
        };
        data.clear();
        data.extend([beam.length(), beam.mass(), beam.integration_points() as f64]);
        data.extend_from_slice(beam.basis().knots());
        BEAM.with_borrow_mut(|slot| *slot = Some(beam));
        data.len()
    })
}

fn nodes(beam: &Iga, data: &[f64]) -> Option<Vec<Node>> {
    if data.len() != 13 * (beam.basis().degree() + 1) {
        return None;
    }
    data.as_chunks::<13>()
        .0
        .iter()
        .map(|row| {
            let (pose, &[vx, vy, vz, wx, wy, wz]) = row.split_last_chunk::<6>()?;
            Some(Node {
                frame: frame(pose.try_into().ok()?),
                velocity: Vec3::new(vx, vy, vz),
                spin: Vec3::new(wx, wy, wz),
            })
        })
        .collect()
}

/// Queries at `eta` for the nodes in DATA: section position and quaternion, displacement and rotation vector, six strains,
/// then force and torque (absent for a span with a plasticity law).
#[no_mangle]
pub extern "C" fn iga_section(eta: f64) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(beam) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            let Some(nodes) = nodes(beam, data) else {
                return 0;
            };
            let (Some(f), Some([u, turn]), Some(strain)) = (
                beam.section_frame(&nodes, eta),
                beam.section_displacement(&nodes, eta),
                beam.section_deformation(&nodes, eta),
            ) else {
                return 0;
            };
            let (p, q) = (f.position, f.rotation);
            data.clear();
            data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            data.extend([u.x, u.y, u.z, turn.x, turn.y, turn.z]);
            data.extend(strain);
            if let Some([f, t]) = beam.section_force_torque(&nodes, eta) {
                data.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            data.len()
        })
    })
}

/// The section of the span (`GetSection`): stiffness and damping matrices, row by row, and the mass per length.
#[no_mangle]
pub extern "C" fn iga_section_law() -> usize {
    BEAM.with_borrow(|slot| {
        let Some(beam) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            data.clear();
            for matrix in [beam.section().stiffness(), beam.section().damping()] {
                data.extend_from_slice(matrix.as_flattened());
            }
            data.push(beam.mass_per_length());
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_forces(commit: u32) -> usize {
    BEAM.with_borrow_mut(|slot| {
        let Some(beam) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            let Some(nodes) = nodes(beam, data) else {
                return 0;
            };
            let Some(response) = (match commit {
                0 => beam.trial(&nodes),
                1 => beam.advance(&nodes),
                _ => None,
            }) else {
                return 0;
            };
            data.clear();
            for load in response.loads {
                let (f, t) = (load.force, load.torque);
                data.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            for p in response.points {
                data.extend(p.strain);
                data.extend(p.stress);
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_checkpoint(restore: u32) -> usize {
    BEAM.with_borrow_mut(|slot| {
        let Some(beam) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            match restore {
                0 => *data = beam.checkpoint(),
                1 => {
                    if beam.restore(data).is_none() {
                        return 0;
                    }
                }
                _ => return 0,
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_gravity(x: f64, y: f64, z: f64) -> usize {
    BEAM.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(beam) = slot else { return 0 };
            let Some(nodes) = nodes(beam, data) else {
                return 0;
            };
            let Some(loads) = beam.gravity(&nodes, Vec3::new(x, y, z)) else {
                return 0;
            };
            data.clear();
            for load in loads {
                let (f, t) = (load.force, load.torque);
                data.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            data.len()
        })
    })
}

// The node records can be followed by world linear and local angular
// acceleration triples for every node. Inertia flags match cosserat_inertia.
#[no_mangle]
pub extern "C" fn iga_krm(
    stiffness: f64,
    damping: f64,
    mass: f64,
    delta: f64,
    flags: u32,
) -> usize {
    use crate::beam::cosserat::InertiaOptions;
    if flags > 7 {
        return 0;
    }
    BEAM.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(beam) = slot else { return 0 };
            let n = beam.basis().degree() + 1;
            let Some((input, extra)) = data.split_at_checked(13 * n) else {
                return 0;
            };
            if !extra.is_empty() && extra.len() != 6 * n {
                return 0;
            }
            let Some(nodes) = nodes(beam, input) else {
                return 0;
            };
            let a = extra
                .as_chunks::<6>()
                .0
                .iter()
                .map(|&[x, y, z, i, j, k]| Acceleration {
                    linear: Vec3::new(x, y, z),
                    angular: Vec3::new(i, j, k),
                })
                .collect::<Vec<_>>();
            let inertia = InertiaOptions {
                damping: flags & 1 != 0,
                stiffness: flags & 2 != 0,
                numerical: flags & 4 != 0,
            };
            let Some(h) = beam.krm(
                &nodes,
                &a,
                Krm {
                    stiffness,
                    damping,
                    mass,
                    delta,
                    inertia,
                },
            ) else {
                return 0;
            };
            *data = h;
            data.len()
        })
    })
}

// Fixed indices, reference frames (flag 16 replaces frames with control
// points and a Y direction suggestion), optional global knots and plastic law,
// followed by the same inertia packet as iga_beam.
#[no_mangle]
pub extern "C" fn iga_motion(
    n: usize,
    degree: usize,
    points: usize,
    flags: u32,
    kind: u32,
    count: usize,
) -> usize {
    if n > Motion::MAX_NODES || count > n || degree > Motion::MAX_DEGREE {
        return 0;
    }
    DATA.with_borrow_mut(|data| {
        let Some((ids, input)) = data.split_at_checked(count) else {
            return 0;
        };
        if ids
            .iter()
            .any(|&x| x < 0. || x >= n as f64 || x.fract() != 0.)
        {
            return 0;
        }
        let fixed = ids.iter().map(|&x| x as usize).collect::<Vec<_>>();
        let Some(d) = definition(n, degree, points, flags, kind, input) else {
            return 0;
        };
        let Some(basis) = Basis::new(degree, n, d.knots) else {
            return 0;
        };
        let Some(motion) =
            Motion::new(&d.reference, basis, d.section, d.inertia, d.options, &fixed)
        else {
            return 0;
        };
        data.clear();
        data.extend_from_slice(motion.basis().knots());
        MOTION.with_borrow_mut(|slot| *slot = Some(motion));
        data.len()
    })
}

// Same material packet as iga_motion, without any geometry fields.
#[no_mangle]
pub extern "C" fn iga_motion_span(index: usize, points: usize, flags: u32, kind: u32) -> bool {
    if flags & !14 != 0 {
        return false;
    }
    MOTION.with_borrow_mut(|slot| {
        let Some(motion) = slot else { return false };
        DATA.with_borrow(|data| {
            let Some((section, inertia, options)) = material(points, flags, kind, data) else {
                return false;
            };
            motion.set_span(index, section, inertia, options).is_some()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_motion_state() -> usize {
    MOTION.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(motion) = slot else { return 0 };
            data.clear();
            data.push(motion.time());
            for ((node, reaction), a) in motion
                .nodes()
                .iter()
                .zip(motion.reactions())
                .zip(motion.accelerations())
            {
                let Frame {
                    position: p,
                    rotation: q,
                } = node.frame;
                data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
                for v in [
                    node.velocity,
                    node.spin,
                    a.linear,
                    a.angular,
                    reaction.force,
                    reaction.torque,
                ] {
                    data.extend([v.x, v.y, v.z]);
                }
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_motion_history(index: usize) -> usize {
    MOTION.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(span) = slot.as_ref().and_then(|m| m.spans().get(index)) else {
                return 0;
            };
            *data = span.checkpoint();
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_motion_step(dt: f64, delta: f64) -> bool {
    iga_motion_step_supported(dt, delta, 0)
}

#[no_mangle]
pub extern "C" fn iga_motion_step_supported(dt: f64, delta: f64, count: usize) -> bool {
    MOTION
        .with_borrow_mut(|slot| {
            let motion = slot.as_mut()?;
            let (gravity, loads, supports) = super::euler::step_input(count, motion.nodes().len())?;
            motion.step_with_supports(dt, gravity, &loads, &supports, delta)
        })
        .is_some()
}

#[no_mangle]
pub extern "C" fn iga_motion_support_power(node: usize) -> f64 {
    MOTION.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|m| m.support_power(node))
            .unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn iga_motion_frame(index: usize, eta: f64) -> usize {
    MOTION.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(Frame {
                position: p,
                rotation: q,
            }) = slot.as_ref().and_then(|m| m.frame(index, eta))
            else {
                return 0;
            };
            data.clear();
            data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn iga_motion_load(index: usize, eta: f64, distributed: u32) -> usize {
    MOTION.with_borrow(|slot| {
        DATA.with_borrow_mut(|data| {
            let Some(motion) = slot else { return 0 };
            let &[x, y, z, i, j, k] = data.as_slice() else {
                return 0;
            };
            let load = Load {
                force: Vec3::new(x, y, z),
                torque: Vec3::new(i, j, k),
            };
            let loads = match distributed {
                0 => {
                    let Some(p) = motion.point_load(index, eta, load) else {
                        return 0;
                    };
                    data.clear();
                    data.extend([p.jacobian, p.volume_jacobian]);
                    p.loads
                }
                1 if eta == 0. => {
                    let Some(loads) = motion.distributed_load(index, load) else {
                        return 0;
                    };
                    data.clear();
                    loads
                }
                _ => return 0,
            };
            for load in loads {
                let (f, t) = (load.force, load.torque);
                data.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
            }
            data.len()
        })
    })
}
