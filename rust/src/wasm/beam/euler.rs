use super::DATA;
use crate::{
    beam::{
        euler::{
            GenericSection, Hinge, HingeSpring, Load, Member, MemberOptions, MemberSection, Motion,
            OffsetHinge, Section, Shape, Support,
        },
        Section as Placement, SectionMass,
    },
    math::{Frame, Quat, Vec3},
};
use std::cell::RefCell;

thread_local! {
    static BEAM:RefCell<Option<Motion>>=const{RefCell::new(None)};
}

fn index(x: f64) -> Option<usize> {
    (x >= 0. && x < Motion::MAX_NODES as f64 && x.fract() == 0.).then_some(x as usize)
}

fn clamps(n: usize, tail: &[f64]) -> Option<Vec<usize>> {
    if tail.len() > n + 1 {
        return None;
    }
    tail.iter().copied().map(index).collect()
}

fn create(data: &[f64], offset: bool) -> Option<Motion> {
    let (&[ax, ay, az, bx, by, bz, x, y, z, count], rest) = data.split_first_chunk::<10>()?;
    let (start, end, up, n) = (
        Vec3::new(ax, ay, az),
        Vec3::new(bx, by, bz),
        Vec3::new(x, y, z),
        index(count)?,
    );
    let (section, tail) = read_section(rest, offset)?;
    let fixed = clamps(n, tail)?;
    match section {
        MemberSection::Homogeneous(s, p) => Motion::with_placement(start, end, up, n, s, p, &fixed),
        MemberSection::Generic(s) => Motion::new_generic(start, end, up, n, s, &fixed),
    }
}

fn read_section(rest: &[f64], offset: bool) -> Option<(MemberSection, &[f64])> {
    let (placement, rest) = if offset {
        let (&[rotation, cy, cz, sy, sz], tail) = rest.split_first_chunk::<5>()?;
        (
            Placement {
                rotation,
                centroid: [cy, cz],
                shear_center: [sy, sz],
            },
            tail,
        )
    } else {
        (Placement::default(), rest)
    };
    if offset && matches!(rest.first(), Some(2. | 3.)) {
        let (&[kind, ea, gj, eiy, eiz, mu, polar, my, mz, alpha, beta], tail) =
            rest.split_first_chunk::<11>()?;
        let (transverse_inertia_per_length, tail) = if kind == 3. {
            let (moments, rest) = tail.split_first_chunk::<3>()?;
            (Some(*moments), rest)
        } else {
            (None, tail)
        };
        let mass = SectionMass {
            mass_per_length: mu,
            polar_inertia_per_length: polar,
            mass_center: [my, mz],
            transverse_inertia_per_length,
        };
        return Some((
            MemberSection::Generic(GenericSection {
                ea,
                gj,
                eiy,
                eiz,
                placement,
                mass,
                alpha,
                beta,
            }),
            tail,
        ));
    }
    let (&[kind, width, height, density, young, shear, alpha, beta], tail) =
        rest.split_first_chunk::<8>()?;
    let shape = match kind {
        0. if height == 0. => Shape::Circular { diameter: width },
        1. => Shape::Rectangular {
            width_y: width,
            width_z: height,
        },
        _ => return None,
    };
    Some((
        MemberSection::Homogeneous(
            Section {
                shape,
                density,
                young,
                shear,
                alpha,
                beta,
            },
            placement,
        ),
        tail,
    ))
}

fn assemble(
    data: &[f64],
    count: usize,
    members: usize,
    hinges: usize,
    offset: bool,
) -> Option<Motion> {
    if hinges >= count
        || !(2..=Motion::MAX_NODES).contains(&count)
        || !(1..=Motion::MAX_MEMBERS).contains(&members)
    {
        return None;
    }
    let (frames, mut rest) = data.split_at_checked(7 * count)?;
    let nodes = frames
        .as_chunks::<7>()
        .0
        .iter()
        .map(|&[x, y, z, w, i, j, k]| Frame {
            position: Vec3::new(x, y, z),
            rotation: Quat::new(w, i, j, k),
        })
        .collect::<Vec<_>>();
    let mut elements = Vec::with_capacity(members);
    for _ in 0..members {
        let (&[a, b, x, y, z], tail) = rest.split_first_chunk::<5>()?;
        let (section, next) = read_section(tail, true)?;
        elements.push(Member {
            nodes: [index(a)?, index(b)?],
            up: Vec3::new(x, y, z),
            section,
        });
        rest = next;
    }
    // The offset ABI appends a position flag and optional XYZ per
    // hinge. Keep the original six-number centered encoding intact.
    let mut joints = Vec::with_capacity(hinges);
    for _ in 0..hinges {
        let (&[a, b, w, i, j, k], tail) = rest.split_first_chunk::<6>()?;
        let joint = Hinge {
            nodes: [index(a)?, index(b)?],
            rotation: Quat::new(w, i, j, k),
        };
        rest = tail;
        if offset {
            let (&flag, tail) = rest.split_first()?;
            rest = tail;
            if flag == 1. {
                let (&[x, y, z], tail) = rest.split_first_chunk::<3>()?;
                rest = tail;
                joints.push(OffsetHinge {
                    nodes: joint.nodes,
                    frame: Frame {
                        position: Vec3::new(x, y, z),
                        rotation: joint.rotation,
                    },
                });
                continue;
            }
            if flag != 0. {
                return None;
            }
        }
        joints.push(joint.centered(&nodes)?);
    }
    Motion::assemble_offset_hinged(&nodes, &elements, &clamps(count - 1, rest)?, &joints)
}

#[no_mangle]
pub extern "C" fn euler_frame_init(count: usize, members: usize) -> bool {
    euler_frame_init_hinged(count, members, 0)
}

#[no_mangle]
pub extern "C" fn euler_frame_init_hinged(count: usize, members: usize, hinges: usize) -> bool {
    frame_init(count, members, hinges, false)
}

#[no_mangle]
pub extern "C" fn euler_frame_init_offset(count: usize, members: usize, hinges: usize) -> bool {
    frame_init(count, members, hinges, true)
}

fn frame_init(count: usize, members: usize, hinges: usize, offset: bool) -> bool {
    let Some(motion) = DATA.with_borrow(|data| assemble(data, count, members, hinges, offset))
    else {
        return false;
    };
    BEAM.with_borrow_mut(|slot| *slot = Some(motion));
    true
}

#[no_mangle]
pub extern "C" fn euler_hinge(id: usize) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(h) = slot.as_ref().and_then(|m| m.hinge(id)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([h.angle, h.speed, h.acceleration]);
            data.extend(xyz(h.force));
            data.extend(xyz(h.torque));
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn euler_set_hinge_spring(
    id: usize,
    stiffness: f64,
    damping: f64,
    rest_angle: f64,
    actuator_torque: f64,
) -> bool {
    let law = HingeSpring {
        stiffness,
        damping,
        rest_angle,
        actuator_torque,
    };
    BEAM.with_borrow_mut(|slot| slot.as_mut().is_some_and(|m| m.set_hinge_spring(id, law)))
}

#[no_mangle]
pub extern "C" fn euler_hinge_spring(id: usize) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(s) = slot.as_ref().and_then(|m| m.hinge_spring(id)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                s.law.stiffness,
                s.law.damping,
                s.law.rest_angle,
                s.law.actuator_torque,
                s.angle,
                s.deformation,
                s.speed,
                s.torque,
            ]);
            data.extend(xyz(s.axis));
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn euler_set_hinge_spring_stiff(id: usize, stiff: u32) -> bool {
    stiff <= 1
        && BEAM.with_borrow_mut(|slot| {
            slot.as_mut()
                .is_some_and(|m| m.set_hinge_spring_stiff(id, stiff == 1))
        })
}

#[no_mangle]
pub extern "C" fn euler_hinge_spring_stiff(id: usize) -> i32 {
    BEAM.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|m| m.hinge_spring_stiff(id))
            .map_or(-1, i32::from)
    })
}

#[no_mangle]
pub extern "C" fn euler_hinge_spring_jacobians(id: usize) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(j) = slot.as_ref().and_then(|m| m.hinge_spring_jacobians(id)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend_from_slice(j.stiffness.as_flattened());
            data.extend_from_slice(j.damping.as_flattened());
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn euler_hinge_ends(id: usize) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(ends) = slot.as_ref().and_then(|m| m.hinge_ends(id)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            for end in ends {
                for v in [end.position, end.force, end.torque] {
                    data.extend(xyz(v));
                }
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn euler_set_member_options(id: usize, flags: u32) -> bool {
    if flags > 15 {
        return false;
    }
    let options = MemberOptions {
        corotate: flags & 1 != 0,
        geometric_stiffness: flags & 2 != 0,
        symmetric_stiffness: flags & 4 != 0,
        numerical_tangent: flags & 8 != 0,
    };
    BEAM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.set_member_options(id, options))
    })
}

#[no_mangle]
pub extern "C" fn euler_member_options(id: usize) -> i32 {
    BEAM.with_borrow(|slot| {
        let Some(o) = slot.as_ref().and_then(|m| m.member_options(id)) else {
            return -1;
        };
        i32::from(o.corotate)
            + 2 * i32::from(o.geometric_stiffness)
            + 4 * i32::from(o.symmetric_stiffness)
            + 8 * i32::from(o.numerical_tangent)
    })
}

#[no_mangle]
pub extern "C" fn euler_member_tangent(id: usize, dt: f64) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(h) = slot.as_ref().and_then(|m| m.member_tangent(id, dt)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend_from_slice(h.as_flattened());
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn euler_member_frames(id: usize) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(motion) = slot.as_ref() else {
            return 0;
        };
        let (Some(nodes), Some(f)) = (motion.member_nodes(id), motion.member_frames(id)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(nodes.map(|id| id as f64));
            for q in [f.ends[0], f.ends[1], f.reference, f.current] {
                data.extend([q.w, q.x, q.y, q.z]);
            }
            data.len()
        })
    })
}

fn init(offset: bool) -> bool {
    let Some(motion) = DATA.with_borrow(|data| create(data, offset)) else {
        return false;
    };
    BEAM.with_borrow_mut(|slot| *slot = Some(motion));
    true
}

#[no_mangle]
pub extern "C" fn euler_beam_init() -> bool {
    init(false)
}

#[no_mangle]
pub extern "C" fn euler_beam_offset_init() -> bool {
    init(true)
}

#[no_mangle]
pub extern "C" fn euler_beam_step(dt: f64) -> bool {
    euler_beam_step_supported(dt, 0)
}

#[no_mangle]
pub extern "C" fn euler_beam_step_supported(dt: f64, count: usize) -> bool {
    BEAM.with_borrow_mut(|slot| {
        let motion = slot.as_mut()?;
        let (gravity, loads, supports) = step_input(count, motion.nodes().len())?;
        motion.step_with_supports(dt, gravity, &loads, &supports)
    })
    .is_some()
}

// Shared by the Euler and IGA beam steppers.
pub(super) fn step_input(count: usize, nodes: usize) -> Option<(Vec3, Vec<Load>, Vec<Support>)> {
    if count > nodes {
        return None;
    }
    DATA.with_borrow(|data| {
        let (&[x, y, z], rest) = data.split_first_chunk::<3>()?;
        let (commands, rest) = rest.split_at_checked(7 * count)?;
        let supports = commands
            .as_chunks::<7>()
            .0
            .iter()
            .map(|&[node, a, b, c, u, v, w]| {
                Some(Support {
                    node: (node >= 0. && node < nodes as f64 && node.fract() == 0.)
                        .then_some(node as usize)?,
                    velocity: Vec3::new(a, b, c),
                    spin: Vec3::new(u, v, w),
                })
            })
            .collect::<Option<Vec<_>>>()?;
        let (rows, []) = rest.as_chunks::<6>() else {
            return None;
        };
        if !rows.is_empty() && rows.len() != nodes {
            return None;
        }
        let loads = rows
            .iter()
            .map(|&[a, b, c, u, v, w]| Load {
                force: Vec3::new(a, b, c),
                torque: Vec3::new(u, v, w),
            })
            .collect::<Vec<_>>();
        Some((Vec3::new(x, y, z), loads, supports))
    })
}

#[no_mangle]
pub extern "C" fn euler_support_power(node: usize) -> f64 {
    BEAM.with_borrow(|slot| {
        slot.as_ref()
            .and_then(|m| m.nodes().get(node))
            .map_or(f64::NAN, |n| n.support_power())
    })
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[no_mangle]
pub extern "C" fn euler_beam_station(element: usize, eta: f64) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(s) = slot.as_ref().and_then(|m| m.station(element, eta)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            for v in [s.displacement, s.rotation_vector, s.position] {
                data.extend(xyz(v));
            }
            let q = s.rotation;
            data.extend([q.w, q.x, q.y, q.z]);
            data.extend(xyz(s.force));
            data.extend(xyz(s.torque));
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn euler_beam_load(element: usize, eta: f64, distributed: u32) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(motion) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            let &[x, y, z, a, b, c] = data.as_slice() else {
                return 0;
            };
            let load = Load {
                force: Vec3::new(x, y, z),
                torque: Vec3::new(a, b, c),
            };
            let result = match distributed {
                0 => motion.point_load(element, eta, load),
                1 if eta == 0. => motion.distributed_load(element, load),
                _ => None,
            };
            let Some(ends) = result else {
                return 0;
            };
            data.clear();
            for end in ends {
                data.extend(xyz(end.force));
                data.extend(xyz(end.torque));
            }
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn euler_beam_state() -> usize {
    BEAM.with_borrow(|slot| {
        let Some(motion) = slot else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.push(motion.time());
            for n in motion.nodes() {
                data.extend(xyz(n.position));
                let q = n.rotation;
                data.extend([q.w, q.x, q.y, q.z]);
                for v in [n.velocity, n.spin, n.reaction.force, n.reaction.torque] {
                    data.extend(xyz(v));
                }
            }
            for ends in motion.internal_forces() {
                for load in ends {
                    data.extend(xyz(load.force));
                    data.extend(xyz(load.torque));
                }
            }
            data.len()
        })
    })
}
