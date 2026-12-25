use super::DATA;
use crate::{
    beam::{
        euler::{
            GenericSection, Hinge, HingeSpring, Load, Member, MemberOptions, MemberSection, Motion,
            OffsetHinge, Section, Shape, SimpleSection, Support,
        },
        Section as Placement, SectionMass,
    },
    fea::node_load::NodeBushingLaw,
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
    Motion::build(start, end, up, n, section, &fixed)
}

fn read_simple(
    &[area, iyy, izz, j, ksy, ksz, young, shear, density, alpha, beta, artificial, rayleigh]: &[f64;
         13],
) -> Option<SimpleSection> {
    let section = SimpleSection {
        area,
        iyy,
        izz,
        j,
        ksy,
        ksz,
        young,
        shear,
        density,
        alpha,
        beta,
        artificial_inertia: artificial,
        rayleigh: rayleigh == 1.,
    };
    (section.is_valid() && (rayleigh == 0. || rayleigh == 1.)).then_some(section)
}

/// `ChBeamSectionEulerSimple` as 13 values in DATA: A, Iyy, Izz, J, Ksy, Ksz, E, G, density, damping alpha and beta,
/// artificial inertia and 1 for the Rayleigh section, then the argument of `op`. 0 gives the C++ defaults (no input), 1
/// checks the values, 2 sets a rectangle (widths Y and Z), 3 a circle (diameter), 4 the shear modulus from the Poisson
/// ratio; each returns the 13 values. 5 and 6 give the defaults of `ChBeamSectionEulerAdvancedGeneric` and
/// `ChBeamSectionRayleighAdvancedGeneric`: EA, GJ, E Iyy, E Izz, mass per length, polar moment, damping alpha and beta,
/// artificial inertia and the transverse moments of the second. Zero for invalid input.
#[no_mangle]
pub extern "C" fn euler_section_op(op: u32) -> usize {
    DATA.with_borrow_mut(|data| {
        if (op == 5 || op == 6) && data.is_empty() {
            let s = if op == 5 {
                GenericSection::default()
            } else {
                GenericSection::rayleigh()
            };
            let m = s.mass;
            data.extend([s.ea, s.gj, s.eiy, s.eiz, m.mass_per_length]);
            data.extend([m.polar_inertia_per_length, s.alpha, s.beta]);
            data.push(m.artificial_inertia);
            data.extend(m.transverse_inertia_per_length.into_iter().flatten());
            return data.len();
        }
        let next = || {
            if op == 0 {
                return data.is_empty().then(SimpleSection::default);
            }
            let (values, argument) = data.split_first_chunk::<13>()?;
            let mut s = read_simple(values)?;
            match (op, argument) {
                (1, []) => {}
                (2, &[width_y, width_z]) => s.set_shape(Shape::Rectangular { width_y, width_z })?,
                (3, &[diameter]) => s.set_shape(Shape::Circular { diameter })?,
                (4, &[poisson]) => s.set_shear_from_poisson(poisson)?,
                _ => return None,
            }
            s.is_valid().then_some(s)
        };
        let Some(s) = next() else { return 0 };
        data.clear();
        data.extend([s.area, s.iyy, s.izz, s.j, s.ksy, s.ksz, s.young, s.shear]);
        data.extend([s.density, s.alpha, s.beta, s.artificial_inertia]);
        data.push(f64::from(u8::from(s.rayleigh)));
        data.len()
    })
}

pub(in crate::wasm) fn read_section(rest: &[f64], offset: bool) -> Option<(MemberSection, &[f64])> {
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
        let (&[kind, ea, gj, eiy, eiz, mu, polar, my, mz, alpha, beta, artificial], tail) =
            rest.split_first_chunk::<12>()?;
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
            artificial_inertia: artificial,
            quadratic_terms: true,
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
    if offset && rest.first() == Some(&4.) {
        let (values, tail) = rest[1..].split_first_chunk::<13>()?;
        let section = MemberSection::Simple(read_simple(values)?, placement);
        return Some((section, tail));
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

/// Add a bushing of ChLoadsNodeXYZRot.h between nodes `a` and `b` (`Motion::add_node_bushing`). `kind` 0 is
/// `*BushingSpherical`, 1 `*BushingMate` (the rotational coefficients must be zero for 0). Coefficients in N/m, N s/m,
/// N m/rad and N m s/rad; the world application frame is a position and a unit quaternion wxyz. Returns the index of
/// the bushing, or -1 and leaves the beam unchanged.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn euler_add_node_bushing(
    a: usize,
    b: usize,
    kind: u32,
    kx: f64,
    ky: f64,
    kz: f64,
    dx: f64,
    dy: f64,
    dz: f64,
    krx: f64,
    kry: f64,
    krz: f64,
    drx: f64,
    dry: f64,
    drz: f64,
    px: f64,
    py: f64,
    pz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
) -> i32 {
    let v = |x: [f64; 3]| Vec3::new(x[0], x[1], x[2]);
    let (k, d, kr, dr) = ([kx, ky, kz], [dx, dy, dz], [krx, kry, krz], [drx, dry, drz]);
    let (position, rotation) = ([px, py, pz], [qw, qx, qy, qz]);
    let law = match kind {
        0 if kr == [0.; 3] && dr == [0.; 3] => NodeBushingLaw::Spherical {
            stiffness: v(k),
            damping: v(d),
        },
        1 => NodeBushingLaw::Mate {
            stiffness: v(k),
            damping: v(d),
            rotational_stiffness: v(kr),
            rotational_damping: v(dr),
        },
        _ => return -1,
    };
    // A struct literal, not Frame::new, which normalizes: a quaternion that is not unit is rejected.
    let frame = Frame {
        position: v(position),
        rotation: Quat::new(rotation[0], rotation[1], rotation[2], rotation[3]),
    };
    BEAM.with_borrow_mut(|slot| {
        slot.as_mut()
            .and_then(|m| m.add_node_bushing(a, b, law, frame))
            .and_then(|i| i32::try_from(i).ok())
            .unwrap_or(-1)
    })
}

/// `GetForce` and `GetTorque` of bushing `id` at the current node states, in the axes of its application frame on B.
#[no_mangle]
pub extern "C" fn euler_node_bushing(id: usize) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(e) = slot.as_ref().and_then(|m| m.node_bushing_response(id)) else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([
                e.force.x, e.force.y, e.force.z, e.torque.x, e.torque.y, e.torque.z,
            ]);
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
    if flags > 127 {
        return false;
    }
    let options = MemberOptions {
        corotate: flags & 1 != 0,
        geometric_stiffness: flags & 2 != 0,
        symmetric_stiffness: flags & 4 != 0,
        numerical_tangent: flags & 8 != 0,
        inertia: super::inertia_options(flags >> 4),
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
            + 16 * i32::from(o.inertia.damping)
            + 32 * i32::from(o.inertia.stiffness)
            + 64 * i32::from(o.inertia.numerical)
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

/// Section and settings of a member: EA, GJ, E Iyy, E Izz, rotation, centroid (Y, Z), shear center (Y, Z), mass per
/// length, polar inertia per length, mass center (Y, Z), Rayleigh alpha and beta, rest length, then the imposed rotation
/// (zeros without one), the artificial inertia, 1 with quadratic terms and the transverse inertias per length (absent for
/// an Euler section). Returns the number of values, zero for an unknown member.
#[no_mangle]
pub extern "C" fn euler_member_properties(id: usize) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(m) = slot.as_ref() else { return 0 };
        let (Some(s), Some(length)) = (m.member_section(id), m.rest_length(id)) else {
            return 0;
        };
        let (p, mass) = (s.placement, s.mass);
        let q = m.imposed_rotation(id).unwrap_or(Quat::new(0., 0., 0., 0.));
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend([s.ea, s.gj, s.eiy, s.eiz, p.rotation]);
            data.extend(p.centroid.into_iter().chain(p.shear_center));
            data.extend([mass.mass_per_length, mass.polar_inertia_per_length]);
            data.extend(mass.mass_center);
            data.extend([s.alpha, s.beta, length, q.w, q.x, q.y, q.z]);
            data.push(mass.artificial_inertia);
            data.push(f64::from(u8::from(mass.quadratic_terms)));
            data.extend(mass.transverse_inertia_per_length.into_iter().flatten());
            data.len()
        })
    })
}

/// `SetRestLength` of a member; `quirks` selects the compiled result.
#[no_mangle]
pub extern "C" fn euler_set_rest_length(id: usize, length: f64, quirks: u32) -> bool {
    quirks <= 1
        && BEAM.with_borrow_mut(|slot| {
            slot.as_mut()
                .is_some_and(|m| m.set_rest_length(id, length, quirks == 1))
        })
}

/// `SetImposedRotation` with the quaternion (w, x, y, z), or `ClearImposedRotation` with four zeros.
#[no_mangle]
pub extern "C" fn euler_set_imposed_rotation(id: usize, w: f64, x: f64, y: f64, z: f64) -> bool {
    let rotation = ([w, x, y, z] != [0.; 4]).then(|| Quat::new(w, x, y, z));
    BEAM.with_borrow_mut(|slot| {
        slot.as_mut()
            .is_some_and(|m| m.set_imposed_rotation(id, rotation))
    })
}

/// Put every node at the position, quaternion, velocity and local angular velocity in DATA (13 values each).
#[no_mangle]
pub extern "C" fn euler_set_nodes() -> bool {
    BEAM.with_borrow_mut(|slot| {
        let Some(motion) = slot else { return false };
        DATA.with_borrow(|data| {
            let (rows, []) = data.as_chunks::<13>() else {
                return false;
            };
            if rows.len() != motion.nodes().len() {
                return false;
            }
            let nodes: Vec<_> = rows
                .iter()
                .map(|&[x, y, z, w, i, j, k, vx, vy, vz, wx, wy, wz]| {
                    (
                        Frame {
                            position: Vec3::new(x, y, z),
                            rotation: Quat::new(w, i, j, k),
                        },
                        Vec3::new(vx, vy, vz),
                        Vec3::new(wx, wy, wz),
                    )
                })
                .collect();
            motion.set_nodes(&nodes)
        })
    })
}

/// `EvaluateSectionStrain` at `eta`: extension and curvatures about Y and Z. With `quirks` the vector in DATA, which the
/// compiled body leaves unchanged.
#[no_mangle]
pub extern "C" fn euler_section_strain(id: usize, eta: f64, quirks: u32) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(motion) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            let &[x, y, z] = data.as_slice() else {
                return 0;
            };
            let strain = match quirks {
                0 => motion.section_strain(id, eta),
                1 => motion.compiled_section_strain(id, eta, Vec3::new(x, y, z)),
                _ => None,
            };
            let Some(v) = strain else { return 0 };
            data.clear();
            data.extend(xyz(v));
            data.len()
        })
    })
}

/// `ComputeNF` of a volume at (u, v, w) for the wrench in DATA: the two nodal loads, then the Jacobian.
#[no_mangle]
pub extern "C" fn euler_volume_load(id: usize, u: f64, v: f64, w: f64) -> usize {
    BEAM.with_borrow(|slot| {
        let Some(motion) = slot else { return 0 };
        DATA.with_borrow_mut(|data| {
            let &[x, y, z, a, b, c] = data.as_slice() else {
                return 0;
            };
            let load = Load {
                force: Vec3::new(x, y, z),
                torque: Vec3::new(a, b, c),
            };
            let Some((ends, jacobian)) = motion.volume_load(id, [u, v, w], load) else {
                return 0;
            };
            data.clear();
            for end in ends {
                data.extend(xyz(end.force));
                data.extend(xyz(end.torque));
            }
            data.push(jacobian);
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
