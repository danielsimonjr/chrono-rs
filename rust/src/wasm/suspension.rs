//! Any ChSuspension template read from JSON, and the queries that every
//! template answers (crate::axle::Template and the query methods of
//! crate::wheeled::Axle). Installed suspensions are kept in a table of at
//! most [MAX_SUSPENSIONS] entries for each world. An entry belongs to the
//! world that `reset` or an importer installed last and is refused once
//! another one replaces it. A checkpoint restore keeps the entries: their IDs
//! then name the bodies and spring-dampers of the restored world.
use super::{
    coupled::COUPLINGS,
    geometry::{DATA, INPUT},
    shafts::TRAIN,
    world_source, WORLD,
};
use crate::{
    axle::{Getter, LinkShape, VisualLink},
    math::{Frame, Quat, Vec3},
    wheeled::{Axle, SuspensionSpec},
};
use std::cell::{Cell, RefCell};

/// Largest number of suspensions that the table keeps.
pub const MAX_SUSPENSIONS: usize = 64;

thread_local! {
    static SUSPENSIONS: RefCell<Vec<(u64, Axle, SuspensionSpec)>> = const { RefCell::new(Vec::new()) };
    static KEPT: Cell<i32> = const { Cell::new(-1) };
}

fn with_entry<T>(index: usize, f: impl FnOnce(&Axle, &SuspensionSpec) -> Option<T>) -> Option<T> {
    SUSPENSIONS.with_borrow(|table| {
        let (source, axle, spec) = table.get(index)?;
        (*source == world_source()).then_some(())?;
        f(axle, spec)
    })
}

fn with_axle<T>(index: usize, f: impl FnOnce(&Axle) -> Option<T>) -> Option<T> {
    with_entry(index, |axle, _| f(axle))
}

/// Read a suspension of any template from INPUT JSON and install it on the
/// chassis body at the location (m, chassis axes) with left and right wheel
/// spins (rad/s). A steering body ID of -1 attaches the tie rods to the
/// chassis. Returns the table index, or -1 with every system unchanged.
#[no_mangle]
pub extern "C" fn suspension_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> i32 {
    add(
        chassis,
        Vec3::new(x, y, z),
        [left, right],
        steering,
        [-1, -1],
        false,
    )
}

/// [suspension_add] with the spec as the compiled C++ reads and installs it (SuspensionSpec::with_compiled_quirks).
#[no_mangle]
pub extern "C" fn suspension_add_compiled(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
) -> i32 {
    add(
        chassis,
        Vec3::new(x, y, z),
        [left, right],
        steering,
        [-1, -1],
        true,
    )
}

/// [suspension_add] for a GenericWheeledSuspension that hangs from a subchassis: the left and right beam body IDs of
/// a balancer (GenericSpec::install_on). -1 for a file of another template.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn suspension_add_on(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    left: f64,
    right: f64,
    steering: i32,
    left_beam: i32,
    right_beam: i32,
) -> i32 {
    if left_beam < 0 || right_beam < 0 {
        return -1;
    }
    add(
        chassis,
        Vec3::new(x, y, z),
        [left, right],
        steering,
        [left_beam, right_beam],
        false,
    )
}

fn add(
    chassis: usize,
    location: Vec3,
    spin: [f64; 2],
    steering: i32,
    beams: [i32; 2],
    compiled_quirks: bool,
) -> i32 {
    if steering < -1 || !location.is_finite() || !spin.iter().all(|s| s.is_finite()) {
        return -1;
    }
    let source = world_source();
    let full = SUSPENSIONS
        .with_borrow(|t| t.iter().filter(|(s, ..)| *s == source).count() >= MAX_SUSPENSIONS);
    if full {
        return -1;
    }
    let Some(spec) =
        INPUT.with_borrow(|bytes| SuspensionSpec::from_json(std::str::from_utf8(bytes).ok()?))
    else {
        return -1;
    };
    let spec = if compiled_quirks {
        spec.with_compiled_quirks()
    } else {
        spec
    };
    let link = usize::try_from(steering).ok();
    let axle = WORLD.with_borrow_mut(|world| {
        TRAIN.with_borrow_mut(|train| {
            COUPLINGS.with_borrow_mut(|couplings| {
                if beams[0] < 0 {
                    return spec.install(world, train, couplings, chassis, location, spin, link);
                }
                let SuspensionSpec::Generic(spec) = &spec else {
                    return None;
                };
                let beams = Some(beams.map(|id| id as usize));
                let systems = (world, train, couplings);
                spec.install_on(systems, chassis, location, spin, link, beams)
                    .map(|a| Axle::Generic(Box::new(a)))
            })
        })
    });
    let Some(axle) = axle else {
        return -1;
    };
    SUSPENSIONS.with_borrow_mut(|table| {
        // Entries of replaced worlds make room first.
        table.retain(|(s, ..)| *s == source);
        table.push((source, axle, spec));
        table.len() as i32 - 1
    })
}

/// Keep the suspensions of a vehicle that was just installed in the table, in axle order, for [suspension_kept]. A
/// table without room for all of them keeps none; the vehicle stays installed.
pub(super) fn keep(axles: &[Axle], specs: impl ExactSizeIterator<Item = SuspensionSpec>) {
    let source = world_source();
    let first = SUSPENSIONS.with_borrow_mut(|table| {
        table.retain(|(s, ..)| *s == source);
        if specs.len() != axles.len() || table.len() + axles.len() > MAX_SUSPENSIONS {
            return -1;
        }
        let first = table.len() as i32;
        table.extend(axles.iter().zip(specs).map(|(a, s)| (source, a.clone(), s)));
        first
    });
    KEPT.set(first);
}

/// The table index of the first axle of the last vehicle that multi_axle_vehicle_add, xwd_vehicle_add or
/// walking_beam_vehicle_add installed; the other axles follow in vehicle order. -1 when the table had no room.
#[no_mangle]
pub extern "C" fn suspension_kept() -> i32 {
    KEPT.get()
}

/// Template code (crate::axle::Template::ALL), IsSteerable, IsIndependent,
/// the left and right spindle body IDs and axle shaft IDs, the number of
/// named spring-dampers on the left and on the right, and GetTrack (m). Returns the number of
/// doubles, or zero for an unknown index.
#[no_mangle]
pub extern "C" fn suspension_info(index: usize) -> usize {
    let row = with_axle(index, |axle| {
        let s = axle.spindles();
        let h = axle.shafts();
        Some([
            axle.template().code() as f64,
            f64::from(u8::from(axle.is_steerable())),
            f64::from(u8::from(axle.is_independent())),
            s[0] as f64,
            s[1] as f64,
            h[0] as f64,
            h[1] as f64,
            axle.named_tsdas(0)?.len() as f64,
            axle.named_tsdas(1)?.len() as f64,
            axle.track(),
        ])
    });
    write(row.as_ref().map(|r| &r[..]))
}

fn write(values: Option<&[f64]>) -> usize {
    let Some(values) = values else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        if data.try_reserve_exact(values.len()).is_err() {
            return 0;
        }
        data.extend_from_slice(values);
        data.len()
    })
}

/// The getter of the C++ class that read the file (crate::axle::Getter), named by the INPUT text
/// ("getUCAMass"), with a functor evaluated at a length x (m) or angle x (rad) and a speed (m/s or rad/s). Writes the
/// kind, then the value: 1 number, 2 flag (0 or 1), 3 vector (3 doubles), 4 force (N), 5 torque (N·m), 6 bushing data
/// (8 doubles, ChVehicleBushingData order), 7 no bushing. Returns the number of doubles, or zero for an unknown index
/// or name or a non-finite sample.
#[no_mangle]
pub extern "C" fn suspension_getter(index: usize, x: f64, speed: f64) -> usize {
    if !x.is_finite() || !speed.is_finite() {
        return 0;
    }
    let row = with_entry(index, |_, spec| {
        let getter = INPUT.with_borrow(|bytes| spec.getter(std::str::from_utf8(bytes).ok()?))?;
        Some(match getter {
            Getter::Number(v) => vec![1., v],
            Getter::Flag(v) => vec![2., f64::from(u8::from(v))],
            Getter::Vector(v) => vec![3., v.x, v.y, v.z],
            Getter::Force(_) => vec![4., getter.sample(x, speed)?],
            Getter::Torque { .. } => vec![5., getter.sample(x, speed)?],
            Getter::Bushing(Some(b)) => std::iter::once(6.).chain(b).collect(),
            Getter::Bushing(None) => vec![7.],
        })
    });
    write(row.as_deref())
}

/// ReportSuspensionForce of one side (0 left, 1 right) with the IDs and
/// deformations: per named spring-damper its ID, force (N), length (m),
/// velocity (m/s) and deformation (m), then the spring ID and the shock ID
/// of GetSpring and GetShock (-1 for none). Returns the number of doubles.
#[no_mangle]
pub extern "C" fn suspension_tsdas(index: usize, side: usize) -> usize {
    let row = with_axle(index, |axle| {
        let named = axle.named_tsdas(side)?;
        WORLD.with_borrow(|world| {
            let mut row = Vec::new();
            row.try_reserve_exact(5 * named.len() + 2).ok()?;
            for (_, id) in named {
                let q = crate::axle::tsda_query(world, id)?;
                row.extend([id as f64, q.force, q.length, q.velocity, q.deformation]);
            }
            let id = |v: Option<usize>| v.map_or(-1., |i| i as f64);
            row.extend([id(axle.spring(side)), id(axle.shock(side))]);
            Some(row)
        })
    });
    write(row.as_deref())
}

/// ReportSuspensionTorque of one side (0 left, 1 right, 2 unmirrored): per rotational spring its ID, torque (N·m),
/// angle (rad) and velocity (rad/s) in the data buffer, and the names, one per line, in INPUT. Returns the number of
/// bytes, zero without such springs, or -1 for an unknown index or side.
#[no_mangle]
pub extern "C" fn suspension_rsdas(index: usize, side: usize) -> i32 {
    let report = with_axle(index, |axle| {
        let torques = WORLD.with_borrow(|world| axle.report_suspension_torque(world, side))?;
        Some((axle.named_rsdas(side)?, torques))
    });
    let Some((named, torques)) = report else {
        return -1;
    };
    let values: Vec<f64> = named
        .iter()
        .zip(&torques)
        .flat_map(|((_, id), t)| [*id as f64, t.torque, t.angle, t.velocity])
        .collect();
    write(Some(&values));
    let names: Vec<String> = named.into_iter().map(|(n, _)| n).collect();
    write_text(&names.join("\n"))
}

/// The names of the spring-dampers of [suspension_tsdas], one per line, in
/// INPUT. Returns the number of bytes, or -1 for an unknown index or side.
#[no_mangle]
pub extern "C" fn suspension_tsda_names(index: usize, side: usize) -> i32 {
    let Some(text) = with_axle(index, |axle| {
        let names: Vec<String> = axle
            .named_tsdas(side)?
            .into_iter()
            .map(|(n, _)| n)
            .collect();
        Some(names.join("\n"))
    }) else {
        return -1;
    };
    write_text(&text)
}

fn write_text(text: &str) -> i32 {
    INPUT.with_borrow_mut(|bytes| {
        bytes.clear();
        if bytes.try_reserve_exact(text.len()).is_err() {
            return -1;
        }
        bytes.extend_from_slice(text.as_bytes());
        bytes.len() as i32
    })
}

/// LogConstraintViolations of one side (Axle::constraint_violations): per joint its ID, the position violation (m)
/// and the rotation violation in the data buffer, and the labels, one per line, in INPUT. Returns the number of bytes,
/// or -1 for an unknown index or side.
#[no_mangle]
pub extern "C" fn suspension_violations(index: usize, side: usize) -> i32 {
    let Some(rows) = with_axle(index, |axle| {
        WORLD.with_borrow(|world| axle.constraint_violations(world, side))
    }) else {
        return -1;
    };
    let values: Vec<f64> = rows
        .iter()
        .flat_map(|r| [r.joint as f64, r.violation.position, r.violation.rotation])
        .collect();
    write(Some(&values));
    let names: Vec<&str> = rows.iter().map(|r| &*r.name).collect();
    write_text(&names.join("\n"))
}

/// LogHardpointLocations (SuspensionSpec::hardpoint_locations) with an offset: the points in the data buffer and
/// their names, one per line, in INPUT. Returns the number of bytes, or -1 for an unknown index or a template without
/// the method.
#[no_mangle]
pub extern "C" fn suspension_hardpoints(index: usize, x: f64, y: f64, z: f64, inches: bool) -> i32 {
    let Some(points) = with_entry(index, |_, spec| {
        spec.hardpoint_locations(Vec3::new(x, y, z), inches)
    }) else {
        return -1;
    };
    let values: Vec<f64> = points.iter().flat_map(|(_, p)| [p.x, p.y, p.z]).collect();
    write(Some(&values));
    let names: Vec<&str> = points.iter().map(|(n, _)| *n).collect();
    write_text(&names.join("\n"))
}

/// GetAntirollBody: the body IDs of the left and right side. Returns 2, or zero for a template without them.
#[no_mangle]
pub extern "C" fn suspension_antiroll(index: usize) -> usize {
    let row = with_axle(index, |axle| axle.antiroll_supports());
    write(
        row.map(|ids| ids.map(|id| id as f64))
            .as_ref()
            .map(|r| &r[..]),
    )
}

/// AddVisualizationAssets (SuspensionSpec::visual_shapes) at the current poses, for the frame of [suspension_inertia]:
/// the numbers of cylinders, spheres and boxes, per cylinder its body ID, both ends in the body frame (m) and the
/// radius (m), per sphere its body ID, center and radius, per box its body ID, position, quaternion and size, then per
/// link shape 0 for a spring-damper or 1 for a distance joint, its ID, and the radius (m), resolution and turns of a
/// coil (zeros for a segment). Returns the number of doubles, or zero.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn suspension_shapes(
    index: usize,
    primitives: bool,
    compiled: bool,
    px: f64,
    py: f64,
    pz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
) -> usize {
    let rotation = Quat::new(qw, qx, qy, qz);
    if !rotation.is_finite() || !rotation.norm().is_normal() {
        return 0;
    }
    let chassis = Frame::new(Vec3::new(px, py, pz), rotation);
    let frame = chassis * Frame::new(Vec3::new(lx, ly, lz), Quat::IDENTITY);
    let row = with_entry(index, |axle, spec| {
        let shapes = WORLD
            .with_borrow(|world| spec.visual_shapes(world, axle, frame, primitives, compiled))?;
        let counts = [
            shapes.cylinders.len(),
            shapes.spheres.len(),
            shapes.boxes.len(),
        ];
        let mut row = counts.map(|n| n as f64).to_vec();
        for c in shapes.cylinders {
            let [a, b] = c.ends;
            row.extend([c.body as f64, a.x, a.y, a.z, b.x, b.y, b.z, c.radius]);
        }
        for s in shapes.spheres {
            row.extend([s.body as f64, s.center.x, s.center.y, s.center.z, s.radius]);
        }
        for b in shapes.boxes {
            let (p, q) = (b.frame.position, b.frame.rotation);
            row.extend([b.body as f64, p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            row.extend([b.size.x, b.size.y, b.size.z]);
        }
        for link in shapes.links {
            let (kind, id, shape) = match link {
                VisualLink::Tsda(id, shape) => (0., id, shape),
                VisualLink::Distance(id, shape) => (1., id, shape),
            };
            let coil = match shape {
                LinkShape::Spring {
                    radius,
                    resolution,
                    turns,
                } => [radius, resolution as f64, turns],
                LinkShape::Segment => [0.; 3],
            };
            row.extend([kind, id as f64]);
            row.extend(coil);
        }
        Some(row)
    });
    write(row.as_deref())
}

/// GetMass, GetCOMFrame position (m, subsystem axes), GetInertia row by row
/// (kg·m²) and GetTransform position and quaternion (w, x, y, z): 20
/// doubles. The chassis reference frame (position, quaternion) and the
/// suspension location in its axes define the subsystem frame. With
/// `compiled` the values are those of the compiled C++
/// (Axle::compiled_mass and Axle::compiled_inertia_properties).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn suspension_inertia(
    index: usize,
    compiled: bool,
    px: f64,
    py: f64,
    pz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    lx: f64,
    ly: f64,
    lz: f64,
) -> usize {
    let rotation = Quat::new(qw, qx, qy, qz);
    // Frame::new turns a zero quaternion into the identity: refuse it here.
    if !rotation.is_finite() || !rotation.norm().is_normal() {
        return 0;
    }
    let chassis = Frame::new(Vec3::new(px, py, pz), rotation);
    let location = Vec3::new(lx, ly, lz);
    let row = with_axle(index, |axle| {
        WORLD.with_borrow(|world| {
            let (mass, p) = if compiled {
                let shaft = axle.shafts()[0];
                let inertia = TRAIN.with_borrow(|t| t.shafts.get(shaft).map(|s| s.inertia))?;
                (
                    axle.compiled_mass(world)?,
                    axle.compiled_inertia_properties(world, inertia, chassis, location)?,
                )
            } else {
                (
                    axle.mass(world)?,
                    axle.inertia_properties(world, chassis, location)?,
                )
            };
            let mut row = vec![mass, p.com.x, p.com.y, p.com.z];
            row.extend(p.inertia.iter().flatten());
            let t = p.transform;
            row.extend([t.position.x, t.position.y, t.position.z]);
            row.extend([t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z]);
            Some(row)
        })
    });
    write(row.as_deref())
}
