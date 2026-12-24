//! The ChPart reports of installed steerings, anti-roll bars, balancers and brakes (crate::steering::Subsystem). The
//! caller passes the description text and the IDs that the install returned, so nothing is stored here.
use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::{
    antiroll::{AntirollBar, AntirollBarSpec},
    axle::{LinkShape, VisualLink},
    brake::ShaftBrake,
    chassis::Chassis,
    math::{Frame, Quat, Vec3},
    steering::{
        PitmanArm, PitmanColumn, PitmanSpec, Rack, RackSpec, RotaryArm, RotarySpec, Subsystem,
    },
    wheeled::{Balancer, BalancerSpec},
};

/// Install a ChBalancer from INPUT JSON on a chassis body whose reference frame is its own frame, at a location (m,
/// chassis axes). Writes the left and right beam IDs, the hinge and stop IDs, or the bushing IDs in place of the hinges
/// and -1 for the stops: 6 doubles. Returns zero, with the system unchanged, for invalid input.
#[no_mangle]
pub extern "C" fn balancer_add(
    chassis: usize,
    x: f64,
    y: f64,
    z: f64,
    compiled_quirks: bool,
) -> usize {
    let spec = INPUT.with_borrow(|bytes| BalancerSpec::from_json(std::str::from_utf8(bytes).ok()?));
    let chassis = Chassis {
        body: chassis,
        reference: Frame::IDENTITY,
        driver: None,
        front: None,
        rear: Vec3::ZERO,
    };
    let placed = spec.and_then(|s| {
        WORLD.with_borrow_mut(|w| s.install_with(w, chassis, Vec3::new(x, y, z), compiled_quirks))
    });
    let Some(b) = placed else {
        return 0;
    };
    let pins = b.hinges.or(b.bushings).unwrap_or_default();
    let ids = b.beams.into_iter().chain(pins).map(|id| id as f64);
    let stops = b.limits.map_or([-1.; 2], |l| l.map(|id| id as f64));
    write(ids.chain(stops).collect())
}

fn write(values: Vec<f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        *data = values;
        data.len()
    })
}

/// The IDs in DATA, each an exact non-negative integer below 2^32. At most 16.
fn ids() -> Option<Vec<usize>> {
    DATA.with_borrow(|data| {
        (data.len() <= 16).then_some(())?;
        data.iter()
            .map(|&v| ((0. ..4294967296.).contains(&v) && v.fract() == 0.).then_some(v as usize))
            .collect()
    })
}

fn with_subsystem<T>(kind: u32, f: impl FnOnce(Subsystem) -> Option<T>) -> Option<T> {
    let ids = ids()?;
    INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).ok()?;
        match (kind, &ids[..]) {
            (0, &[link, guide, actuator]) => f(Subsystem::Rack(
                &RackSpec::from_json(text)?,
                &Rack {
                    link,
                    guide,
                    actuator,
                },
            )),
            (1, &[link, arm, hinge, actuator, universal, idler]) => f(Subsystem::Pitman(
                &PitmanSpec::from_json(text)?,
                &PitmanArm {
                    link,
                    arm,
                    hinge,
                    actuator,
                    universal,
                    idler,
                },
            )),
            (2, &[link, arm, hinge, universal, idler, c, c1, a1, a, motor, gear, column]) => {
                f(Subsystem::Column(
                    &PitmanSpec::from_json(text)?,
                    &PitmanColumn {
                        link,
                        arm,
                        hinge,
                        universal,
                        idler,
                        shafts: [c, c1, a1, a],
                        motor,
                        gear,
                        column,
                        coupling: 0,
                        full_lock: 0.,
                    },
                ))
            }
            (3, &[link, hinge, actuator]) => f(Subsystem::Rotary(
                &RotarySpec::from_json(text)?,
                &RotaryArm {
                    link,
                    hinge,
                    actuator,
                    draglink: Vec3::ZERO,
                },
            )),
            (4, &[a, b, c, d, e, g]) => f(Subsystem::Antiroll(
                &AntirollBarSpec::from_json(text)?,
                &AntirollBar {
                    arms: [a, b],
                    hinges: [c, d],
                    droplinks: [e, g],
                },
            )),
            (5, &[a, b, c, d]) => {
                let spec = BalancerSpec::from_json(text)?;
                let compliant = spec.bushing.is_some();
                f(Subsystem::Balancer(
                    &spec,
                    &Balancer {
                        beams: [a, b],
                        hinges: (!compliant).then_some([c, d]),
                        limits: None,
                        bushings: compliant.then_some([c, d]),
                    },
                ))
            }
            (6, &[shaft, clutch, coupling]) => f(Subsystem::BrakeShafts(&ShaftBrake {
                shaft,
                clutch,
                coupling,
            })),
            (7, &[joint]) => f(Subsystem::BrakeSimple(joint)),
            _ => None,
        }
    })
}

/// PopulateComponentList and LogConstraintViolations of the subsystem of `kind` (0 rack, 1 Pitman arm, 2 Pitman arm with
/// shafts, 3 rotary arm, 4 anti-roll bar, 5 balancer, 6 shaft brake, 7 simple brake), its JSON text in INPUT and its
/// installed IDs in DATA: the counts of bodies, shafts, couples, bushings and joints, the IDs of the first four lists,
/// then per joint its ID and its position (m) and rotation violation (-1 for the joint of a simple brake). The joint
/// names, one per line, replace INPUT. Returns the number of name bytes, or -1.
#[no_mangle]
pub extern "C" fn subsystem_components(kind: u32) -> i32 {
    let report = with_subsystem(kind, |s| {
        let c = s.components();
        let lists = [&c.bodies, &c.shafts, &c.couples, &c.bushings];
        let mut row: Vec<f64> = lists.iter().map(|l| l.len() as f64).collect();
        row.push(c.joints.len() as f64);
        row.extend(lists.into_iter().flatten().map(|&id| id as f64));
        let violations = WORLD.with_borrow(|w| s.constraint_violations(w))?;
        for (i, (_, id)) in c.joints.iter().enumerate() {
            let v = violations.get(i).map(|v| v.violation);
            row.push(*id as f64);
            row.extend(v.map_or([-1.; 2], |v| [v.position, v.rotation]));
        }
        let names: Vec<&str> = c.joints.iter().map(|(n, _)| *n).collect();
        Some((row, names.join("\n")))
    });
    let Some((row, names)) = report else {
        return -1;
    };
    write(row);
    INPUT.with_borrow_mut(|bytes| {
        *bytes = names.into_bytes();
        bytes.len() as i32
    })
}

/// The inertia properties (`shapes` false) or the shapes (true) of the subsystem of [subsystem_components], in the
/// chassis frame (position, quaternion) and the mount frame in its axes. Inertia: mass, center of mass, inertia row by
/// row, transform position and quaternion, 20 doubles. Shapes: the counts of cylinders and boxes, per cylinder its body
/// ID, both ends and radius, per box its body ID and size, then the IDs of the joints drawn as segments. `option` is
/// compiled_quirks for the inertia and `primitives` for the shapes. Returns the number of doubles, or zero.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn subsystem_report(
    kind: u32,
    shapes: bool,
    option: bool,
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
    rw: f64,
    rx: f64,
    ry: f64,
    rz: f64,
) -> usize {
    let (chassis, mount) = (Quat::new(qw, qx, qy, qz), Quat::new(rw, rx, ry, rz));
    if [chassis, mount].iter().any(|q| !q.norm().is_normal()) {
        return 0;
    }
    let chassis = Frame::new(Vec3::new(px, py, pz), chassis);
    let mount = Frame::new(Vec3::new(lx, ly, lz), mount);
    let row = with_subsystem(kind, |s| {
        WORLD.with_borrow(|world| {
            if !shapes {
                let p = s.inertia_properties(world, chassis, mount, option)?;
                let t = p.transform;
                let mut row = vec![p.mass, p.com.x, p.com.y, p.com.z];
                row.extend(p.inertia.iter().flatten());
                row.extend([t.position.x, t.position.y, t.position.z]);
                row.extend([t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z]);
                return Some(row);
            }
            let v = s.visual_shapes(world, chassis, mount, option)?;
            let mut row = vec![v.cylinders.len() as f64, v.boxes.len() as f64];
            for c in v.cylinders {
                let [a, b] = c.ends;
                row.extend([c.body as f64, a.x, a.y, a.z, b.x, b.y, b.z, c.radius]);
            }
            for b in v.boxes {
                row.extend([b.body as f64, b.size.x, b.size.y, b.size.z]);
            }
            for link in v.links {
                let VisualLink::Distance(id, LinkShape::Segment) = link else {
                    return None;
                };
                row.push(id as f64);
            }
            Some(row)
        })
    });
    row.filter(|r| r.iter().all(|x| x.is_finite()))
        .map_or(0, write)
}
