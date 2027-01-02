//! The shapes of the wrapper classes of chrono_models/vehicle against the compiled ones (generator
//! src/tests/rust/models-wrapper-shapes.sh, whose header gives the format of models-wrapper-shapes.csv and
//! models-wrapper-rigid.csv): the visualization shapes of every part for the four types of the
//! `Set...VisualizationType` calls ([VehicleModel::visual_shapes]), the contact shapes of the chassis for the four types of
//! `SetChassisCollisionType` ([VehicleModel::chassis_collision_models]) and the spindles with the rigid tires of
//! `SetTireType(RIGID)` and `RIGID_MESH` ([VehicleModel::spindle_collision_models]).
#[path = "common/ci_thread_limit.rs"]
mod ci_thread_limit;

use chrono_rs::{
    axle::{LinkShape, VisualLink},
    collision::{model::CollisionModel, shape::ShapeGeometry},
    joints::Joint,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::{
        contact_material::{ContactMaterial, ContactMethod},
        Body, System,
    },
    surface::ObjReport,
    vehicle_core::{record::ShapeKind, DriverCommands},
    vehicle_models::{
        contact::{chassis_collision_model, chassis_contact},
        wrapper::{
            ChassisCollision, ModelError, ModelVehicle, TireKind, VehicleModel, VehiclePart,
            VehicleShapes, VehicleVisualization,
        },
    },
};
use std::collections::BTreeMap;

// Positions, lengths (m) and quaternion components of the visual shapes; the largest measured difference is 5.4e-15.
const TOLERANCE: f64 = 2e-14;
// Frames and lengths (m) of the contact shapes and, relative above 1, the sums over their points; the largest measured
// difference is 0.
const CONTACT: f64 = 0.;
// Masses, inertias, frames and sums of the wheels with rigid tires, relative above 1; the largest measured difference
// is 6.4e-16.
const RIGID: f64 = 4e-15;

const MODELS: [&str; 22] = [
    "HMMWV_Full",
    "HMMWV_Reduced",
    "Sedan",
    "BMW_E90",
    "ARTcar",
    "G500",
    "Gator",
    "CityBus",
    "Cherokee",
    "U401",
    "UAZBUS",
    "UAZBUS_SAE",
    "Duro",
    "LMTV",
    "MTV",
    "MTV walking beam",
    "mrole_Reduced",
    "mrole_Full",
    "MAN_5t",
    "MAN_7t",
    "MAN_10t",
    "Kraz",
];
/// The chassis classes of kind 5 that no wrapper of the port builds.
const CLASSES: [&str; 4] = [
    "FEDA_Chassis",
    "Generic_Chassis",
    "Kraz_tractor_Chassis",
    "Kraz_trailer_Chassis",
];
const PARTS: [VehiclePart; 11] = [
    VehiclePart::Chassis,
    VehiclePart::Suspension,
    VehiclePart::Steering,
    VehiclePart::Wheel,
    VehiclePart::Tire,
    VehiclePart::ChassisRear,
    VehiclePart::AntirollBar,
    VehiclePart::Subchassis,
    VehiclePart::TrailerSuspension,
    VehiclePart::TrailerWheel,
    VehiclePart::TrailerTire,
];
const TYPES: [VisualizationType; 4] = [
    VisualizationType::None,
    VisualizationType::Primitives,
    VisualizationType::Mesh,
    VisualizationType::Collision,
];
const COLLISION: [ChassisCollision; 4] = [
    ChassisCollision::None,
    ChassisCollision::Primitives,
    ChassisCollision::Hulls,
    ChassisCollision::Mesh,
];

type Row = Vec<&'static str>;

/// The rows of a kind, by wrapper or chassis class, without these two columns.
fn rows(kind: &str) -> BTreeMap<&'static str, Vec<Row>> {
    let mut out = BTreeMap::<_, Vec<Row>>::new();
    for line in include_str!("models-wrapper-shapes.csv").lines() {
        let row: Row = line.split(',').collect();
        if row[0] == kind {
            out.entry(row[1]).or_default().push(row[2..].to_vec());
        }
    }
    out
}

fn n(text: &str) -> f64 {
    text.parse().unwrap()
}

fn numbers(row: &[&str]) -> Vec<f64> {
    row.iter().map(|v| n(v)).collect()
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn quat(v: &[f64]) -> Quat {
    Quat::new(v[0], v[1], v[2], v[3])
}

/// A file of data/vehicle.
fn file(path: &str) -> Option<String> {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/vehicle/");
    std::fs::read_to_string(format!("{folder}{path}")).ok()
}

/// The wrapper of a name, which can have the walking beam suspension of the MTV.
fn model(name: &str) -> VehicleModel {
    let (class, walking) = match name.strip_suffix(" walking beam") {
        Some(class) => (class, true),
        None => (name, false),
    };
    let mut m = VehicleModel::new(class).unwrap();
    assert_eq!(m.use_walking_beam_rear_suspension(walking), class == "MTV");
    m.set_compiled_quirks(true);
    m.set_tire_type(TireKind::TMeasy);
    let yaw = if name == "Sedan" || name == "Gator" {
        0.
    } else {
        0.3
    };
    assert!(m.set_init_position(Frame::new(
        Vec3::new(1., 2., 0.65),
        Quat::from_axis_angle(Vec3::Z, yaw)
    )));
    m
}

fn scene(name: &str) -> (VehicleModel, ModelVehicle) {
    let m = model(name);
    let vehicle = m.initialize().unwrap();
    (m, vehicle)
}

fn only(part: usize, vis: VisualizationType) -> VehicleVisualization {
    let mut types = VehicleVisualization::default();
    let mut none = VisualizationType::None;
    *[
        &mut types.chassis,
        &mut types.suspension,
        &mut types.steering,
        &mut types.wheel,
        &mut types.tire,
        &mut types.chassis_rear,
        &mut none,
        &mut types.subchassis,
        &mut types.trailer_suspension,
        &mut types.trailer_wheel,
        &mut types.trailer_tire,
    ][part] = vis;
    types
}

/// The body of the port at the position and with the mass of each compiled body, and the turn from its axes to those of
/// the compiled body: the port turns the axes of a body with products of inertia to its principal axes.
fn bodies(name: &str, rows: &[Row], world: &System) -> Vec<(usize, Quat)> {
    let mut left: Vec<usize> = (0..world.bodies().len()).collect();
    let mut list = Vec::new();
    for (i, row) in rows.iter().enumerate() {
        let row = numbers(row);
        assert_eq!(row[0], i as f64);
        let near = |b: &usize| {
            let body = world.body(*b).unwrap();
            (body.position - vec3(&row[1..])).norm() < 1e-9
                && (body.mass() - row[8]).abs() < 1e-9 * row[8]
        };
        let found = left.iter().position(near);
        let body = left.remove(found.unwrap_or_else(|| panic!("{name}: no body {i}")));
        let own = world.body(body).unwrap().orientation;
        list.push((body, quat(&row[4..]).conjugate() * own));
    }
    assert!(left.is_empty(), "{name}: bodies {left:?}");
    list
}

/// The name that the compiled class gives the mesh of a file: the stem, but for the rims of the ARTcar.
fn mesh_name(file: &str) -> &str {
    assert!(std::path::Path::new(file).extension().is_some(), "{file}");
    match std::path::Path::new(file)
        .file_stem()
        .unwrap()
        .to_str()
        .unwrap()
    {
        "wheel_L" => "wheel_L_POV_geom",
        "wheel_R" => "wheel_R_POV_geom",
        stem => stem,
    }
}

/// The body, kind, frame, sizes and mesh name of a shape.
type Flat = (usize, usize, Frame, [f64; 3], String);

/// The body axes of the port and of the compiled class are the same.
fn aligned(turn: Quat) -> bool {
    (turn.w.abs() - 1.).abs() < 1e-14
}

fn flat(shapes: &VehicleShapes, part: VehiclePart) -> Vec<Flat> {
    let of = shapes.bodies.iter().filter(|s| s.part == part);
    of.map(|s| {
        let i = &s.item;
        let (kind, sizes) = match i.kind {
            ShapeKind::Cylinder => (0, [i.radius, i.height, 0.]),
            ShapeKind::Box => (1, [i.lengths.x, i.lengths.y, i.lengths.z]),
            ShapeKind::Trimesh => (2, [0.; 3]),
            ShapeKind::Sphere => (3, [i.radius, 0., 0.]),
            other => panic!("{other:?}"),
        };
        let name = i.name.as_deref().map_or("", mesh_name).to_owned();
        (s.body, kind, i.frame, sizes, name)
    })
    .collect()
}

fn turn(a: Quat, b: Quat) -> f64 {
    let gap = |sign: f64| {
        let d = [
            a.w - sign * b.w,
            a.x - sign * b.x,
            a.y - sign * b.y,
            a.z - sign * b.z,
        ];
        d.iter().fold(0., |m: f64, v| m.max(v.abs()))
    };
    gap(1.).min(gap(-1.))
}

/// The largest difference of two shapes; infinite for another body, kind or mesh file. `aligned` for a body with the
/// axes of the compiled one.
fn distance(a: &Flat, b: &Flat, aligned: bool) -> f64 {
    if (a.0, a.1, &a.4) != (b.0, b.1, &b.4) {
        return f64::INFINITY;
    }
    let (p, q) = (a.2, b.2);
    let sizes = (0..3).map(|i| (a.3[i] - b.3[i]).abs());
    let e = sizes.fold((p.position - q.position).norm(), f64::max);
    // ChLineSegment::GetFrame takes body Y as the second axis. For a cylinder along Y the cross product of the two is
    // rounding noise, which chooses the turn about the axis of the cylinder: its direction remains. So it does on a
    // body whose Y axis is another one, where the difference is the distance (m) of the ends, some 2 cm apart.
    let along = [p.rotation.rotate(Vec3::Z), q.rotation.rotate(Vec3::Z)];
    if a.1 == 0 && !aligned {
        return e.max((along[0] - along[1]).norm() * b.3[1]);
    }
    if a.1 == 0 && along[1].cross(Vec3::Y).norm() < 1e-12 {
        return e.max((along[0] - along[1]).norm());
    }
    e.max(turn(p.rotation, q.rotation))
}

fn ends(world: &System, link: &VisualLink) -> [Vec3; 2] {
    let at = |body: usize, p| world.body(body).unwrap().point_to_world(p);
    match *link {
        VisualLink::Tsda(id, _) => {
            let s = world.spring(id).unwrap();
            [at(s.a, s.local_a), at(s.b, s.local_b)]
        }
        VisualLink::Distance(id, _) => match world.joints[id] {
            Joint::DistanceAt {
                a,
                b,
                local_a,
                local_b,
                ..
            }
            | Joint::RevoluteSpherical {
                a,
                b,
                local_a,
                local_b,
                ..
            } => [at(a, local_a), at(b, local_b)],
            ref other => panic!("{other:?}"),
        },
    }
}

/// Match each row with the nearest entry left in `list`; the largest distance.
fn pair<T>(rows: usize, mut list: Vec<T>, gap: impl Fn(usize, &T) -> f64, label: &str) -> f64 {
    let mut worst = 0f64;
    for row in 0..rows {
        let gaps = list.iter().map(|x| gap(row, x)).enumerate();
        let (i, e) = gaps
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or_else(|| panic!("{label}: no shape for row {row}"));
        assert!(e <= TOLERANCE, "{label} row {row}: {e}");
        worst = worst.max(e);
        list.swap_remove(i);
    }
    assert!(list.is_empty(), "{label}: {} more shapes", list.len());
    worst
}

#[test]
fn the_visual_shapes_match_the_compiled_wrappers() {
    let (mut worst, mut count) = (0f64, [0; 3]);
    let [body_rows, totals, shapes, links] = ["0", "1", "2", "3"].map(rows);
    for name in MODELS {
        let (m, v) = scene(name);
        let ids = bodies(name, &body_rows[name], &v.world);
        let bars = totals[name].iter().find(|t| t[0] == "6").unwrap()[2];
        for total in &totals[name] {
            let (part, vis) = (n(total[0]) as usize, n(total[1]) as usize);
            let label = format!("{} {:?} {:?}", name, PARTS[part], TYPES[vis]);
            let own = m
                .visual_shapes(&v.world, &v.vehicle, only(part, TYPES[vis]))
                .unwrap();
            let mut list = flat(&own, PARTS[part]);
            // The shapes of a chassis are in its reference frame, the others in body axes.
            if part != 0 && part != 5 {
                for shape in &mut list {
                    let turn = ids.iter().find(|b| b.0 == shape.0).unwrap().1;
                    shape.2.position = turn.rotate(shape.2.position);
                    shape.2.rotation = turn * shape.2.rotation;
                }
            }
            // The anti-roll bars show with every call.
            let always = if part == 6 { 0 } else { n(bars) as usize };
            assert_eq!(own.bodies.len(), list.len() + always, "{label}");
            assert_eq!(list.len() as f64, n(total[2]), "{label}");
            assert_eq!(own.links.len() as f64, n(total[3]), "{label}");
            assert!(own.links.iter().all(|s| s.0 == PARTS[part]), "{label}");
            // The rows stand once, under the first type that shows them.
            let of = |r: &&Row| r[0] == total[0] && r[1] == total[5];
            let cpp: Vec<Flat> = (shapes[name].iter().filter(of))
                .map(|r| {
                    let kind = n(r[3]) as usize;
                    let f = numbers(&r[4..11]);
                    let frame = Frame {
                        position: vec3(&f),
                        rotation: quat(&f[3..]),
                    };
                    let (sizes, mesh) = match kind {
                        2 => ([0.; 3], r[11]),
                        _ => ([n(r[11]), n(r[12]), n(r[13])], ""),
                    };
                    (ids[n(r[2]) as usize].0, kind, frame, sizes, mesh.to_owned())
                })
                .collect();
            count[0] += cpp.len();
            let gap = |i: usize, s: &Flat| {
                let turn = ids.iter().find(|b| b.0 == s.0).unwrap().1;
                distance(&cpp[i], s, aligned(turn))
            };
            worst = worst.max(pair(cpp.len(), list, gap, &label));
            let rows: Vec<Vec<f64>> = (links.get(name).into_iter().flatten().filter(of))
                .map(|r| numbers(&r[2..]))
                .collect();
            let gap = |i: usize, (_, link): &(VehiclePart, VisualLink)| {
                let r = &rows[i];
                let (VisualLink::Tsda(_, shape) | VisualLink::Distance(_, shape)) = *link;
                let same = match shape {
                    LinkShape::Segment => r[0] == 0.,
                    LinkShape::Spring {
                        radius,
                        resolution,
                        turns,
                    } => r[..4] == [1., radius, resolution as f64, turns],
                };
                if !same {
                    return f64::INFINITY;
                }
                let ([a, b], [c, d]) = (ends(&v.world, link), [vec3(&r[4..]), vec3(&r[7..])]);
                let way = |c: Vec3, d: Vec3| (a - c).norm().max((b - d).norm());
                way(c, d).min(way(d, c))
            };
            count[1] += rows.len();
            worst = worst.max(pair(rows.len(), own.links, gap, &label));
            count[2] += 1;
        }
    }
    println!("{count:?} shapes, links and calls, largest difference {worst:.1e}");
    assert_eq!(count, [2673, 816, 498]);
}

#[test]
fn every_group_takes_its_own_type() {
    let (m, v) = scene("LMTV");
    let all = VehicleVisualization {
        chassis: VisualizationType::Mesh,
        chassis_rear: VisualizationType::Primitives,
        suspension: VisualizationType::Primitives,
        steering: VisualizationType::Primitives,
        wheel: VisualizationType::Mesh,
        tire: VisualizationType::Primitives,
        subchassis: VisualizationType::Primitives,
        ..VehicleVisualization::default()
    };
    let shapes = m.visual_shapes(&v.world, &v.vehicle, all).unwrap();
    let count = |part| shapes.bodies.iter().filter(|s| s.part == part).count();
    let rows = &rows("1")["LMTV"];
    for (part, vis) in ["2", "1", "1", "2", "1", "1"].into_iter().enumerate() {
        let of = |r: &&Row| r[0] == part.to_string() && r[1] == vis;
        let row = rows.iter().find(of).unwrap();
        assert_eq!(count(PARTS[part]) as f64, n(row[2]), "{:?}", PARTS[part]);
    }
    let none = m.visual_shapes(&v.world, &v.vehicle, VehicleVisualization::default());
    assert_eq!(none, Ok(VehicleShapes::default()));
    // A pose that the suspension points do not have moves the shapes on the bodies out of the tolerance.
    let mut other = m;
    assert!(other.set_init_position(Frame::new(
        Vec3::new(1., 2., 0.65 + 1e-9),
        Quat::from_axis_angle(Vec3::Z, 0.3)
    )));
    let suspension = only(1, VisualizationType::Mesh);
    let list = |m: &VehicleModel| {
        let shapes = m.visual_shapes(&v.world, &v.vehicle, suspension).unwrap();
        flat(&shapes, VehiclePart::Suspension)
    };
    let (moved, own) = (list(&other), list(&m));
    let gaps = moved.iter().zip(&own).map(|(a, b)| distance(a, b, true));
    let shift = gaps.fold(0., f64::max);
    assert!(shift > 100. * TOLERANCE, "{shift}");
}

#[test]
fn other_vehicles_are_refused() {
    let (m, v) = scene("MAN_5t");
    let all = only(1, VisualizationType::Primitives);
    // The vehicle of other options: another number of axles, or a world without its bodies.
    let seven = model("MAN_7t");
    assert_eq!(
        seven.visual_shapes(&v.world, &v.vehicle, all),
        Err(ModelError::Invalid)
    );
    let (duro, w) = scene("Duro");
    let empty = System::new(Vec3::ZERO);
    for part in 0..5 {
        for (m, v) in [(&m, &v), (&duro, &w)] {
            let types = only(part, VisualizationType::Primitives);
            let shapes = m.visual_shapes(&empty, &v.vehicle, types);
            assert_eq!(shapes, Err(ModelError::Invalid), "{part}");
        }
    }
    // The Duro without the bodies and joints of its stabilizer.
    let none = VehicleVisualization::default();
    let mut world = w.world.clone();
    world.joints.clear();
    let shapes = duro.visual_shapes(&world, &w.vehicle, none);
    assert_eq!(shapes, Err(ModelError::Invalid));
}

/// Friction, restitution and the six coefficients of a smooth contact, -1 for a non-smooth one.
fn material(m: &ContactMaterial) -> [f64; 8] {
    let (f, [a, b, c, d, e, g]) = match m {
        ContactMaterial::Nsc(m) => (m.friction, [-1.; 6]),
        ContactMaterial::Smc(m) => (
            m.friction,
            [m.young_modulus, m.poisson_ratio, m.kn, m.gn, m.kt, m.gt],
        ),
    };
    assert_eq!(f.static_friction, f.sliding_friction);
    [f.sliding_friction, f.restitution, a, b, c, d, e, g].map(f64::from)
}

/// Triangles, and those without area, of a Wavefront file, and the sum of j k_j over their vertex indices k_j. The
/// compiled contact meshes keep the triangles without area.
fn triangles(path: &str) -> ([f64; 3], Vec<[usize; 3]>) {
    let report = ObjReport::from_obj(&file(path).unwrap(), false, false).unwrap();
    let indices = report.indices.iter().flatten().enumerate();
    let sum = indices.fold(0., |s, (j, &k)| s + (j as f64 + 1.) * k as f64);
    let flat = &report.degenerate_faces;
    let kept = report.indices.iter().enumerate();
    let kept = kept.filter(|(i, _)| !flat.contains(i)).map(|(_, t)| *t);
    (
        [report.indices.len() as f64, flat.len() as f64, sum],
        kept.collect(),
    )
}

fn weighted(points: impl Iterator<Item = Vec3>) -> Vec3 {
    let list = points.enumerate();
    list.fold(Vec3::ZERO, |s, (i, p)| s + (i as f64 + 1.) * p)
}

/// Compare the shapes of a chassis with its rows of kind 5; the largest difference.
fn contact(own: &CollisionModel, rows: &[&Row], path: Option<&str>, label: &str) -> f64 {
    assert_eq!(own.num_shapes(), rows.len(), "{label}");
    let mut worst = 0f64;
    let mut close = |a: f64, b: f64, what: &str| {
        let e = (a - b).abs() / b.abs().max(1.);
        assert!(e <= CONTACT, "{label} {what}: {a} against {b}");
        worst = worst.max(e);
    };
    for (s, row) in own.shape_instances().iter().zip(rows) {
        let r = numbers(&row[2..]);
        let (code, lengths, points, faces, radius) = match s.shape.geometry() {
            ShapeGeometry::Box(Some(b)) => (0., b.lengths(), &[][..], &[][..], 0.),
            ShapeGeometry::ConvexHull(points) => (1., Vec3::ZERO, &points[..], &[][..], 0.),
            ShapeGeometry::TriangleMesh {
                mesh: Some(m),
                is_static: false,
                is_convex: false,
                radius,
            } => (2., Vec3::ZERO, m.vertices(), m.faces(), *radius),
            other => panic!("{label}: {other:?}"),
        };
        assert_eq!(code, r[0], "{label}");
        let p = s.frame.position;
        for (a, b) in [p.x, p.y, p.z].iter().zip(&r[1..4]) {
            close(*a, *b, "position");
        }
        close(turn(s.frame.rotation, quat(&r[4..])), 0., "rotation");
        for (a, b) in [lengths.x, lengths.y, lengths.z].iter().zip(&r[8..11]) {
            close(*a, *b, "lengths");
        }
        assert_eq!(material(s.shape.material().unwrap()), r[11..19], "{label}");
        let ([all, _, sum], kept) = match code {
            2. => triangles(path.unwrap()),
            _ => Default::default(),
        };
        assert_eq!([points.len() as f64, all], r[19..21], "{label}");
        assert_eq!(faces, kept, "{label}");
        assert_eq!(sum, r[25], "{label}");
        assert_eq!(radius, r[21], "{label}");
        let sum = weighted(points.iter().copied());
        for (a, b) in [sum.x, sum.y, sum.z].iter().zip(&r[22..25]) {
            close(*a, *b, "points");
        }
    }
    worst
}

/// The contact shapes, family, group and mask of every chassis for the four collision types, in a smooth contact
/// system for PRIMITIVES and MESH, and the number of shapes that the visualization type COLLISION then shows.
#[test]
fn the_chassis_contact_shapes_match_the_compiled_wrappers() {
    let (totals, shapes) = (rows("4"), rows("5"));
    let (mut worst, mut count) = (0f64, [0; 2]);
    let method = |kind: usize| [ContactMethod::Nsc, ContactMethod::Smc][kind % 2];
    for name in MODELS {
        for (kind, collision) in COLLISION.into_iter().enumerate() {
            let mut m = model(name);
            m.set_contact_method(method(kind));
            m.set_chassis_collision_type(collision);
            let v = m.initialize_with(&file).unwrap();
            let own = m.chassis_collision_models(method(kind), &file).unwrap();
            let of = |r: &&Row| r[0] == kind.to_string();
            let totals: Vec<&Row> = totals[name].iter().filter(of).collect();
            assert_eq!(own.len(), totals.len(), "{name}");
            let show = VehicleVisualization {
                chassis: VisualizationType::Collision,
                chassis_rear: VisualizationType::Collision,
                ..VehicleVisualization::default()
            };
            let visual = m.visual_shapes(&v.world, &v.vehicle, show).unwrap();
            for (i, (own, total)) in own.iter().zip(totals).enumerate() {
                let label = format!("{name} {collision:?} chassis {i}");
                let total = numbers(total);
                assert_eq!(total[1], i as f64);
                let values = own.as_ref().map_or([0., 0., -1., 0., 0.], |m| {
                    [
                        m.num_shapes() as f64,
                        1.,
                        f64::from(m.family()),
                        f64::from(m.family_group()),
                        f64::from(m.family_mask()),
                    ]
                });
                assert_eq!(values, total[2..7], "{label}");
                let part = [VehiclePart::Chassis, VehiclePart::ChassisRear][i];
                assert_eq!(flat(&visual, part).len() as f64, total[7], "{label}");
                count[0] += 1;
                let Some(own) = own else { continue };
                let key = [kind.to_string(), i.to_string()];
                let of = |r: &&Row| r[0] == key[0] && r[1] == key[1];
                let list: Vec<&Row> = shapes[name].iter().filter(of).collect();
                let path = m.contact_files().unwrap().first().copied();
                worst = worst.max(contact(own, &list, path, &label));
                count[1] += list.len();
            }
        }
    }
    for class in CLASSES {
        for (kind, collision) in COLLISION.into_iter().enumerate() {
            let smc = ContactMethod::Smc;
            let own = chassis_collision_model(class, collision, smc, &file, true).unwrap();
            let of = |r: &&Row| r[0] == kind.to_string();
            let list: Vec<&Row> = shapes[class].iter().filter(of).collect();
            let label = format!("{class} {collision:?}");
            assert_eq!(own.is_some(), !list.is_empty(), "{label}");
            count[1] += list.len();
            if let Some(own) = own {
                let path = chassis_contact(class, collision, true).unwrap().file;
                worst = worst.max(contact(&own, &list, path, &label));
            }
        }
    }
    println!("{count:?} chassis and shapes, largest difference {worst:.1e}");
    assert_eq!(count, [104, shapes.values().map(Vec::len).sum()]);
}

/// The documented type NONE has no contact shapes, and the visualization type COLLISION shows the hulls, or the mesh
/// file of a chassis without contact shapes; the compiled classes differ (the tests above).
#[test]
fn the_documented_chassis_shapes_are_the_default() {
    for name in ["Duro", "mrole_Full", "HMMWV_Full"] {
        let mut m = model(name);
        m.set_compiled_quirks(false);
        let models = m
            .chassis_collision_models(ContactMethod::Nsc, &file)
            .unwrap();
        assert!(models.iter().all(Option::is_none), "{name}");
    }
    let (none, smc) = (ChassisCollision::None, ContactMethod::Smc);
    let trailer = chassis_collision_model("Kraz_trailer_Chassis", none, smc, &file, false);
    assert!(trailer.unwrap().is_none());
    let mut m = model("HMMWV_Full");
    m.set_compiled_quirks(false);
    for (collision, mesh) in [
        (ChassisCollision::Hulls, "hmmwv_chassis_col"),
        (ChassisCollision::None, "hmmwv_chassis"),
    ] {
        m.set_chassis_collision_type(collision);
        let v = m.initialize_with(&file).unwrap();
        let types = only(0, VisualizationType::Collision);
        let shapes = m.visual_shapes(&v.world, &v.vehicle, types).unwrap();
        let names: Vec<_> = flat(&shapes, VehiclePart::Chassis)
            .into_iter()
            .map(|s| s.4)
            .collect();
        assert_eq!(names, [mesh]);
    }
}

/// The rim contact cylinders of the HMMWV have the wheel family and pass through other wheels; the compiled rims have
/// the family 0, since ChWheel.cpp:60 looks for the collision model before Construct makes it.
#[test]
fn the_rims_have_the_wheel_family_by_default() {
    let mut m = model("HMMWV_Full");
    for (quirks, family, collides) in [(true, 0, true), (false, 2, false)] {
        m.set_compiled_quirks(quirks);
        let axles = m
            .spindle_collision_models(ContactMethod::Nsc, &file)
            .unwrap();
        assert_eq!(axles.len(), 2);
        for own in axles.iter().flatten() {
            let own = own.as_ref().unwrap();
            assert_eq!(own.family(), family);
            assert_eq!(own.collides_with(2), Some(collides));
        }
    }
}

fn largest_text() -> String {
    let text = file("hmmwv/hmmwv_chassis_col.obj").unwrap();
    let limit = chrono_rs::vehicle_models::contact::MAX_FILE_TEXT;
    format!("{text}{}", "#".repeat(limit - text.len()))
}

#[test]
fn files_are_asked_for_and_checked() {
    let nsc = ContactMethod::Nsc;
    // data/vehicle has no contact mesh of the Sedan tire.
    let mut sedan = model("Sedan");
    sedan.set_tire_type(TireKind::RigidMesh);
    assert_eq!(sedan.contact_files(), Ok(vec!["sedan/tire.obj"]));
    let missing = ModelError::MissingFile("sedan/tire.obj");
    assert_eq!(sedan.initialize_with(&file).unwrap_err(), missing);
    let spindles = sedan.spindle_collision_models(nsc, &file);
    assert_eq!(spindles.unwrap_err(), missing);

    let mut gator = model("Gator");
    assert_eq!(gator.contact_files(), Ok(vec![]));
    gator.set_tire_type(TireKind::RigidMesh);
    gator.set_chassis_collision_type(ChassisCollision::Hulls);
    let files = [
        "gator/gator_chassis_col.obj",
        "gator/gator_tireF_coarse.obj",
        "gator/gator_tireR_coarse.obj",
    ];
    assert_eq!(gator.contact_files(), Ok(files.to_vec()));
    for refused in files {
        let without = |path: &str| file(path).filter(|_| path != refused);
        let error = gator.initialize_with(&without).unwrap_err();
        assert_eq!(error, ModelError::MissingFile(refused));
        let broken = |path: &str| match path == refused {
            true => Some("f 1 2 3\n".to_owned()),
            false => file(path),
        };
        let error = gator.initialize_with(&broken).unwrap_err();
        assert_eq!(error, ModelError::Invalid);
    }

    let mut hmmwv = model("HMMWV_Full");
    hmmwv.set_chassis_collision_type(ChassisCollision::Mesh);
    let text = largest_text();
    let whole = |_: &str| Some(text.clone());
    assert!(hmmwv.chassis_collision_models(nsc, &whole).is_ok());
    let longer = |_: &str| Some(format!("{text}#"));
    let error = hmmwv.chassis_collision_models(nsc, &longer).unwrap_err();
    assert_eq!(error, ModelError::Invalid);
}

/// The rows of a spindle: its contact shapes in order.
type Spindles = BTreeMap<(usize, usize, usize), Vec<Vec<f64>>>;

/// TireModelType::RIGID and RIGID_MESH, and the rim shapes with TMeasy tires: the mass of the vehicle, the mass and
/// inertia of every spindle, and every contact shape with its place, friction, family and mask.
#[test]
fn the_spindles_match_the_compiled_wrappers() {
    let mut table = BTreeMap::<&str, Spindles>::new();
    for line in include_str!("models-wrapper-rigid.csv").lines() {
        let row: Row = line.split(',').collect();
        let r = numbers(&row[1..]);
        let key = (r[0] as usize, r[1] as usize, r[2] as usize);
        let spindles = table.entry(row[0]).or_default();
        spindles.entry(key).or_default().push(r[3..].to_vec());
    }
    let (mut largest, mut count) = (0_f64, 0);
    let mut close = |a: f64, b: f64, name: &str| {
        let e = (a - b).abs() / b.abs().max(1.);
        assert!(e <= RIGID, "{name}: {a} against {b}");
        largest = largest.max(e);
    };
    for name in MODELS {
        for (kind, tire) in [TireKind::Rigid, TireKind::RigidMesh, TireKind::TMeasy]
            .into_iter()
            .enumerate()
        {
            if (name, tire) == ("Sedan", TireKind::RigidMesh) || name == "BMW_E90" {
                continue;
            }
            if name == "Kraz" && tire != TireKind::TMeasy {
                continue;
            }
            let mut m = model(name);
            m.set_tire_type(tire);
            let own = m
                .spindle_collision_models(ContactMethod::Nsc, &file)
                .unwrap();
            let own_axles = own.len();
            let v = m.initialize_with(&file);
            let twins = name == "CityBus" && kind < 2;
            if twins {
                // A body of the port has one contact shape.
                let two = ModelError::Unsupported("two rigid tires on one spindle");
                assert_eq!(v.as_ref().unwrap_err(), &two);
            }
            for (axle, pair) in own.iter().enumerate() {
                for (side, own) in pair.iter().enumerate() {
                    let label = format!("{name} {tire:?} axle {axle} side {side}");
                    let rows = table.get(name).and_then(|t| t.get(&(kind, axle, side)));
                    assert_eq!(own.is_some(), rows.is_some(), "{label}");
                    let (Some(own), Some(rows)) = (own, rows) else {
                        continue;
                    };
                    assert_eq!(own.num_shapes(), rows.len(), "{label}");
                    for (s, r) in own.shape_instances().iter().zip(rows) {
                        count += 1;
                        assert_eq!(rows.len() as f64, r[8], "{label}");
                        let (code, shape) = match s.shape.geometry() {
                            ShapeGeometry::Cylinder(Some(c)) => {
                                let (p, q) = (s.frame.position, s.frame.rotation);
                                close(turn(q, quat(&r[15..])), 0., &label);
                                (0., [c.radius(), c.height(), p.x, p.y, p.z])
                            }
                            ShapeGeometry::TriangleMesh {
                                mesh: Some(mesh),
                                is_static: false,
                                is_convex: false,
                                radius,
                            } => {
                                assert_eq!(*radius, r[12], "{label}");
                                let points = mesh.vertices().iter();
                                let p = weighted(points.map(|&p| s.frame.transform_point(p)));
                                for (a, b) in [p.x, p.y, p.z].iter().zip(&r[13..16]) {
                                    close(*a, *b, &label);
                                }
                                let files = m.contact_files().unwrap();
                                let ([all, ..], kept) = triangles(files[axle.min(files.len() - 1)]);
                                assert_eq!(mesh.faces(), kept, "{label}");
                                (1., [mesh.vertices().len() as f64, all, r[12], r[13], r[14]])
                            }
                            other => panic!("{label}: {other:?}"),
                        };
                        assert_eq!(code, r[9], "{label}");
                        for (a, b) in shape.iter().zip(&r[10..15]) {
                            close(*a, *b, &label);
                        }
                        assert_eq!(material(s.shape.material().unwrap())[0], r[19], "{label}");
                        let filter = [f64::from(own.family()), f64::from(own.family_mask())];
                        assert_eq!(filter, r[20..22], "{label}");
                    }
                    let Ok(v) = &v else { continue };
                    let wheels: Vec<usize> = v.vehicle.wheels().collect();
                    let spindle = v.world.wheel_spindle(wheels[2 * axle + side]).unwrap();
                    let body = v.world.body(spindle).unwrap();
                    let r = &rows[0];
                    // GetMass of some suspension classes miscounts bodies: Axle::compiled_mass names them.
                    let suspensions = (0..own_axles).map(|i| v.vehicle.suspension(i).unwrap());
                    let mut mass = v.mass().unwrap()
                        + suspensions
                            .map(|a| a.compiled_mass(&v.world).unwrap() - a.mass(&v.world).unwrap())
                            .sum::<f64>();
                    if name == "Duro" {
                        // The roll stabilizer, the last six bodies, is in the system only.
                        let last = v.world.bodies().iter().rev().take(6);
                        mass -= last.map(Body::mass).sum::<f64>();
                    }
                    close(mass, r[0], "vehicle mass");
                    close(body.mass(), r[1], "spindle mass");
                    let i = [body.inertia.x, body.inertia.y, body.inertia.z];
                    for (a, b) in i.iter().zip(&r[2..5]) {
                        close(*a, *b, "spindle inertia");
                    }
                    assert_eq!(&r[5..8], &[0.; 3], "{label}");
                    if kind == 2 {
                        continue;
                    }
                    // The world detects the contacts of the tire shape, the last one of the spindle.
                    let tire = &own.shape_instances()[rows.len() - 1];
                    let id = wheels[2 * axle + side];
                    assert_eq!(v.world.tire_template(id), Some(Some("RigidTire")));
                    let frame = body.reference_to_com;
                    close((frame.position - tire.frame.position).norm(), 0., &label);
                    close(turn(frame.rotation, tire.frame.rotation), 0., &label);
                    match tire.shape.geometry() {
                        ShapeGeometry::Cylinder(c) => assert_eq!(body.cylinder, *c, "{label}"),
                        ShapeGeometry::TriangleMesh { mesh, radius, .. } => {
                            let own = body.mesh.as_ref().unwrap();
                            // The world welds the vertices at one place.
                            let corners = |v: &[Vec3], f: &[[usize; 3]]| -> Vec<Vec3> {
                                f.iter().flatten().map(|&i| v[i]).collect()
                            };
                            let mesh = mesh.as_ref().unwrap();
                            assert_eq!(
                                corners(own.vertices(), own.faces()),
                                corners(mesh.vertices(), mesh.faces()),
                                "{label}"
                            );
                            assert_eq!(body.mesh_sweep_radius, *radius, "{label}");
                        }
                        other => panic!("{label}: {other:?}"),
                    }
                    let friction = material(tire.shape.material().unwrap())[0];
                    assert_eq!(body.material.friction, Some(friction), "{label}");
                    assert_eq!(i32::from(body.family), own.family(), "{label}");
                }
            }
        }
    }
    println!("{count} spindle shapes: largest relative difference {largest:.1e}");
    let lines = include_str!("models-wrapper-rigid.csv").lines().count();
    assert_eq!(count, lines);
}

/// A smoke test without C++ values: the truck settles on a fixed box with its spindles one tire radius above it, on
/// contact cylinders and on contact meshes.
#[test]
fn a_truck_stands_on_its_rigid_tires() {
    for tire in [TireKind::Rigid, TireKind::RigidMesh] {
        let mut m = VehicleModel::new("MAN_5t").unwrap();
        m.set_tire_type(tire);
        assert!(m.set_init_position(Frame::new(0.65 * Vec3::Z, Quat::IDENTITY)));
        let mut v = m.initialize_with(&file).unwrap();
        let mut ground = Body::cuboid(1., -0.5 * Vec3::Z, Vec3::new(40., 40., 1.)).unwrap();
        ground.fixed = true;
        v.world.add_body(ground);
        for _ in 0..1500 {
            v.synchronize(&DriverCommands::default()).unwrap();
            v.advance(1e-3).unwrap();
        }
        for wheel in v.vehicle.wheels() {
            let spindle = v.world.wheel_spindle(wheel).unwrap();
            let z = v.world.body(spindle).unwrap().position.z;
            assert!((z - 0.629).abs() < 5e-3, "{tire:?}: spindle at {z} m");
        }
    }
}

#[test]
fn hmmwv_chassis_collision_geometry() {
    use chrono_rs::{
        physics::contact_material::ContactMaterialData,
        utils::body_geometry::{BodyGeometry, ConvexHullsShape, SphereShape},
    };
    let mut geometry = BodyGeometry {
        materials: vec![ContactMaterialData::default()],
        coll_spheres: vec![SphereShape::new(chrono_rs::math::Vec3::Z, 0.4, 0)],
        ..BodyGeometry::default()
    };
    for name in ["HMMWV_Full", "HMMWV_Reduced"] {
        let model = VehicleModel::new(name).unwrap();
        for method in [ContactMethod::Nsc, ContactMethod::Smc] {
            let collision = model.chassis_collision_geometry(method, &geometry).unwrap();
            assert_eq!(collision.shape_instances().len(), 1);
            assert!(
                matches!(collision.shape_instances()[0].shape.geometry(),ShapeGeometry::Sphere(Some(s)) if s.radius()==0.4)
            );
        }
    }
    assert!(VehicleModel::new("Sedan")
        .unwrap()
        .chassis_collision_geometry(ContactMethod::Nsc, &geometry)
        .is_err());
    let model = VehicleModel::new("HMMWV_Full").unwrap();
    geometry.materials.clear();
    assert!(model
        .chassis_collision_geometry(ContactMethod::Nsc, &geometry)
        .is_err());
    geometry.coll_spheres.clear();
    assert!(model
        .chassis_collision_geometry(ContactMethod::Nsc, &geometry)
        .is_err());
    geometry.materials.push(ContactMaterialData::default());
    geometry.coll_hulls.push(ConvexHullsShape {
        hulls: Vec::new(),
        material: 0,
        is_mutable: false,
    });
    assert!(model
        .chassis_collision_geometry(ContactMethod::Nsc, &geometry)
        .is_err());
}

#[test]
fn installed_hmmwv_chassis_geometry() {
    use chrono_rs::{
        physics::contact_material::ContactMaterialData,
        utils::body_geometry::{BodyGeometry, SphereShape},
    };
    let geometry = BodyGeometry {
        materials: vec![ContactMaterialData::default()],
        coll_spheres: vec![SphereShape::new(chrono_rs::math::Vec3::Z, 0.4, 0)],
        ..BodyGeometry::default()
    };
    let mut model = VehicleModel::new("HMMWV_Reduced").unwrap();
    model.set_tire_type(TireKind::TMeasy);
    model.set_chassis_collision_type(ChassisCollision::Mesh);
    for method in [ContactMethod::Nsc, ContactMethod::Smc] {
        model.set_contact_method(method);
        let mut car = model
            .initialize_with_geometry(&|_| None, Some(&geometry))
            .unwrap();
        let body = car.world.body(car.chassis_body()).unwrap();
        assert!(body.collide);
        assert_eq!(body.collision_shape_count(), 1);
        assert!(body.material.friction.is_some());
        let before = car.world.bodies().len();
        assert!(model
            .initialize_in_with_geometry(
                (&mut car.world, &mut car.train, &mut car.links),
                &|_| None,
                Some(&BodyGeometry::default())
            )
            .is_err());
        assert_eq!(car.world.bodies().len(), before);
    }
}

/// The C++ ChBodyGeometry and Bullet reference in src/tests/rust/hmmwv-chassis-materials.sh.
/// Read both contacts before solving, then drop the first witness and check that the solver's
/// callback still receives the coefficients of the surviving child.
#[test]
fn installed_hmmwv_per_shape_materials() {
    use chrono_rs::{
        multicore_contact::contacts::AddContactCallback,
        physics::{contact_material::ContactMaterialData, Composite, Hit},
        utils::body_geometry::{BodyGeometry, SphereShape},
    };
    use std::sync::{Arc, Mutex};

    let geometry = BodyGeometry {
        materials: vec![
            ContactMaterialData {
                mu: 0.125,
                cr: 0.25,
                kn: 40000.,
                ..Default::default()
            },
            ContactMaterialData {
                mu: 0.5,
                cr: 0.125,
                kn: 80000.,
                ..Default::default()
            },
        ],
        coll_spheres: vec![
            SphereShape::new(-Vec3::X, 0.4, 1),
            SphereShape::new(Vec3::X, 0.4, 0),
        ],
        ..BodyGeometry::default()
    };
    let coefficients = |m: Composite| match m {
        Composite::Nsc(m) => [m.static_friction, m.restitution, 0.],
        Composite::Smc(m) => [m.mu_eff, m.cr_eff, m.kn],
    };
    for name in ["HMMWV_Full", "HMMWV_Reduced"] {
        let mut model = VehicleModel::new(name).unwrap();
        model.set_tire_type(TireKind::TMeasy);
        assert!(model.set_init_position(Frame::IDENTITY));
        for method in [ContactMethod::Nsc, ContactMethod::Smc] {
            model.set_contact_method(method);
            let mut car = model
                .initialize_with_geometry(&|_| None, Some(&geometry))
                .unwrap();
            for x in [1., -1.] {
                let mut ground = Body::new(1., Vec3::new(x, 0., -0.59)).unwrap();
                ground.fixed = true;
                ground.radius = 0.2;
                car.world.add_body(ground);
            }
            let pairs = car.world.contact_candidates().unwrap();
            assert_eq!(pairs.len(), 2);
            let smc = method == ContactMethod::Smc;
            let mut sides = Vec::new();
            for (hit, m) in &pairs {
                assert!(hit.a == car.chassis_body() || hit.b == car.chassis_body());
                let left = hit.contact.point_a.x < 0.;
                sides.push(left);
                let expected = if left {
                    [0.5, 0.125, if smc { 140000. } else { 0. }]
                } else {
                    [0.125, 0.25, if smc { 120000. } else { 0. }]
                };
                assert_eq!(coefficients(*m), expected);
            }
            assert_ne!(sides[0], sides[1]);

            // Contact between two compounds selects different children. Swap the
            // relative positions to exercise both halves of the dispatcher key.
            let chassis = car.world.body(car.chassis_body()).unwrap();
            for direction in [1., -1.] {
                let mut isolated = System::new(Vec3::ZERO);
                if smc {
                    assert!(isolated.set_smc(Some(Default::default())));
                }
                isolated.add_body(chassis.clone());
                let mut other = chassis.clone();
                other.fixed = true;
                other.position += Vec3::new(direction * 2., 0., -0.79);
                isolated.add_body(other);
                let candidates = isolated.contact_candidates().unwrap();
                assert_eq!(candidates.len(), 1);
                assert_eq!(
                    coefficients(candidates[0].1),
                    [0.125, 0.125, if smc { 60000. } else { 0. }]
                );
                isolated.step(1e-4).unwrap();
                assert_eq!(isolated.contact_reports().len(), 1);
                assert!(isolated.contact_reports()[0].force.norm() > 0.);
            }
            let seen = Arc::new(Mutex::new(Vec::new()));
            let recorded = seen.clone();
            car.world
                .register_add_contact_callback(Some(AddContactCallback::new(
                    move |_: &Hit, m: &mut Composite| {
                        recorded.lock().unwrap().push(coefficients(*m))
                    },
                )));
            let keep_left = sides[1];
            car.world
                .step_filtered(
                    1e-4,
                    |_, _| true,
                    |hit| (hit.contact.point_a.x < 0.) == keep_left,
                )
                .unwrap();
            assert_eq!(*seen.lock().unwrap(), vec![coefficients(pairs[1].1)]);
        }
    }
}
