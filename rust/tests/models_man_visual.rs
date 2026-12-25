//! `SetChassisVisualizationType`, `SetSuspensionVisualizationType`, `SetSteeringVisualizationType`,
//! `SetWheelVisualizationType` and `SetTireVisualizationType` of `man::MAN_5t`, `man::MAN_7t` and `man::MAN_10t`
//! ([VehicleModel::visual_shapes]) against the compiled wrappers (src/tests/rust/models-man-visual.sh,
//! models-man-visual.csv: the format stands there), each with the four types: every shape on a body with its kind,
//! frame and size or mesh file, and every spring and segment along a link with its end points.
use chrono_rs::{
    axle::{LinkShape, VisualLink},
    joints::Joint,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::System,
    vehicle_core::record::ShapeKind,
    vehicle_models::wrapper::{
        ModelError, ModelVehicle, TireKind, VehicleModel, VehiclePart, VehicleShapes,
        VehicleVisualization,
    },
};

// Positions, lengths (m) and quaternion components; the largest measured difference is 2.7e-15.
const TOLERANCE: f64 = 2e-14;

const MODELS: [&str; 3] = ["MAN_5t", "MAN_7t", "MAN_10t"];
const PARTS: [VehiclePart; 5] = [
    VehiclePart::Chassis,
    VehiclePart::Suspension,
    VehiclePart::Steering,
    VehiclePart::Wheel,
    VehiclePart::Tire,
];
const TYPES: [VisualizationType; 4] = [
    VisualizationType::None,
    VisualizationType::Primitives,
    VisualizationType::Mesh,
    VisualizationType::Collision,
];
const MESHES: [&str; 5] = [
    "MAN/meshes/MAN_5t_chassis.obj",
    "MAN/meshes/MAN_7t_chassis.obj",
    "MAN/meshes/MAN_10t_chassis.obj",
    "MAN/meshes/MAN_rim.obj",
    "MAN/meshes/MAN_tire.obj",
];

/// The rows of a kind and model, without these two columns.
fn rows(kind: usize, model: usize) -> Vec<Vec<f64>> {
    include_str!("models-man-visual.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == kind as f64 && r[1] == model as f64)
        .map(|r| r[2..].to_vec())
        .collect()
}

fn scene(model: usize) -> (VehicleModel, ModelVehicle) {
    let mut m = VehicleModel::new(MODELS[model]).unwrap();
    assert!(m.set_init_position(Frame::new(
        Vec3::new(1., 2., 0.65),
        Quat::from_axis_angle(Vec3::Z, 0.3)
    )));
    let vehicle = m.initialize().unwrap();
    (m, vehicle)
}

fn only(part: usize, vis: VisualizationType) -> VehicleVisualization {
    let mut types = VehicleVisualization::default();
    *[
        &mut types.chassis,
        &mut types.suspension,
        &mut types.steering,
        &mut types.wheel,
        &mut types.tire,
    ][part] = vis;
    types
}

fn vec3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// The body of the port at the position of each compiled body: the one body within 1e-9 m.
fn bodies(model: usize, world: &System) -> Vec<usize> {
    let list: Vec<usize> = rows(0, model)
        .iter()
        .enumerate()
        .map(|(i, row)| {
            assert_eq!(row[0], i as f64);
            let near = |b: &usize| (world.body(*b).unwrap().position - vec3(&row[1..])).norm();
            let found: Vec<usize> = (0..world.bodies().len())
                .filter(|b| near(b) < 1e-9)
                .collect();
            assert_eq!(found.len(), 1, "{} body {i}", MODELS[model]);
            found[0]
        })
        .collect();
    assert_eq!(list.len(), world.bodies().len());
    list
}

/// The kind, frame and three sizes of each shape of a compiled row and of the port.
type Flat = (usize, usize, Vec3, Quat, [f64; 3]);

fn flat(shapes: &VehicleShapes) -> Vec<Flat> {
    let flat = |s: &chrono_rs::vehicle_models::wrapper::VehicleShape| {
        let i = &s.item;
        let (kind, sizes) = match i.kind {
            ShapeKind::Cylinder => (0, [i.radius, i.height, 0.]),
            ShapeKind::Box => (1, [i.lengths.x, i.lengths.y, i.lengths.z]),
            ShapeKind::Trimesh => {
                let file = MESHES.iter().position(|m| Some(*m) == i.name.as_deref());
                (2, [file.unwrap() as f64, 0., 0.])
            }
            other => panic!("{other:?}"),
        };
        (s.body, kind, i.frame.position, i.frame.rotation, sizes)
    };
    shapes.bodies.iter().map(flat).collect()
}

/// The largest difference of two shapes; infinite for another body, kind or mesh file.
fn distance(a: &Flat, b: &Flat) -> f64 {
    if (a.0, a.1) != (b.0, b.1) || (a.1 == 2 && a.4 != b.4) {
        return f64::INFINITY;
    }
    let sizes = (0..3).map(|i| (a.4[i] - b.4[i]).abs());
    // ChLineSegment::GetFrame takes body Y as the second axis. For a cylinder along Y the cross product of the two is
    // rounding noise, which chooses the turn about the axis of the cylinder: its direction remains.
    let along = [a.3.rotate(Vec3::Z), b.3.rotate(Vec3::Z)];
    if a.1 == 0 && along[1].cross(Vec3::Y).norm() < 1e-12 {
        let e = (a.2 - b.2).norm().max((along[0] - along[1]).norm());
        return sizes.fold(e, f64::max);
    }
    let turn = |sign: f64| {
        let d = [
            a.3.w - sign * b.3.w,
            a.3.x - sign * b.3.x,
            a.3.y - sign * b.3.y,
            a.3.z - sign * b.3.z,
        ];
        d.iter().fold(0., |m: f64, v| m.max(v.abs()))
    };
    sizes.fold((a.2 - b.2).norm().max(turn(1.).min(turn(-1.))), f64::max)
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
fn the_shapes_match_the_compiled_wrappers() {
    let (mut worst, mut count) = (0f64, [0; 2]);
    for (model, name) in MODELS.iter().enumerate() {
        let (m, v) = scene(model);
        let ids = bodies(model, &v.world);
        let (totals, shapes, links) = (rows(1, model), rows(2, model), rows(3, model));
        assert_eq!(totals.len(), 20);
        for total in &totals {
            let (part, vis) = (total[0] as usize, total[1] as usize);
            let label = format!("{} {:?} {:?}", name, PARTS[part], TYPES[vis]);
            let own = m
                .visual_shapes(&v.world, &v.vehicle, only(part, TYPES[vis]))
                .unwrap();
            assert_eq!(
                [own.bodies.len() as f64, own.links.len() as f64],
                [total[2], total[3]],
                "{label}"
            );
            assert!(own.bodies.iter().all(|s| s.part == PARTS[part]), "{label}");
            assert!(own.links.iter().all(|s| s.0 == PARTS[part]), "{label}");
            let of = |r: &&Vec<f64>| r[..2] == total[..2];
            let cpp: Vec<Flat> = shapes
                .iter()
                .filter(of)
                .map(|r| {
                    let q = Quat::new(r[7], r[8], r[9], r[10]);
                    let sizes = [r[11], r[12], r[13]];
                    (ids[r[2] as usize], r[3] as usize, vec3(&r[4..]), q, sizes)
                })
                .collect();
            worst = worst.max(pair(
                cpp.len(),
                flat(&own),
                |i, s| distance(&cpp[i], s),
                &label,
            ));
            let rows: Vec<_> = links.iter().filter(of).collect();
            let gap = |i: usize, (_, link): &(VehiclePart, VisualLink)| {
                let r = rows[i];
                let (VisualLink::Tsda(_, shape) | VisualLink::Distance(_, shape)) = *link;
                let same = match shape {
                    LinkShape::Segment => r[2] == 0.,
                    LinkShape::Spring {
                        radius,
                        resolution,
                        turns,
                    } => r[2..6] == [1., radius, resolution as f64, turns],
                };
                if !same {
                    return f64::INFINITY;
                }
                let ([a, b], [c, d]) = (ends(&v.world, link), [vec3(&r[6..]), vec3(&r[9..])]);
                let way = |c: Vec3, d: Vec3| (a - c).norm().max((b - d).norm());
                way(c, d).min(way(d, c))
            };
            worst = worst.max(pair(rows.len(), own.links, gap, &label));
            count[0] += cpp.len();
            count[1] += rows.len();
            // A second call with NONE. The compiled three-link axles leave the shapes of the triangle and link bodies
            // (RemoveVisualizationAssets does not name them); the port shows the last type only.
            assert_eq!(total[4] > 0., part == 1 && vis > 0, "{label}");
        }
    }
    assert_eq!(count, [471, 108]);
    println!("471 shapes and 108 links, largest difference {worst:.1e}");
}

#[test]
fn every_group_takes_its_own_type() {
    let (m, v) = scene(2);
    let all = VehicleVisualization {
        chassis: VisualizationType::Mesh,
        suspension: VisualizationType::Primitives,
        steering: VisualizationType::Primitives,
        wheel: VisualizationType::Mesh,
        tire: VisualizationType::Primitives,
    };
    let shapes = m.visual_shapes(&v.world, &v.vehicle, all).unwrap();
    let count = |part| shapes.bodies.iter().filter(|s| s.part == part).count();
    let rows = rows(1, 2);
    let expected = |part: f64, vis: f64| {
        let row = rows.iter().find(|r| r[0] == part && r[1] == vis).unwrap();
        row[2] as usize
    };
    assert_eq!(count(VehiclePart::Chassis), expected(0., 2.));
    assert_eq!(count(VehiclePart::Suspension), expected(1., 1.));
    assert_eq!(count(VehiclePart::Steering), expected(2., 1.));
    assert_eq!(count(VehiclePart::Wheel), expected(3., 2.));
    assert_eq!(count(VehiclePart::Tire), expected(4., 1.));
    let none = m.visual_shapes(&v.world, &v.vehicle, VehicleVisualization::default());
    assert_eq!(none, Ok(VehicleShapes::default()));
    // A pose that the suspension points do not have moves the shapes on the bodies out of the tolerance.
    let mut other = m;
    assert!(other.set_init_position(Frame::new(
        Vec3::new(1., 2., 0.65 + 1e-9),
        Quat::from_axis_angle(Vec3::Z, 0.3)
    )));
    let moved = other
        .visual_shapes(&v.world, &v.vehicle, only(1, VisualizationType::Mesh))
        .unwrap();
    let own = m
        .visual_shapes(&v.world, &v.vehicle, only(1, VisualizationType::Mesh))
        .unwrap();
    let shift = flat(&moved)
        .iter()
        .zip(&flat(&own))
        .map(|(a, b)| distance(a, b))
        .fold(0., f64::max);
    assert!(shift > 100. * TOLERANCE, "{shift}");
}

#[test]
fn missing_data_and_other_vehicles_are_refused() {
    let (m, v) = scene(0);
    let all = only(1, VisualizationType::Primitives);
    // The vehicle of other options: another number of axles, or a world without its bodies.
    let (seven, _) = scene(1);
    assert_eq!(
        seven.visual_shapes(&v.world, &v.vehicle, all),
        Err(ModelError::Invalid)
    );
    for part in 0..5 {
        let shapes = m.visual_shapes(
            &System::new(Vec3::ZERO),
            &v.vehicle,
            only(part, VisualizationType::Primitives),
        );
        assert_eq!(shapes, Err(ModelError::Invalid), "{part}");
    }
    // The tables hold no visualization data of the HMMWV chassis and rim: an error, not an empty list.
    let mut car = VehicleModel::new("HMMWV_Full").unwrap();
    car.set_tire_type(TireKind::TMeasy);
    let h = car.initialize().unwrap();
    for (part, vis, missing) in [
        (
            0,
            VisualizationType::Primitives,
            "chassis visualization data",
        ),
        (3, VisualizationType::Mesh, "rim mesh file"),
    ] {
        assert_eq!(
            car.visual_shapes(&h.world, &h.vehicle, only(part, vis)),
            Err(ModelError::Unsupported(missing))
        );
    }
    let shapes = car
        .visual_shapes(&h.world, &h.vehicle, only(1, VisualizationType::Mesh))
        .unwrap();
    assert!(!shapes.bodies.is_empty());
}
