//! `SetContactMethod` and `SetChassisCollisionType` of the wrapper classes M113 and Marder after `Initialize`: the
//! kind of system, the collision model of the chassis with its boxes or convex hulls, family and mask, and the contact
//! material of every part against rust/tests/models-tracked-contact.csv. Generator:
//! src/tests/rust/models-tracked-contact.sh, whose header lists the rows and the eight cases.
//!
//! Tolerance, declared before the comparison: 1e-12 m for the box lengths, positions and hull points and 1e-12 for the
//! quaternion components (copied parameters and a file of decimal numbers); materials, counts and masks exactly.
use chrono_rs::{
    collision::ShapeGeometry,
    driveline::track::{DoublePinTopology, VisualShape},
    geometry::Contact,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::{
        contact_material::{ContactMaterial, ContactMaterialData, ContactMethod},
        Body, Hit, RayFilter, System,
    },
    vehicle_models::{
        tracked::ModelShape,
        tracked_model::{TrackShoeType, TrackedModel, TrackedModelError, MAX_HULLS_TEXT},
        wrapper::ChassisCollision,
    },
};

const TOLERANCE: f64 = 1e-12;

fn rows() -> Vec<Vec<f64>> {
    include_str!("models-tracked-contact.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn hulls(name: &str) -> String {
    let file = match name {
        "M113" => "M113/meshes/Chassis_Hulls.obj",
        _ => "Marder/Hull.obj",
    };
    let path = format!("{}/../data/vehicle/{file}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(path).unwrap()
}

fn model(case: usize) -> TrackedModel {
    use ChassisCollision as C;
    let name = if case < 5 { "M113" } else { "Marder" };
    let mut m = TrackedModel::new(name).unwrap();
    match case {
        2 => {
            assert!(m.set_track_shoe_type(TrackShoeType::DoublePin));
            assert!(m.set_double_pin_track_shoe_type(DoublePinTopology::TwoConnectors));
            assert!(m.set_track_bushings(true));
        }
        3 => assert!(m.set_track_shoe_type(TrackShoeType::DoublePin)),
        4 => assert!(m.set_track_shoe_type(TrackShoeType::BandBushing)),
        _ => {}
    }
    if matches!(case, 1 | 2 | 4 | 5 | 7) {
        m.set_contact_method(ContactMethod::Smc);
    }
    let collision = [
        C::None,
        C::Primitives,
        C::Hulls,
        C::Hulls,
        C::Mesh,
        C::Hulls,
        C::Primitives,
        C::None,
    ][case];
    m.set_chassis_collision_type(collision);
    if collision == C::Hulls {
        assert!(m.set_chassis_hulls(&hulls(name)));
    }
    m
}

fn numbers(m: &ContactMaterial) -> [f64; 8] {
    match m {
        ContactMaterial::Nsc(m) => {
            let f = m.friction;
            let mut out = [-1.; 8];
            out[0] = f64::from(f.static_friction);
            out[1] = f64::from(f.restitution);
            out
        }
        ContactMaterial::Smc(m) => [
            m.friction.static_friction,
            m.friction.restitution,
            m.young_modulus,
            m.poisson_ratio,
            m.kn,
            m.gn,
            m.kt,
            m.gt,
        ]
        .map(f64::from),
    }
}

/// The eight numbers of the materials of a body.
fn body_numbers(w: &System, id: usize) -> [f64; 8] {
    let b = w.body(id).unwrap();
    let mut out = [-1.; 8];
    out[0] = b.material.friction.unwrap();
    out[1] = b.material.restitution.unwrap();
    if w.smc().is_some() {
        let (h, s) = (b.hertz_material, b.smc_material);
        out[2..].copy_from_slice(&[h.young, h.poisson, s.kn, s.gn, s.kt, s.gt]);
    }
    out
}

#[test]
fn contact_setup_matches_the_compiled_wrappers() {
    let rows = rows();
    let mut worst: f64 = 0.;
    let mut near = |at: &str, x: f64, y: f64| {
        assert!((x - y).abs() <= TOLERANCE, "{at}: {x} against {y}");
        worst = worst.max((x - y).abs());
    };
    let mut seen = [0; 5];
    for case in 0..8 {
        let m = model(case);
        let method = m.options().contact_method;
        let v = m.initialize().unwrap();
        let w = &v.world;
        let of = |kind: f64| {
            rows.iter()
                .filter(move |r| r[0] == kind && r[1] == case as f64)
        };
        let head = of(0.).next().unwrap();
        seen[0] += 1;
        assert_eq!(f64::from(w.smc().is_some()), head[2], "case {case}");
        assert_eq!(w.nsc().is_some(), w.smc().is_none(), "case {case}");
        let chassis = v.installed.chassis_collision.as_ref();
        assert_eq!(f64::from(chassis.is_some()), head[3], "case {case}");
        let got = chassis.map_or([0., -1., 0., 0.], |m| {
            [
                m.num_shapes() as f64,
                f64::from(m.family()),
                f64::from(m.family_group()),
                f64::from(m.family_mask()),
            ]
        });
        assert_eq!(got, head[4..8], "case {case}");
        let bb = w.bb_contact_settings().max_iterations;
        let solver = f64::from(w.joint_solver == Solver::ChronoBb);
        let recovery = w.max_penetration_recovery_speed().unwrap();
        assert_eq!(
            [solver, bb as f64, w.gravity.z, recovery],
            head[8..],
            "case {case}"
        );
        for r in of(2.) {
            let at = format!("case {case} shape {}", r[2]);
            let s = &chassis.unwrap().shape_instances()[r[2] as usize];
            let size = match s.shape.geometry() {
                ShapeGeometry::Box(Some(b)) if r[3] == 0. => b.lengths(),
                ShapeGeometry::ConvexHull(p) if r[3] == 1. => Vec3::new(p.len() as f64, 0., 0.),
                other => panic!("{at}: {other:?}"),
            };
            let (p, q) = (s.frame.position, s.frame.rotation);
            let got = [size.x, size.y, size.z, p.x, p.y, p.z, q.w, q.x, q.y, q.z];
            for (x, y) in got.into_iter().zip(&r[4..14]) {
                near(&at, x, *y);
            }
            assert_eq!(numbers(s.shape.material().unwrap()), r[14..], "{at}");
            assert_eq!(body_numbers(w, v.chassis_body()), r[14..], "{at} body");
            seen[2] += 1;
        }
        for r in of(3.) {
            let at = format!("case {case} hull {} point {}", r[2], r[3]);
            let s = &chassis.unwrap().shape_instances()[r[2] as usize];
            let ShapeGeometry::ConvexHull(points) = s.shape.geometry() else {
                panic!("{at}");
            };
            let p = points[r[3] as usize];
            for (x, y) in [p.x, p.y, p.z].into_iter().zip(&r[4..]) {
                near(&at, x, *y);
            }
            seen[3] += 1;
        }
        for r in of(1.) {
            let at = format!("case {case} part {:?}", &r[2..6]);
            let (side, kind, index, shape) = (r[2] as usize, r[3], r[4] as usize, r[5] as usize);
            let all = m.contact_materials(side).unwrap();
            let track = &v.installed.tracks[side];
            // The material of the description and the body that holds it. A shoe body holds
            // the one of its first shape, or of its second for a band shoe.
            let (data, body) = match kind as u32 {
                1 => (all.sprocket, Some(track.sprocket)),
                3 => (all.idler_wheel, Some(track.idler_wheel)),
                5 => (all.road_wheels[index], Some(track.road_wheels[index])),
                6 => (all.rollers[index], Some(track.rollers[index])),
                7 => {
                    let first = usize::from(case == 4);
                    (all.shoe[shape], (shape == first).then_some(track.shoes[0]))
                }
                _ => {
                    let own = matches!(case, 2 | 3);
                    (all.shoe_sprocket, own.then(|| track.connectors[0][0]))
                }
            };
            let data: ContactMaterialData = data;
            assert_eq!(
                numbers(&data.create_material(method).unwrap()),
                r[6..],
                "{at}"
            );
            if let Some(id) = body {
                assert_eq!(body_numbers(w, id), r[6..], "{at} body");
            }
            seen[1] += 1;
        }
        // SetChassisVisualizationType(COLLISION) of the compiled class.
        let mut quirks = m.clone();
        quirks.set_compiled_quirks(true);
        let drawn = collision_visuals(&quirks);
        let boxes: Vec<_> = of(4.).filter(|r| r[2] >= 0.).collect();
        assert_eq!(drawn.len(), boxes.len(), "case {case}");
        for (shape, r) in drawn.iter().zip(&boxes) {
            let ModelShape::Primitive {
                shape: VisualShape::Box { frame, size },
                ..
            } = shape
            else {
                panic!("{shape:?}");
            };
            let (p, q) = (frame.position, frame.rotation);
            let got = [size.x, size.y, size.z, p.x, p.y, p.z, q.w, q.x, q.y, q.z];
            for (x, y) in got.into_iter().zip(&r[3..]) {
                near(&format!("case {case} visual"), x, *y);
            }
        }
        seen[4] += of(4.).count();
        // Every shape of a shoe is in the file.
        let shapes = of(1.).filter(|r| r[2] == 0. && r[3] == 7.).count();
        assert_eq!(m.contact_materials(0).unwrap().shoe.len(), shapes);
    }
    assert_eq!(seen.iter().sum::<usize>(), rows.len());
    println!("rows {seen:?}, largest error {worst:e}");
}

// The chassis model of each case is accepted as the shapes of a body, whose bounds are those of the model.
#[test]
fn a_body_takes_the_chassis_model() {
    let mut taken = 0;
    for case in 0..8 {
        for method in [ContactMethod::Nsc, ContactMethod::Smc] {
            let Some(shapes) = model(case).chassis_collision_model(method).unwrap() else {
                continue;
            };
            let pose = Frame::new(Vec3::new(3., -2., 1.), Quat::from_axis_angle(Vec3::Z, 0.4));
            let mut chassis = Body::new(1000., pose.position).unwrap();
            chassis.orientation = pose.rotation;
            assert!(chassis.set_collision_model(&shapes), "case {case}");
            let held = chassis.collision_model().unwrap();
            assert_eq!(held.num_shapes(), shapes.num_shapes(), "case {case}");
            assert_eq!(held.family_mask(), shapes.family_mask());
            let (own, model) = (held.bounding_box(true), shapes.bounding_box(true));
            assert!((own.min - model.min).norm() < 1e-6 && (own.max - model.max).norm() < 1e-6);
            // A ray down through the middle meets the hull.
            let mut world = System::new(Vec3::ZERO);
            world.add_body(chassis);
            let middle = pose.transform_point((model.min + model.max) * 0.5);
            let up = Vec3::new(0., 0., 5.);
            let hit = world.ray_hit(middle + up, middle - up, RayFilter::default());
            assert!(matches!(hit, Ok(Some(_))), "case {case}");
            taken += 1;
        }
    }
    // Two cases have no shape and the mesh type of case 4 has none in C++ either.
    assert_eq!(taken, 10);
}

/// The shapes of the chassis for the type COLLISION.
fn collision_visuals(m: &TrackedModel) -> Vec<ModelShape> {
    let mut v = m.initialize().unwrap();
    let i = &mut v.installed;
    i.set_chassis_visualization_type(VisualizationType::Collision);
    let shapes = i.visual_shapes().unwrap();
    shapes.into_iter().map(|(_, shape)| shape).collect()
}

/// ChBodyGeometry.h:164-168: COLLISION shows the collision shapes, the hulls included, or else the mesh file.
#[test]
fn collision_visuals_show_the_documented_shapes() {
    let hull = collision_visuals(&model(5));
    let [ModelShape::Primitive {
        shape: VisualShape::Mesh { vertices, faces },
        ..
    }] = &hull[..]
    else {
        panic!("{hull:?}");
    };
    // The loader stores the vertices as `float`. A closed triangle surface through points of the hull.
    assert_eq!(faces.len(), 2 * vertices.len() - 4);
    let text = hulls("Marder");
    let points: Vec<Vec<f64>> = text
        .lines()
        .filter_map(|l| l.strip_prefix("v "))
        .map(|l| {
            l.split_whitespace()
                .map(|x| f64::from(x.parse::<f32>().unwrap()))
                .collect()
        })
        .collect();
    let known = |v: &Vec3| {
        points
            .iter()
            .any(|p| (v.x - p[0]).abs() + (v.y - p[1]).abs() + (v.z - p[2]).abs() < 1e-12)
    };
    assert!(vertices.iter().all(known));
    assert_eq!(collision_visuals(&model(3)).len(), 12);
    let file = "M113/meshes/Chassis.obj".to_owned();
    let name = "Chassis".to_owned();
    assert_eq!(
        collision_visuals(&model(0)),
        [ModelShape::MeshFile { file, name }]
    );
}

/// The force of a smooth contact between a shoe and the sprocket comes from the material that the shoe shows the
/// sprocket, which is a hundred times stiffer than the one of its pads.
#[test]
fn a_smooth_contact_takes_the_sprocket_material_of_the_shoe() {
    let force = |own: bool| {
        let m = model(1);
        let mut v = m.initialize().unwrap();
        let track = &v.installed.tracks[0];
        let (shoe, gear) = (track.shoes[0], track.sprocket);
        let p = v.world.body(shoe).unwrap().position;
        let hit = Hit {
            a: shoe,
            b: gear,
            contact: Contact {
                point_a: p,
                point_b: p + 1e-4 * Vec3::Z,
                normal: -1. * Vec3::Z,
                depth: -1e-4,
                effective_radius: 0.05,
            },
        };
        let all = m.contact_materials(0).unwrap();
        let data = |d: ContactMaterialData| d.create_material(ContactMethod::Smc).unwrap();
        let pair = own.then(|| [data(all.shoe_sprocket), data(all.sprocket)]);
        assert!(v.world.add_contact(hit, pair));
        v.world.step(1e-6).unwrap();
        let reports = v.world.contact_reports();
        assert_eq!(reports.len(), 1);
        reports[0].force.norm()
    };
    // Bound 1e-7, measured 1.0e-8 (the materials are `float`). Hertz with both bodies at rest: the force goes with 1 / (1/E_a + 1/E_b) for equal Poisson ratios.
    let modulus = |a: f64, b: f64| 1. / (1. / a + 1. / b);
    let expected = modulus(1e9, 1e9) / modulus(1e7, 1e9);
    let ratio = force(true) / force(false);
    let error = (ratio / expected - 1.).abs();
    println!("force ratio error {error:e}");
    assert!(error <= 1e-7, "{ratio} {expected}");
}

#[test]
fn refused_chassis_shapes_leave_the_model_unchanged() {
    let mut m = TrackedModel::new("Marder").unwrap();
    m.set_chassis_collision_type(ChassisCollision::Hulls);
    // Hulls without their file.
    let before = m.clone();
    assert_eq!(m.initialize().unwrap_err(), TrackedModelError::Invalid);
    let text = hulls("Marder");
    let limit = format!("{text}{}", "#".repeat(MAX_HULLS_TEXT - text.len()));
    for bad in ["", "v 0 0 0\n", "f 1 2 3\n", &format!("{limit}#")] {
        assert!(!m.set_chassis_hulls(bad));
        assert_eq!(m, before);
    }
    assert!(m.set_chassis_hulls(&limit));
    assert!(m.set_chassis_hulls(&text));
    assert!(m
        .chassis_collision_model(ContactMethod::Nsc)
        .unwrap()
        .is_some());
    assert!(m.contact_materials(2).is_none());
}
