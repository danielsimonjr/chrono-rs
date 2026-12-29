//! Replay body-shape-list.csv: bodies with several contact shapes, each with its own frame, on boxes, meshes and each
//! other, from the compiled ChCollisionModelBullet and ChCollisionSystemBullet. Generator:
//! src/tests/rust/body-shape-list.sh, which describes the rows.
//!
//! Every step starts at the compiled state of the step before, and the contact lists persist, as in C++. The contacts
//! must have the bodies, the order and the number of ReportAllContacts.
//!
//! Tolerances: at most ten times the measured error, which is 2.5e-16 m for the points, normals and distances (3.5e-16 for
//! the rays), 8.0e-12 for the reactions relative to the larger of 1 N s and their size, and 1.4e-14 for the state in SI
//! units. The declared bound before the first comparison was 1e-9.
use chrono_rs::{
    collision::{
        shape::{BarrelShape, SegmentShape},
        CollisionModel, CollisionShape, CollisionShapeType, ModelDefaults, ShapeGeometry,
    },
    joints::Solver,
    lidar::Lidar,
    line_path::{LinePath, Piece},
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMaterialNsc, ContactMethod},
        Body, CloudRecord, Error, Nsc, ParticleCloud, RayFilter, Smc, System, VIS_SHAPES,
    },
    radar::Radar,
    rays::{Material, Scene},
    solver::ChronoPsor,
    surface::{HullPoints, Triangle, TriangleMesh, TriangleSoup},
};
use std::f64::consts::{PI, TAU};

const ROWS: &str = include_str!("body-shape-list.csv");
const POINT: f64 = 2.4e-15;
const FORCE: f64 = 7e-11;
const STATE: f64 = 1e-13;
/// The scene whose mesh has a frame, which the compiled class ignores.
const PLACED: usize = 14;

struct Row {
    scene: usize,
    step: i64,
    kind: usize,
    id: usize,
    v: [f64; 13],
}

fn rows() -> Vec<Row> {
    ROWS.lines()
        .map(|line| {
            let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
            assert_eq!(v.len(), 17);
            Row {
                scene: v[0] as usize,
                step: v[1] as i64,
                kind: v[2] as usize,
                id: v[3] as usize,
                v: v[4..].try_into().unwrap(),
            }
        })
        .collect()
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn cloud(k: usize) -> Vec<Vec3> {
    let list: &[[f64; 3]] = match k {
        0 => &[
            [-0.5, -0.3, -0.1],
            [0.5, -0.3, -0.1],
            [0.5, 0.3, -0.1],
            [-0.5, 0.3, -0.1],
            [-0.4, -0.25, 0.15],
            [-0.4, 0.25, 0.15],
        ],
        1 => &[
            [-0.3, -0.35, -0.12],
            [0.3, -0.35, -0.12],
            [0.3, 0.35, -0.12],
            [-0.3, 0.35, -0.12],
            [-0.3, -0.35, 0.12],
            [0.3, -0.35, 0.12],
            [0.3, 0.35, 0.12],
            [-0.3, 0.35, 0.12],
            [0., -0.35, 0.22],
            [0., 0.35, 0.22],
            [0., 0., 0.],
        ],
        _ => &[
            [0.3, 0.02, -0.15],
            [-0.2, 0.25, -0.13],
            [-0.15, -0.28, -0.16],
            [0.03, 0.01, 0.3],
        ],
    };
    list.iter().map(|p| vector(p)).collect()
}

fn surface(k: usize) -> TriangleMesh {
    let (vertices, faces) = match k {
        0 => (
            (0..25)
                .map(|n| {
                    let (i, j) = (n % 5, n / 5);
                    let z = 0.03125 * f64::from((3 * i + 5 * j) % 4);
                    Vec3::new(f64::from(i) - 2., f64::from(j) - 2., z)
                })
                .collect(),
            (0..16)
                .flat_map(|n| {
                    let a = 5 * (n / 4) + n % 4;
                    [[a, a + 1, a + 6], [a, a + 6, a + 5]]
                })
                .collect(),
        ),
        1 => {
            let side = |i: usize, bit: usize, x: f64| if i & bit != 0 { x } else { -x };
            (
                (0..8)
                    .map(|i| Vec3::new(side(i, 1, 0.2), side(i, 2, 0.15), side(i, 4, 0.1)))
                    .collect(),
                vec![
                    [0, 2, 1],
                    [1, 2, 3],
                    [4, 5, 6],
                    [5, 7, 6],
                    [0, 1, 4],
                    [1, 5, 4],
                    [2, 6, 3],
                    [3, 6, 7],
                    [0, 4, 2],
                    [2, 4, 6],
                    [1, 3, 5],
                    [3, 7, 5],
                ],
            )
        }
        _ => (cloud(2), vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]]),
    };
    TriangleMesh::new(vertices, faces).unwrap()
}

const ENDS: [[Vec3; 2]; 2] = [
    [Vec3::new(-0.3, 0., 0.), Vec3::new(0.3, 0.05, 0.)],
    [Vec3::new(0., -0.4, 0.02), Vec3::new(0.05, 0.4, -0.02)],
];

fn arc(x: f64, y: f64, radius: f64, angle1: f64, angle2: f64, counterclockwise: bool) -> Piece {
    Piece::Arc {
        origin: Frame::new(Vec3::new(x, y, 0.), Quat::IDENTITY),
        radius,
        angle1,
        angle2,
        counterclockwise,
    }
}

fn line(a: f64, b: f64, c: f64, d: f64) -> Piece {
    Piece::Segment {
        start: Vec3::new(a, b, 0.),
        end: Vec3::new(c, d, 0.),
    }
}

/// A half disc, a line with a round hole, a rectangle, a disc, a cup and a line with a round hill.
fn path(k: usize) -> Vec<Piece> {
    match k {
        0 => vec![arc(0., 0., 0.3, 0., PI, false), line(-0.3, 0., 0.3, 0.)],
        1 => vec![
            line(-2., 0.1, -0.5, 0.),
            arc(0., 0., 0.5, -PI, 0., true),
            line(0.5, 0., 2., 0.04),
        ],
        2 => vec![
            line(-0.3, -0.15, -0.3, 0.15),
            line(-0.3, 0.15, 0.3, 0.15),
            line(0.3, 0.15, 0.3, -0.15),
            line(0.3, -0.15, -0.3, -0.15),
        ],
        3 => vec![arc(0., 0., 0.2, TAU, 0., false)],
        4 => vec![arc(0., 0., 0.35, -2.8, -0.3, true)],
        _ => vec![
            line(-2., 0., -0.6, 0.),
            arc(0., -0.8, 1., 0.8f64.atan2(-0.6), 0.8f64.atan2(0.6), false),
            line(0.6, 0., 2., 0.),
        ],
    }
}

fn path_shape(pieces: Vec<Piece>, sweep_radius: f64) -> CollisionShape {
    let path = LinePath::new(pieces.into_iter().map(|p| (p, 1.)).collect(), false);
    CollisionShape::new(ShapeGeometry::Path2D { path, sweep_radius }, None).unwrap()
}

fn mesh_shape(mesh: TriangleMesh, radius: f64) -> CollisionShape {
    let geometry = ShapeGeometry::TriangleMesh {
        mesh: Some(mesh),
        is_static: false,
        is_convex: false,
        radius,
    };
    CollisionShape::new(geometry, None).unwrap()
}

fn shape(v: &[f64; 13]) -> CollisionShape {
    match v[0] as usize {
        0 => CollisionShape::sphere(None, v[1]),
        1 => CollisionShape::cuboid(None, vector(&v[1..4])),
        2 => CollisionShape::cylinder(None, v[1], v[2]),
        3 => CollisionShape::capsule(None, v[1], v[2]),
        4 => CollisionShape::new(ShapeGeometry::ConvexHull(cloud(v[1] as usize)), None),
        6 => CollisionShape::new(
            ShapeGeometry::Point {
                point: Vec3::ZERO,
                radius: v[1],
            },
            None,
        ),
        7 => CollisionShape::cone(None, v[1], v[2]),
        8 => CollisionShape::rounded_box(None, vector(&v[1..4]), v[11]),
        9 => CollisionShape::rounded_cylinder(None, v[1], v[2], v[3]),
        12 => {
            let mesh = surface(v[1] as usize);
            let corners = |f: &[usize; 3]| Triangle(f.map(|i| mesh.vertices()[i]));
            let soup = TriangleSoup::new(mesh.faces().iter().map(corners).collect()).unwrap();
            CollisionShape::new(
                ShapeGeometry::TriangleSoup {
                    soup,
                    is_static: false,
                    is_convex: true,
                    radius: v[2],
                },
                None,
            )
        }
        13 => CollisionShape::new(
            ShapeGeometry::Segment(SegmentShape {
                points: ENDS[v[1] as usize],
                owns: [true; 2],
                radius: v[2],
            }),
            None,
        ),
        14 => Some(path_shape(path(v[1] as usize), v[2])),
        10 => CollisionShape::ellipsoid(None, vector(&v[1..4])),
        11 => CollisionShape::new(
            ShapeGeometry::Barrel(BarrelShape {
                y_low: v[1],
                y_high: v[2],
                axis_vert: v[3],
                axis_hor: v[11],
                r_offset: v[12],
            }),
            None,
        ),
        _ => Some(mesh_shape(surface(v[1] as usize), v[2])),
    }
    .unwrap()
}

fn hull(k: usize) -> CollisionShape {
    CollisionShape::new(ShapeGeometry::ConvexHull(cloud(k)), None).unwrap()
}

fn frame(v: &[f64]) -> Frame {
    Frame {
        position: vector(v),
        rotation: Quat::new(v[3], v[4], v[5], v[6]),
    }
}

fn place(world: &mut System, id: usize, v: &[f64; 13]) {
    let body = world.body_mut(id).unwrap();
    body.position = vector(v);
    body.orientation = Quat::new(v[3], v[4], v[5], v[6]);
    body.velocity = vector(&v[7..]);
    body.angular_velocity = vector(&v[10..]);
}

/// The system of a scene from its definition rows, and the step size.
fn scene(rows: &[&Row]) -> (System, f64) {
    let mut world = System::new(Vec3::Z * -9.81);
    world.joint_solver = Solver::ChronoPsor;
    let mut step = 0.;
    for row in rows.iter().filter(|r| r.step == -1) {
        let v = &row.v;
        match row.kind {
            0 => {
                step = v[0];
                world.gravity = vector(&v[2..]);
                if row.id == 1 {
                    assert!(world.set_smc(Some(Smc {
                        use_material_properties: false,
                        ..Smc::default()
                    })));
                } else {
                    assert!(world.set_nsc(Some(Nsc {
                        friction: v[1],
                        ..Nsc::default()
                    })));
                    assert!(world.set_chrono_psor_settings(ChronoPsor {
                        max_iterations: 60,
                        tolerance: 0.,
                        ..ChronoPsor::default()
                    }));
                }
            }
            1 => {
                let mut body = Body::new(v[1], Vec3::ZERO).unwrap();
                body.fixed = v[0] != 0.;
                body.inertia = vector(&v[2..]);
                body.material.friction = Some(0.5);
                let method = if world.smc().is_some() {
                    ContactMethod::Smc
                } else {
                    ContactMethod::Nsc
                };
                let mut model = ModelDefaults::for_system(method).model();
                assert!(model.set_family(v[5] as i32) && model.set_family_mask(v[6] as i16));
                for shape_row in rows.iter().filter(|r| r.kind == 2 && r.id == row.id) {
                    let mut place = frame(&shape_row.v[4..]);
                    if row.scene == PLACED && shape_row.v[0] == 5. {
                        place = Frame::IDENTITY;
                    }
                    assert!(model.add_shape(shape(&shape_row.v), place));
                }
                assert!(
                    body.set_collision_model(&model),
                    "scene {} body {}",
                    row.scene,
                    row.id
                );
                // A 2D path drops the envelope.
                assert_eq!(body.collision_envelope as f32, v[8] as f32);
                assert_eq!(world.add_body(body), row.id);
            }
            _ => {}
        }
    }
    (world, step)
}

#[test]
fn contacts_and_motion_match_chrono() {
    let rows = rows();
    let (mut contacts, mut states, mut worst) = (0, 0, [0f64; 3]);
    let last = rows.last().unwrap().scene;
    assert_eq!(last, 38);
    for id in 0..=last {
        let rows: Vec<&Row> = rows.iter().filter(|r| r.scene == id).collect();
        let (mut world, dt) = scene(&rows);
        let steps = rows.last().unwrap().step;
        for step in 1..=steps {
            for row in rows.iter().filter(|r| r.kind == 3 && r.step == step - 1) {
                place(&mut world, row.id, &row.v);
            }
            world
                .step(dt)
                .unwrap_or_else(|e| panic!("scene {id} step {step}: {e:?}"));
            let expected: Vec<_> = rows
                .iter()
                .filter(|r| r.kind == 4 && r.step == step)
                .collect();
            let mut found = Vec::new();
            world.report_all_contacts(0, |c| {
                let k = c.hit.contact;
                found.push((
                    16 * c.hit.a + c.hit.b,
                    [k.point_a, k.point_b, k.normal, Vec3::X * k.depth, c.force],
                ));
                true
            });
            let pairs: Vec<_> = expected.iter().map(|r| r.id).collect();
            assert_eq!(
                found.iter().map(|f| f.0).collect::<Vec<_>>(),
                pairs,
                "scene {id} step {step}"
            );
            for (row, (_, f)) in expected.iter().zip(&found) {
                let want = [
                    vector(&row.v),
                    vector(&row.v[3..]),
                    vector(&row.v[6..]),
                    Vec3::X * row.v[9],
                    vector(&row.v[10..]),
                ];
                for k in 0..5 {
                    let scale = if k == 4 { want[k].norm().max(1.) } else { 1. };
                    let error = (f[k] - want[k]).norm() / scale;
                    let slot = usize::from(k == 4);
                    worst[slot] = worst[slot].max(error);
                    assert!(
                        error < if k == 4 { FORCE } else { POINT },
                        "scene {id} step {step} pair {} value {k}: {:?} for {:?}",
                        row.id,
                        f[k],
                        want[k]
                    );
                }
                contacts += 1;
            }
            for row in rows.iter().filter(|r| r.kind == 3 && r.step == step) {
                let b = world.body(row.id).unwrap();
                let q = b.orientation;
                let found = [
                    b.position.x,
                    b.position.y,
                    b.position.z,
                    q.w,
                    q.x,
                    q.y,
                    q.z,
                    b.velocity.x,
                    b.velocity.y,
                    b.velocity.z,
                    b.angular_velocity.x,
                    b.angular_velocity.y,
                    b.angular_velocity.z,
                ];
                for (k, (f, w)) in found.iter().zip(row.v).enumerate() {
                    worst[2] = worst[2].max((f - w).abs());
                    assert!(
                        (f - w).abs() < STATE,
                        "scene {id} step {step} body {} value {k}: {f} for {w}",
                        row.id
                    );
                }
                states += 1;
            }
        }
    }
    println!("shape lists: {contacts} contacts, {states} states, largest errors {worst:?}");
    assert_eq!((contacts, states), (12262, 5150));
    assert!(worst[0] < POINT && worst[1] < FORCE && worst[2] < STATE);
}

/// The rays run against the state after the last step.
#[test]
fn rays_match_chrono() {
    let rows = rows();
    let (mut hits, mut misses, mut worst) = (0, 0, 0f64);
    for id in 0..=rows.last().unwrap().scene {
        let rows: Vec<&Row> = rows.iter().filter(|r| r.scene == id).collect();
        let (mut world, _) = scene(&rows);
        for row in rows.iter().filter(|r| r.kind == 3) {
            place(&mut world, row.id, &row.v);
        }
        for row in rows.iter().filter(|r| r.kind == 5) {
            let v = &row.v;
            let found = world
                .ray_hit(vector(v), vector(&v[3..]), RayFilter::default())
                .unwrap();
            let Some(hit) = found else {
                assert_eq!(v[6], -1., "scene {id} ray {}", row.id);
                misses += 1;
                continue;
            };
            assert_eq!(hit.body as f64, v[6], "scene {id} ray {}", row.id);
            let error = (hit.point - vector(&v[7..]))
                .norm()
                .max((hit.normal - vector(&v[10..])).norm());
            worst = worst.max(error);
            hits += 1;
        }
    }
    println!("shape list rays: {hits} hits, {misses} misses, largest error {worst:e}");
    assert_eq!((hits, misses), (1063, 25));
    assert!(worst < POINT);
}

fn model(shapes: &[(CollisionShape, Frame)]) -> CollisionModel {
    let mut model = ModelDefaults::for_system(ContactMethod::Nsc).model();
    for (shape, frame) in shapes {
        assert!(model.add_shape(shape.clone(), *frame));
    }
    model
}

fn cube(side: f64) -> CollisionShape {
    CollisionShape::cuboid(None, Vec3::new(side, side, side)).unwrap()
}

fn raised(z: f64) -> Frame {
    Frame::new(Vec3::Z * z, Quat::IDENTITY)
}

/// One shape at REF gives the body of the constructors, so its steps keep their bits.
#[test]
fn one_shape_at_the_reference_frame_is_the_plain_body() {
    let mut plain = Body::cuboid(1., Vec3::ZERO, Vec3::new(1., 2., 3.)).unwrap();
    plain.inertia = Vec3::new(1., 1., 1.);
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    let shape = CollisionShape::cuboid(None, Vec3::new(1., 2., 3.)).unwrap();
    assert!(body.set_collision_model(&model(&[(shape, Frame::IDENTITY)])));
    assert_eq!(body.cuboid, plain.cuboid);
    assert_eq!(body.mesh_box_margin, plain.mesh_box_margin);
    assert_eq!(body.collision_envelope, plain.collision_envelope);
    assert_eq!(body.collision_shape_count(), 1);
    // A list replaces the shape and one shape replaces the list.
    let two = model(&[(cube(1.), Frame::IDENTITY), (cube(0.5), raised(1.))]);
    assert!(body.set_collision_model(&two));
    assert!(body.cuboid.is_none());
    assert_eq!(body.collision_shape_count(), 2);
    let sphere = CollisionShape::sphere(None, 0.5).unwrap();
    assert!(body.set_collision_model(&model(&[(sphere, Frame::IDENTITY)])));
    assert_eq!((body.radius, body.collision_shape_count()), (0.5, 1));
}

#[test]
fn a_refused_model_leaves_the_body_unchanged() {
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    let mut kept = model(&[(cube(1.), raised(0.5)), (hull(0), raised(1.))]);
    assert!(kept.set_family(2) && kept.disallow_collisions_with(4));
    assert!(body.set_collision_model(&kept));
    let triangle = Triangle([Vec3::ZERO, Vec3::X, Vec3::Y]);
    let other = |g| CollisionShape::new(g, None).unwrap();
    let soup = |is_static, is_convex| {
        other(ShapeGeometry::TriangleSoup {
            soup: TriangleSoup::new(vec![triangle]).unwrap(),
            is_static,
            is_convex,
            radius: 0.,
        })
    };
    let gap = vec![line(0., 0., 1., 0.), line(1.1, 0., 2., 0.)];
    let steep = Piece::Segment {
        start: Vec3::ZERO,
        end: Vec3::new(1., 0., 1.),
    };
    let nsc = ContactMaterial::Nsc(ContactMaterialNsc::default());
    let coated = CollisionShape::cuboid(Some(nsc), Vec3::new(1., 1., 1.)).unwrap();
    let empty = CollisionShape::empty(CollisionShapeType::Box);
    let flat = ShapeGeometry::ConvexHull(vec![Vec3::ZERO; 4]);
    let mut wide = model(&[(cube(1.), raised(1.))]);
    assert!(wide.set_safe_margin(0.6));
    let mut turned = raised(1.);
    turned.rotation = Quat::new(2., 0., 0., 0.);
    for refused in [
        model(&[]),
        model(&[
            (cube(1.), raised(1.)),
            (other(ShapeGeometry::Triangle(triangle)), Frame::IDENTITY),
        ]),
        // C++ takes the static mesh with a tree and decomposes the other one.
        model(&[(soup(true, true), raised(1.))]),
        model(&[(soup(false, false), raised(1.))]),
        // C++ throws for these paths, and a path takes the envelope away from other shapes.
        model(&[(path_shape(gap, 0.), Frame::IDENTITY)]),
        model(&[(path_shape(vec![steep], 0.), Frame::IDENTITY)]),
        model(&[
            (cube(1.), raised(1.)),
            (path_shape(path(2), 0.), Frame::IDENTITY),
        ]),
        model(&[(
            CollisionShape::empty(CollisionShapeType::Path2D),
            raised(1.),
        )]),
        model(&[(cube(1.), raised(1.)), (coated, Frame::IDENTITY)]),
        model(&[(empty, raised(1.))]),
        model(&[(CollisionShape::new(flat, None).unwrap(), raised(1.))]),
        model(&[(cube(1.), turned)]),
        wide,
    ] {
        assert!(!body.set_collision_model(&refused));
        assert_eq!(body.collision_shape_count(), 2);
        assert_eq!((body.family, body.mask), (2, 0x7fef));
    }
    let held = body.collision_model().unwrap();
    assert_eq!((held.num_shapes(), held.family()), (2, 2));
}

/// A list has no record in the binary checkpoint and no wireframe.
#[test]
fn a_shape_list_has_no_checkpoint_and_no_wireframe() {
    let mut world = System::new(Vec3::Z * -9.81);
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    assert!(body.set_collision_model(&model(&[(cube(1.), Frame::IDENTITY)])));
    let id = world.add_body(body);
    assert!(world.checkpoint().is_some());
    let list = model(&[(cube(1.), raised(0.5))]);
    assert!(world.body_mut(id).unwrap().set_collision_model(&list));
    assert!(world.checkpoint().is_none());
    assert_eq!(
        world.collision_lines(VIS_SHAPES, 1.),
        Err(Error::InvalidBody)
    );
}

/// The lidar, the radar and the ray scene know one shape for each body. They refuse a list instead of looking through it.
#[test]
fn the_sensors_refuse_a_shape_list() {
    let lidar = Lidar::new(3, 1, 0.1, 0., 0., 0.1, 50.).unwrap();
    let radar = Radar::new(3, 1, 0.1, 0.1, 0.1, 50.).unwrap();
    let mut world = System::new(Vec3::ZERO);
    let mut body = Body::new(1., Vec3::X * 5.).unwrap();
    assert!(body.set_collision_model(&model(&[(cube(1.), Frame::IDENTITY)])));
    let id = world.add_body(body);
    let see = |world: &System, ignore| {
        (
            lidar.scan(world, Frame::IDENTITY, ignore).is_some(),
            radar
                .scan(world, Frame::IDENTITY, Vec3::ZERO, ignore, &[])
                .is_some(),
        )
    };
    let rays = |world: &System| Scene::from_system(world, vec![Material::default()]).is_some();
    assert_eq!((see(&world, None), rays(&world)), ((true, true), true));
    let list = model(&[(cube(1.), raised(0.5)), (cube(1.), raised(-0.5))]);
    assert!(world.body_mut(id).unwrap().set_collision_model(&list));
    assert_eq!((see(&world, None), rays(&world)), ((false, false), false));
    // The body that carries the sensor is not looked at.
    assert_eq!(see(&world, Some(id)), (true, true));
}

/// Every particle of a cloud takes the list of the template. The text archive of the cloud has no record of it.
#[test]
fn the_particles_of_a_cloud_have_the_shapes_of_the_template() {
    let mut template = Body::new(1., Vec3::ZERO).unwrap();
    let list = model(&[(cube(1.), raised(0.5)), (cube(1.), raised(-0.5))]);
    assert!(template.set_collision_model(&list));
    let mut world = System::new(Vec3::ZERO);
    let mut cloud = ParticleCloud::new(&template).unwrap();
    let pose = Frame::new(Vec3::X * 3., Quat::IDENTITY);
    cloud.add_particle(&mut world, pose).unwrap();
    cloud.enable_collision(&mut world, true).unwrap();
    assert_eq!(world.bodies()[0].collision_shape_count(), 2);
    let hit = world.ray_hit(Vec3::new(3., 0., 5.), Vec3::X * 3., RayFilter::default());
    assert!((hit.unwrap().unwrap().point.z - 1.).abs() < 1e-6);
    let record = CloudRecord::default();
    assert!(cloud.to_archive(&world, &record, false).is_none());
    // A plain template takes the list away again.
    let ball = CollisionShape::sphere(None, 0.5).unwrap();
    assert!(template.set_collision_model(&model(&[(ball, Frame::IDENTITY)])));
    cloud.set_template(&mut world, &template).unwrap();
    assert_eq!(world.bodies()[0].collision_shape_count(), 1);
    let text = cloud.to_archive(&world, &record, false).unwrap();
    assert!(template.set_collision_model(&list));
    cloud.set_template(&mut world, &template).unwrap();
    assert!(cloud.restore_archive(&mut world, &text).is_none());
}

/// The bounds of a list in the frame of the body and in the world. The latter have the envelope of the children, and the
/// envelope and the safe margin of 0.01 m again for the compound (cbtCompoundShape.cpp:172).
#[test]
fn the_bounds_follow_the_frame_that_is_asked_for() {
    let mut body = Body::new(1., Vec3::new(3., 0., 0.)).unwrap();
    body.orientation = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
    let list = model(&[(cube(1.), raised(2.)), (cube(1.), raised(-0.5))]);
    assert!(body.set_collision_model(&list));
    let envelope = body.collision_envelope;
    let mut world = System::new(Vec3::ZERO);
    let id = world.add_body(body);
    let near = |local, min: Vec3, max: Vec3, reach: f64| {
        let bounds = world.model_bounds(id, local).unwrap().unwrap();
        let r = Vec3::new(reach, reach, reach);
        let error = (bounds.min - (min - r))
            .norm()
            .max((bounds.max - (max + r)).norm());
        assert!(error < 1e-6, "{bounds:?}");
    };
    near(
        true,
        Vec3::new(-0.5, -0.5, -1.),
        Vec3::new(0.5, 0.5, 2.5),
        0.,
    );
    // The axis Z of the body is the axis -Y of the world.
    near(
        false,
        Vec3::new(2.5, -2.5, -0.5),
        Vec3::new(3.5, 1., 0.5),
        2. * envelope + 0.01,
    );
}

/// AddShape documents the frame as the pose of the shape. ChCollisionModelBullet drops it for a triangle mesh, which
/// the last scene of the rows shows; the body has the mesh where the frame puts it.
#[test]
fn the_frame_places_a_triangle_mesh() {
    let mut world = System::new(Vec3::ZERO);
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    let shapes = [(mesh_shape(surface(1), 0.01), raised(3.))];
    assert!(body.set_collision_model(&model(&shapes)));
    let id = world.add_body(body);
    let bounds = world.model_bounds(id, false).unwrap().unwrap();
    assert!(bounds.min.z > 2.8 && bounds.max.z < 3.2, "{bounds:?}");
    let hit = world.ray_hit(Vec3::Z * 5., Vec3::ZERO, RayFilter::default());
    assert!((hit.unwrap().unwrap().point.z - 3.11).abs() < 1e-6);
}

/// ChTriangleMeshConnected::MakeOffset solves the singular normal equations of a corner with more than three planes by a
/// QR decomposition that keeps its rounding noise as a pivot. For this symmetric ridge the compiled class moves the
/// corners (x, y) = (-0.3, -0.35) and (0.3, -0.35) to |x| = 0.289375 and 0.2890625. The port keeps the symmetry.
#[test]
fn an_offset_hull_keeps_its_symmetry() {
    let mut points = cloud(1);
    points[8].y = -0.3;
    points[9].y = 0.3;
    let hull = HullPoints::new(points).unwrap().bullet_mesh().unwrap();
    let moved = hull.offset(-0.01).unwrap();
    let corners: Vec<_> = moved
        .vertices()
        .iter()
        .filter(|v| v.x.abs() > 0.1 && v.z > 0.)
        .collect();
    assert_eq!(corners.len(), 4);
    for v in corners {
        assert!((v.x.abs() - 0.28984196).abs() < 1e-7, "{v:?}");
        assert!((v.y.abs() - 0.34094830).abs() < 1e-7, "{v:?}");
    }
}

/// The depths of the contacts of two bodies that turn together, the second one at `offset`.
fn touching(shapes: [CollisionShape; 2], offset: Vec3, turn: Quat) -> Vec<f64> {
    let mut world = System::new(Vec3::ZERO);
    for (shape, position) in shapes.into_iter().zip([Vec3::ZERO, offset]) {
        let mut body = Body::new(1., turn.rotate(position)).unwrap();
        body.orientation = turn;
        assert!(body.set_collision_model(&model(&[(shape, Frame::IDENTITY)])));
        world.add_body(body);
    }
    let contacts = world.contacts().unwrap();
    contacts.iter().map(|c| c.contact.depth).collect()
}

/// The box of cbt2DsegmentShape takes the height of the first end and widens along the axes X and Y of the world, so that
/// the compiled path loses this contact in the XZ plane (cbt2DShape.cpp:171-181). The port has it in every plane.
#[test]
fn a_path_collides_in_every_plane() {
    let slope = path_shape(vec![line(-1., -0.4, 1., 0.4)], 0.001);
    let normal = Vec3::new(-0.4, 1., 0.) * 1.16f64.sqrt().recip();
    let offset = Vec3::new(0.6, 0.24, 0.) + normal * 0.19;
    let half = 0.5f64.sqrt();
    for turn in [
        Quat::IDENTITY,
        Quat::new(half, half, 0., 0.),
        Quat::new(half, 0., half, 0.),
        Quat::new(0.5, 0.5, 0.5, 0.5),
    ] {
        let depths = touching([slope.clone(), path_shape(path(3), 0.001)], offset, turn);
        assert_eq!(depths.len(), 1, "{turn:?}");
        assert!((depths[0] + 0.01).abs() < 1e-7, "{depths:?}");
    }
}

/// The compiled class finds nothing on a full concave circle, whose range of angles is empty in single precision, and
/// drops the rotation of an arc (ChCollisionModelBullet.cpp:336-352).
#[test]
fn a_concave_arc_holds_a_disc() {
    let offset = Vec3::Y * -0.16;
    let mut turned = arc(0., 0., 0.35, PI - 2.8, PI - 0.3, true);
    if let Piece::Arc { origin, .. } = &mut turned {
        origin.rotation = Quat::new(0., 0., 0., 1.);
    }
    for cup in [
        path(4),
        vec![arc(0., 0., 0.35, 0., TAU, true)],
        vec![turned],
    ] {
        let pair = [path_shape(cup, 0.001), path_shape(path(3), 0.001)];
        let depths = touching(pair, offset, Quat::IDENTITY);
        assert_eq!(depths.len(), 1);
        assert!((depths[0] + 0.01).abs() < 1e-7, "{depths:?}");
    }
    // A smaller cup than the disc never touches it, and the open side of a cup neither.
    let small = path_shape(vec![arc(0., 0., 0.19, 0., TAU, true)], 0.001);
    let disc = path_shape(path(3), 0.001);
    assert!(touching([small, disc.clone()], offset, Quat::IDENTITY).is_empty());
    let cup = path_shape(path(4), 0.001);
    assert!(touching([cup, disc], -offset, Quat::IDENTITY).is_empty());
}

/// Bullet reads a piece of a path as a mesh when it casts a ray; a ray passes a path here. The frame of a path moves it,
/// which the compiled narrow phase ignores (ChCollisionAlgorithmsBullet.cpp:387).
#[test]
fn a_frame_moves_a_path_and_rays_pass_it() {
    let mut world = System::new(Vec3::ZERO);
    let cup = path_shape(path(4), 0.001);
    let disc = path_shape(path(3), 0.001);
    let place = Frame::new(Vec3::new(3., 1., 0.), Quat::IDENTITY);
    for (shape, frame) in [(cup, place), (disc, Frame::IDENTITY)] {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        assert!(body.set_collision_model(&model(&[(shape, frame)])));
        assert_eq!(body.collision_envelope, 0.);
        world.add_body(body);
    }
    assert!(world.contacts().unwrap().is_empty());
    world.body_mut(1).unwrap().position = Vec3::new(3., 0.84, 0.);
    assert_eq!(world.contacts().unwrap().len(), 1);
    let hit = world.ray_hit(
        Vec3::new(3., 0.84, 1.),
        Vec3::new(3., 0.84, -1.),
        RayFilter::default(),
    );
    assert!(hit.unwrap().is_none());
}

/// ChCollisionModelBullet leaves the position of a point shape out (ChCollisionModelBullet.cpp:224-232), and the support
/// map of cbtBarrelShape divides by zero along its axis (cbtBarrelShape.cpp).
#[test]
fn a_point_has_its_position_and_a_barrel_its_poles() {
    let ray = |shape: ShapeGeometry, from: Vec3| {
        let mut world = System::new(Vec3::ZERO);
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        let shape = CollisionShape::new(shape, None).unwrap();
        assert!(body.set_collision_model(&model(&[(shape, Frame::IDENTITY)])));
        world.add_body(body);
        let hit = world.ray_hit(from, Vec3::ZERO, RayFilter::default());
        hit.unwrap().unwrap().point
    };
    let point = ShapeGeometry::Point {
        point: Vec3::Z,
        radius: 0.1,
    };
    assert!((ray(point, Vec3::Z * 3.) - Vec3::Z * 1.1).norm() < 1e-6);
    let barrel = ShapeGeometry::Barrel(BarrelShape {
        y_low: -0.2,
        y_high: 0.25,
        axis_vert: 0.8,
        axis_hor: 0.2,
        r_offset: 0.15,
    });
    // The compiled surface has the envelope of 0.03 and the margin of 0.01 around the barrel: a ray beside the axis hits
    // it at 0.29014.
    assert!((ray(barrel.clone(), Vec3::Y * 3.).y - 0.29).abs() < 1e-3);
    assert!((ray(barrel, Vec3::Y * -3.).y + 0.24).abs() < 1e-3);
}

/// A mesh without connectivity has the type of a mesh, and no archive.
#[test]
fn a_triangle_soup_is_a_mesh_without_archive() {
    let mut row = [0.; 13];
    row[..3].copy_from_slice(&[12., 1., 0.02]);
    let shape = shape(&row);
    assert_eq!(shape.kind(), CollisionShapeType::TriangleMesh);
    assert_eq!(shape.radius(), Some(0.02));
    assert_eq!(
        shape.bounding_box().max,
        Vec3::new(0.2, 0.15, 0.1) + Vec3::new(0.02, 0.02, 0.02)
    );
    assert!(shape.to_archive(false).is_none());
}
