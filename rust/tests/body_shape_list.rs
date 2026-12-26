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
    collision::{CollisionModel, CollisionShape, CollisionShapeType, ModelDefaults, ShapeGeometry},
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMaterialNsc, ContactMethod},
        Body, Error, Nsc, RayFilter, Smc, System, VIS_SHAPES,
    },
    solver::ChronoPsor,
    surface::{HullPoints, TriangleMesh},
};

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
                assert_eq!(f64::from(model.envelope()), v[8]);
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
    assert_eq!(last, PLACED);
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
    assert_eq!((contacts, states), (6839, 1720));
    assert!(worst[0] < POINT && worst[1] < FORCE && worst[2] < STATE);
}

/// The rays run against the state after the last step.
#[test]
fn rays_match_chrono() {
    let rows = rows();
    let (mut hits, mut misses, mut worst) = (0, 0, 0f64);
    for id in 0..=PLACED {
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
    assert_eq!((hits, misses), (476, 4));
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
    let point = CollisionShape::cone(None, 1., 1.).unwrap();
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
        model(&[(cube(1.), raised(1.)), (point, Frame::IDENTITY)]),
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
