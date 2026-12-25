//! ChCollisionModel::GetBoundingBox(local) and fresh Bullet world bounds.
use chrono_rs::{
    geometry::{Aabb, Capsule, CollisionMesh, Cuboid, Cylinder},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    surface::TriangleMesh,
};

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}
fn expected(v: &[f64]) -> Aabb {
    Aabb {
        min: xyz(v),
        max: xyz(&v[3..]),
    }
}

fn add(world: &mut System, v: &[f64]) -> usize {
    let mut body = Body::new(1., xyz(&v[5..])).unwrap();
    body.fixed = true;
    body.family = 3;
    body.mask = 0x7fff ^ (1 << 3);
    body.orientation = Quat::new(v[8], v[9], v[10], v[11]);
    body.collision_envelope = v[2];
    match v[1] as usize {
        0 => body.radius = 0.31,
        1 => {
            body.cuboid = Cuboid::new(Vec3::new(0.53, 0.375, 0.628));
            body.mesh_box_margin = v[3];
        }
        2 => body.capsule = Capsule::new(0.21, 0.376),
        3 => {
            body.cylinder = Cylinder::new(0.221, 0.628);
            body.mesh_cylinder_margin = v[3];
        }
        kind => {
            let vertices = vec![
                Vec3::new(-0.75, 0.125, 0.25),
                Vec3::new(0.32, -0.45, 0.39),
                Vec3::new(0.75, 0.125, -0.4),
                Vec3::new(0.2, 0.55, 0.5),
                Vec3::new(-3., 4., 9.),
            ];
            let mut faces = vec![[0, 1, 2]];
            if kind == 5 {
                faces.push([0, 2, 3]);
            }
            body.mesh = CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap());
            body.mesh_sweep_radius = v[4];
        }
    }
    world.add_body(body)
}

#[test]
fn fresh_model_and_system_bounds() {
    let rows: Vec<Vec<f64>> = include_str!("collision-bounds.csv")
        .lines()
        .map(|row| row.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 24);
    for scene in rows.chunks(6) {
        let mut world = System::default();
        world.set_spring_damper();
        assert!(world.set_nsc(Some(Nsc::default())));
        for row in scene {
            assert_eq!(row.len(), 30);
            let id = add(&mut world, row);
            assert_eq!(id, row[1] as usize);
            assert_eq!(
                world.model_bounds(id, true).unwrap(),
                Some(expected(&row[12..])),
                "local {} {id}",
                row[0]
            );
            assert_eq!(
                world.model_bounds(id, false).unwrap(),
                Some(expected(&row[18..])),
                "world {} {id}",
                row[0]
            );
            // ChPhysicsItem::GetCenter is the middle of the world bounds.
            let w = expected(&row[18..]);
            assert_eq!(world.model_center(id).unwrap(), Some((w.min + w.max) * 0.5));
        }
        assert_eq!(world.collision_bounds().unwrap(), expected(&scene[0][24..]));
    }
}

#[test]
fn unbound_shapes_and_live_reference_frames() {
    let mut world = System::default();
    world.set_spring_damper();
    let empty = Aabb {
        min: Vec3::ZERO,
        max: Vec3::ZERO,
    };
    assert_eq!(world.collision_bounds().unwrap(), empty);
    let id = world.add_body(Body::new(1., Vec3::X * 100.).unwrap());
    assert!(world.model_bounds(id + 1, false).is_err());
    assert_eq!(world.model_bounds(id, true).unwrap(), None);
    assert_eq!(world.model_center(id).unwrap(), None);
    assert!(world.model_center(id + 1).is_err());
    assert_eq!(world.collision_bounds().unwrap(), empty);
    let b = world.body_mut(id).unwrap();
    b.mask = 0;
    b.radius = 0.25;
    b.collision_envelope = 0.125;
    b.reference_to_com = Frame::new(Vec3::Z, Quat::IDENTITY);
    assert_eq!(
        world.collision_bounds().unwrap().max,
        Vec3::new(100.25, 0.25, 1.25)
    );
    assert!(world.set_nsc(Some(Nsc::default())));
    assert_eq!(
        world.collision_bounds().unwrap().max,
        Vec3::new(100.375, 0.375, 1.375)
    );
    world.body_mut(id).unwrap().position = Vec3::ZERO;
    assert_eq!(
        world.collision_bounds().unwrap().max,
        Vec3::new(0.375, 0.375, 1.375)
    );
    world.body_mut(id).unwrap().position = Vec3::X * f64::MAX;
    assert!(world.collision_bounds().is_err());
}
