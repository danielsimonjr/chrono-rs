use super::super::{Lidar, Return, Scene, Shape};
use super::*;
use crate::{
    camera::{DepthCamera, Label, Lens, Lighting},
    geometry::CollisionMesh,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    radar::Radar,
    surface::TriangleMesh,
};
use std::{
    f64::consts::{FRAC_PI_2, FRAC_PI_6},
    sync::Arc,
};

fn surface(points: Vec<Vec3>, quads: &[[usize; 4]]) -> CollisionMesh {
    let faces = quads
        .iter()
        .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]])
        .collect();
    CollisionMesh::new(TriangleMesh::new(points, faces).unwrap()).unwrap()
}

fn body(shape: CollisionMesh, x: f64) -> Body {
    let mut b = Body::new(1., Vec3::X * x).unwrap();
    b.mesh = Some(shape);
    b
}

fn cube() -> CollisionMesh {
    let points = (0..8)
        .map(|i| {
            let coord = |bit| if i & bit == 0 { -1. } else { 1. };
            Vec3::new(coord(1), coord(2), coord(4))
        })
        .collect();
    surface(
        points,
        &[
            [0, 4, 6, 2],
            [1, 3, 7, 5],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 2, 3, 1],
            [4, 5, 7, 6],
        ],
    )
}

#[test]
fn transformed_mesh_lidar_radar_normal_and_color_agree() {
    let pose = Frame::new(
        Vec3::new(10., -2., -1.),
        Quat::from_axis_angle(Vec3::Y, 0.3),
    );
    let mut target = body(cube(), 0.);
    target.orientation = pose.rotation * Quat::from_axis_angle(Vec3::Z, FRAC_PI_6);
    // Aim through the front face's shared diagonal at its exact center.
    let normal = target.orientation.rotate(-Vec3::X);
    target.position = pose.transform_point(3. * Vec3::X) - normal;
    target.velocity = pose.rotation.rotate(2. * Vec3::X);
    let mut world = System::default();
    let id = world.add_body(target);
    let lidar = Lidar::new(1, 1, 0., 0., 0., 0., 10.).unwrap();
    let hit = lidar.scan(&world, pose, None).unwrap()[0];
    assert_eq!(hit.body, Some(id));
    assert!((hit.point - 3. * Vec3::X).norm() < 1e-12);
    assert!((hit.intensity - FRAC_PI_6.cos()).abs() < 1e-12);
    assert_eq!(
        lidar.scan(&world, pose, Some(id)).unwrap()[0],
        Return::default()
    );
    let radar = Radar::new(1, 1, 0., 0., 0., 10.).unwrap();
    let echo = radar
        .scan(&world, pose, pose.rotation.rotate(Vec3::X), None, &[0.4])
        .unwrap()[0];
    assert_eq!(echo.range, hit.range);
    assert_eq!(echo.rcs, hit.intensity * 0.4);
    assert!((echo.radial_speed - 1.).abs() < 1e-12);
    let camera = DepthCamera::new(1, 1, FRAC_PI_2, 0., 10., Lens::Pinhole).unwrap();
    let label = Label {
        class_id: 12,
        instance_id: 7,
    };
    let pixel = camera.surfaces(&world, pose, None, &[label]).unwrap()[0];
    assert_eq!(pixel.label, label);
    assert_eq!(pixel.depth, hit.range);
    assert!((pixel.normal - normal).norm() < 1e-12);
    let light = Lighting {
        direction: normal,
        ambient: 0.,
        background: [12, 13, 14],
    };
    assert_eq!(
        camera
            .rgba(&world, pose, None, &[[31, 45, 203]], light)
            .unwrap(),
        [31, 45, 203, 255]
    );
}

#[test]
fn sensors_see_offset_mesh_but_radar_uses_com_velocity() {
    let mut target = body(cube(), 5.);
    target.position.y = 2.;
    target.angular_velocity = 2. * Vec3::Z;
    let rotation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_6);
    target.reference_to_com = Frame::new(-2. * Vec3::Y, rotation);
    let mut world = System::default();
    let id = world.add_body(target);
    let pose = Frame::IDENTITY;
    let lidar = Lidar::new(1, 1, 0., 0., 0., 0., 10.).unwrap();
    let hit = lidar.scan(&world, pose, None).unwrap()[0];
    assert_eq!(hit.body, Some(id));
    let distance = 5. - 1. / FRAC_PI_6.cos();
    assert!((hit.range - distance).abs() < 1e-12);
    let camera = DepthCamera::new(1, 1, FRAC_PI_2, 0., 10., Lens::Pinhole).unwrap();
    let pixel = camera
        .surfaces(&world, pose, None, &[Label::default()])
        .unwrap()[0];
    assert_eq!(pixel.depth, hit.range);
    assert!((pixel.normal - rotation.rotate(-Vec3::X)).norm() < 1e-12);
    let radar = Radar::new(1, 1, 0., 0., 0., 10.).unwrap();
    let echo = radar.scan(&world, pose, Vec3::ZERO, None, &[]).unwrap()[0];
    assert_eq!(echo.range, hit.range);
    // The hit is 2 m below the COM in Y. Rotation contributes 4 m/s in X.
    assert!((echo.radial_speed - 4.).abs() < 1e-12);
    assert!((echo.velocity.y - 2. * (distance - 5.)).abs() < 1e-12);
}

#[test]
fn two_sided_edges_hole_and_nearest_of_shared_instances() {
    // A square frame, normal +X. The opening leaves the middle ray clear.
    let square = |s: f64| {
        [
            Vec3::new(0., -s, -s),
            Vec3::new(0., s, -s),
            Vec3::new(0., s, s),
            Vec3::new(0., -s, s),
        ]
    };
    let frame = surface(
        [square(1.), square(0.5)].concat(),
        &[[0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]],
    );
    let mut world = System::default();
    world.add_body(body(frame.clone(), 4.));
    let id = world.add_body(body(frame, 2.));
    let mut ball = Body::new(1., 6. * Vec3::X).unwrap();
    ball.radius = 1.;
    world.add_body(ball);
    let from = |p| Scene::new(&world, Frame::new(p, Quat::IDENTITY), None).unwrap();
    let opening = from(Vec3::ZERO);
    let trees = opening
        .shapes
        .iter()
        .filter_map(|(_, shape)| match shape {
            Shape::Mesh { tree, .. } => Some(tree),
            _ => None,
        })
        .collect::<Vec<_>>();
    assert!(Arc::ptr_eq(trees[0], trees[1]));
    assert_eq!(opening.trace(Vec3::X, 0., 10.).point, 5. * Vec3::X);
    assert_eq!(opening.trace(Vec3::X, 0., 5.), Return::default());
    for origin in [0.5 * Vec3::Y, Vec3::Y + Vec3::Z, -0.75 * Vec3::Z] {
        let scene = from(origin);
        let (hit, n) = scene.trace_surface(Vec3::X, 0., 10.);
        assert_eq!(hit.body, Some(id));
        assert_eq!(hit.point, 2. * Vec3::X);
        assert_eq!(n, Vec3::X);
        assert_eq!(scene.trace(Vec3::X, 0., 2.), Return::default());
        assert_eq!(scene.trace(Vec3::X, 2., 10.).range, 4.);
        let reverse = from(origin + 3. * Vec3::X);
        let (hit, n) = reverse.trace_surface(-Vec3::X, 0., 10.);
        assert_eq!(hit.point, -Vec3::X);
        assert_eq!(n, Vec3::X);
    }
    let parallel = from(2. * Vec3::X);
    assert_eq!(parallel.trace(Vec3::Y, 0., 10.), Return::default());
    world.body_mut(id).unwrap().radius = 1.;
    assert!(Scene::new(&world, Frame::IDENTITY, None).is_none());
    assert!(Scene::new(&world, Frame::IDENTITY, Some(id)).is_some());
}

#[test]
fn triangulated_cuboid_matches_slab_intersections_and_clipped_exits() {
    let mut mesh_world = System::default();
    let mut box_world = System::default();
    let mut target = body(cube(), 4.);
    target.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.47);
    let mut cuboid = Body::cuboid(1., target.position, Vec3::new(2., 2., 2.)).unwrap();
    cuboid.orientation = target.orientation;
    mesh_world.add_body(target);
    box_world.add_body(cuboid);
    let camera = DepthCamera::new(37, 27, 1.2, 0., 10., Lens::Pinhole).unwrap();
    let mut counts = [0; 2];
    for (bin, near) in [0., 4.].into_iter().enumerate() {
        let scene = Scene::new(&mesh_world, Frame::IDENTITY, None).unwrap();
        let reference = Scene::new(&box_world, Frame::IDENTITY, None).unwrap();
        for row in 0..27 {
            for column in 0..37 {
                let d = camera.direction(column, row).unwrap();
                let (a, na) = scene.trace_surface(d, near, 10.);
                let (b, nb) = reference.trace_surface(d, near, 10.);
                assert_eq!(a.body, b.body);
                assert!((a.range - b.range).abs() < 1e-11);
                assert!((a.intensity - b.intensity).abs() < 1e-12);
                assert!((na - nb).norm() < 1e-12);
                if a.body.is_some() {
                    counts[bin] += 1;
                }
            }
        }
    }
    assert!(counts[0] > counts[1] && counts[1] > 0);
}

#[test]
fn dense_tessellation_preserves_edges_vertices_and_misses() {
    let size = 64;
    let mut points = Vec::new();
    let mut quads = Vec::new();
    for y in 0..=size {
        for z in 0..=size {
            let id = points.len();
            points.push(Vec3::new(0., y as f64 - 32., z as f64 - 32.));
            if y < size && z < size {
                quads.push([id, id + size + 1, id + size + 2, id + 1]);
            }
        }
    }
    let mesh = surface(points, &quads);
    let tree = Tree::new(&mesh).unwrap();
    for y in -33..=33 {
        for z in -33..=33 {
            let hit = tree.trace(Vec3::new(-8., y as f64, z as f64), Vec3::X, 0., 10.);
            if (-32..=32).contains(&y) && (-32..=32).contains(&z) {
                assert_eq!(hit, Some((8., Vec3::X)));
            } else {
                assert!(hit.is_none());
            }
        }
    }
}
