//! Geometry and loading conventions of ChDemCollision.cuh and ChDemSMCtrimesh.cu.
use chrono_rs::{
    dem::{Dem, Error, Friction, Mesh},
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};
use std::sync::Arc;

fn mesh(faces: Vec<[usize; 3]>) -> Mesh {
    let vertices = vec![
        Vec3::ZERO,
        Vec3::X * 4.,
        Vec3::Y * 4.,
        Vec3::new(4., 4., 0.),
    ];
    Mesh {
        surface: Arc::new(TriangleMesh::new(vertices, faces).unwrap()),
        frame: Frame::IDENTITY,
        mass: 6.,
        velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
    }
}

fn world(p: Vec3) -> Dem {
    let max = Vec3::new(20., 20., 20.);
    let mut d = Dem::new(1., 2., 200., 4., Vec3::ZERO, -max, max).unwrap();
    d.add_particle(p, Vec3::ZERO).unwrap();
    d
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} != {b:?}");
}

#[test]
fn face_height_is_signed_but_edges_and_vertices_are_radial() {
    let x = Vec3::X;
    let y = Vec3::Y;
    let z = Vec3::Z;
    let back = -350. * 1.75_f64.sqrt() * z;
    for (p, q, f) in [
        (x + y + 0.75 * z, x + y, -25. * z),
        (x + y - 0.75 * z, x + y, back),
        (x + y - z, x + y, Vec3::ZERO),
        (x + y + z, x + y, Vec3::ZERO),
        (x - 0.45 * y + 0.6 * z, x, 15. * y - 20. * z),
        (x - 0.75 * z, x, 25. * z),
        (x, x, -200. * z),
        (4. * x - 0.75 * z, 4. * x, 25. * z),
        (-0.45 * x - 0.6 * y, Vec3::ZERO, 15. * x + 20. * y),
        (-0.8 * x - 0.8 * y, Vec3::ZERO, Vec3::ZERO),
    ] {
        let mut d = world(p);
        d.add_mesh(mesh(vec![[0, 1, 2]])).unwrap();
        d.step(0.01).unwrap();
        near(d.mesh_forces()[0], f);
        near(d.mesh_torques()[0], q.cross(f));
        near(d.particles()[0].velocity, -0.005 * f);
    }
}

#[test]
fn mesh_frame_applies_to_vertices_and_rates_are_world_space() {
    let mut d = world(Vec3::new(3.75, 0., 2.));
    let id = d.add_mesh(mesh(vec![[0, 1, 2]])).unwrap();
    // A cyclic permutation puts the face normal on X and the witness at (3,0,2).
    let frame = Frame {
        position: Vec3::new(3., -1., 1.),
        rotation: Quat::new(1., 1., 1., 1.),
    };
    assert!(d.set_mesh_motion(id, frame, Vec3::X, 2. * Vec3::Y));
    d.set_fixed(0, true);
    d.step(0.01).unwrap();
    // The surface velocity along X is 3 m/s and the reduced mass is 1.5 kg.
    near(d.mesh_forces()[0], -34. * Vec3::X);
    near(d.mesh_torques()[0], Vec3::new(0., -34., 34.));
    assert_eq!(d.meshes()[0].frame.position, frame.position);
    assert_eq!(d.meshes()[0].frame.rotation, Quat::new(0.5, 0.5, 0.5, 0.5));
    assert!(d.set_mesh_motion(id, Frame::IDENTITY, Vec3::ZERO, Vec3::ZERO));
    near(d.mesh_forces()[0], -34. * Vec3::X);
    d.step(0.01).unwrap();
    near(d.mesh_forces()[0], Vec3::ZERO);
}

#[test]
fn shared_edge_advances_one_spring_per_mesh_in_face_order() {
    let mut d = world(Vec3::new(2., 2., 0.75));
    d.set_fixed(0, true);
    d.set_multi_step_friction(Friction {
        coefficient: 1.,
        stiffness: 200.,
        damping: 0.,
    });
    for faces in [vec![[0, 1, 2], [1, 3, 2]], vec![[0, 1, 2]]] {
        d.add_mesh(Mesh {
            velocity: Vec3::X,
            ..mesh(faces)
        })
        .unwrap();
    }
    d.step(0.01).unwrap();
    // Each hit adds 0.01 m of slip. Tangential forces are 1+2 N and 1 N.
    near(d.mesh_forces()[0], Vec3::new(-3., 0., -50.));
    near(d.mesh_forces()[1], Vec3::new(-1., 0., -25.));
    let mut replay = Dem::from_checkpoint(&d.checkpoint().unwrap()).unwrap();
    for s in [&mut d, &mut replay] {
        assert!(s.set_mesh_motion(0, Frame::IDENTITY, Vec3::X, Vec3::ZERO));
        s.step(0.01).unwrap();
        near(s.mesh_forces()[0], Vec3::new(-7., 0., -50.));
        near(s.mesh_forces()[1], Vec3::new(-2., 0., -25.));
    }
    assert_eq!(d.checkpoint(), replay.checkpoint());
    let away = Frame::new(-Vec3::Z, Quat::IDENTITY);
    assert!(d.set_mesh_motion(0, away, Vec3::X, Vec3::ZERO));
    d.step(0.01).unwrap();
    assert!(d.set_mesh_motion(0, Frame::IDENTITY, Vec3::X, Vec3::ZERO));
    d.step(0.01).unwrap();
    near(d.mesh_forces()[0], Vec3::new(-3., 0., -50.));
    near(d.mesh_forces()[1], Vec3::new(-4., 0., -25.));
}

#[test]
fn failed_update_keeps_history_pose_and_reactions() {
    let mut d = world(Vec3::new(1., 1., 0.75));
    d.add_mesh(mesh(vec![[0, 1, 2]])).unwrap();
    d.set_multi_step_friction(Friction {
        coefficient: 1.,
        stiffness: 200.,
        damping: 0.,
    });
    d.set_angular_velocity(0, Vec3::X);
    d.step(0.001).unwrap();
    let state = d.checkpoint().unwrap();
    let bad = Frame {
        position: Vec3::X,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    assert!(!d.set_mesh_motion(0, bad, Vec3::Y, Vec3::Z));
    assert!(!d.set_mesh_motion(1, Frame::IDENTITY, Vec3::Y, Vec3::Z));
    assert_eq!(d.checkpoint().unwrap(), state);
    assert!(d.set_mesh_motion(0, Frame::IDENTITY, Vec3::Z * f64::MAX, Vec3::ZERO));
    let before = d.checkpoint().unwrap();
    assert_eq!(d.step(0.001), Err(Error::NonFinite));
    assert_eq!(d.checkpoint().unwrap(), before);
    assert!(d.set_mesh_motion(0, Frame::IDENTITY, Vec3::ZERO, Vec3::ZERO));
    let mut resumed = Dem::from_checkpoint(&state).unwrap();
    resumed.step(0.001).unwrap();
    d.step(0.001).unwrap();
    assert_eq!(d.checkpoint(), resumed.checkpoint());
}

#[test]
fn extreme_facet_sizes_keep_interior_contacts_on_the_winding_normal() {
    for side in [1e-90, 1e90] {
        // Large world coordinates are outside the particle grid, so shift
        // the mesh origin instead of moving the grain.
        let mut face = mesh(vec![[0, 1, 2]]);
        face.surface = Arc::new(
            TriangleMesh::new(
                vec![Vec3::ZERO, side * Vec3::X, side * Vec3::Y],
                vec![[0, 1, 2]],
            )
            .unwrap(),
        );
        face.frame.position = Vec3::new(-0.25 * side, -0.25 * side, 0.);
        let mut d = world(-0.75 * Vec3::Z);
        d.add_mesh(face).unwrap();
        d.step(0.001).unwrap();
        near(d.mesh_forces()[0], -350. * 1.75_f64.sqrt() * Vec3::Z);
    }
}

#[test]
fn coincident_triangle_edges_and_vertices_use_the_face_winding() {
    for (face, normal) in [([0, 1, 2], Vec3::Z), ([0, 2, 1], -Vec3::Z)] {
        for p in [
            Vec3::ZERO,
            4. * Vec3::X,
            4. * Vec3::Y,
            Vec3::X,
            Vec3::new(2., 2., 0.),
            Vec3::Y,
        ] {
            let mut d = world(p);
            d.add_mesh(mesh(vec![face])).unwrap();
            let hits = d.mesh_contacts(0, 0).unwrap();
            assert_eq!(hits.len(), 1);
            near(hits[0].normal, normal);
            near(hits[0].point, p);
            assert_eq!(hits[0].overlap, 1.);
            d.step(0.01).unwrap();
            near(d.mesh_forces()[0], -200. * normal);
            near(d.mesh_torques()[0], p.cross(-200. * normal));
            near(d.particles()[0].velocity, normal);
        }
    }
}

/// Host extraction of the two frictionless force blocks in ChDemSMCtrimesh.cu.
/// The device arithmetic uses float coefficients and accumulation per family.
#[test]
fn contact_loads_match_both_triangle_soup_kernels() {
    let rows = include_str!("dem-mesh-loads.csv");
    assert_eq!(rows.lines().count(), 44);
    let material = chrono_rs::dem::Material {
        young: 300.,
        poisson: 0.,
        restitution: 0.5,
    };
    let extent = Vec3::new(10., 10., 10.);
    let mut worst = 0f64;
    for line in rows.lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(r.len(), 16);
        let v = r[5] * Vec3::Z;
        let mut d = Dem::new(1., 2., 200., 4., Vec3::ZERO, -extent, extent).unwrap();
        if r[0] == 0. {
            assert!(d.set_materials(material, material, 0.));
        }
        d.add_particle(Vec3::new(r[2], r[3], r[4]), v).unwrap();
        let mut faces = vec![[0, 1, 2], [3, 2, 1]];
        faces.truncate(r[6] as usize);
        if r[1] < 0. {
            for f in &mut faces {
                f.swap(1, 2);
            }
        }
        d.add_mesh(mesh(faces)).unwrap();
        d.step(0.01).unwrap();
        let force = (d.particles()[0].velocity - v) * 200.;
        near(force, -d.mesh_forces()[0]);
        let loads = [force, d.mesh_forces()[0], d.mesh_torques()[0]];
        for (i, expected) in r[7..].iter().enumerate() {
            let diff = (loads[i / 3][i % 3] - expected).abs() / expected.abs().max(1.);
            assert!(
                diff < 5e-7,
                "{line} component {i}, relative difference {diff}"
            );
            worst = worst.max(diff);
        }
    }
    println!("44 triangle loads, maximum relative difference {worst:e}");
}

#[test]
fn an_inexact_fraction_along_an_edge_does_not_create_a_tangent() {
    for (face, normal) in [([0, 1, 2], Vec3::Z), ([0, 2, 1], -Vec3::Z)] {
        for dz in [0., 1e-25, -1e-25] {
            let mut family = mesh(vec![face]);
            let a = Vec3::ZERO;
            family.surface = Arc::new(
                TriangleMesh::new(vec![a, 22. * Vec3::X, 4. * Vec3::Y], vec![face]).unwrap(),
            );
            let mut d = world(Vec3::new(15., 0., dz));
            d.add_mesh(family).unwrap();
            let hits = d.mesh_contacts(0, 0).unwrap();
            assert_eq!(hits.len(), 1);
            near(hits[0].point, Vec3::new(15., 0., 0.));
            near(
                hits[0].normal,
                if dz == 0. {
                    normal
                } else {
                    dz.signum() * Vec3::Z
                },
            );
        }
    }
}
