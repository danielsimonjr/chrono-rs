//! Motion and contact impulses of a rigid capsule on a swept BST shell.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, MeshContactMode, Smc, SmcMaterial, SmcModel, System},
    shell::{Error, Mesh, SelfContact},
    shell_material::Material,
};

const DT: f64 = 1. / 1024.;
const D: f64 = 1. / 32.;
const INERTIA: f64 = 0.025;

fn panel(mesh: &mut Mesh, offset: Vec3) {
    let ids = [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y]
        .map(|p| mesh.add_node(p + offset, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
}

fn scene() -> (Mesh, System, SelfContact) {
    let settings = SelfContact {
        sweep_radius: D,
        friction: 0.5,
        smc: Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            ..Smc::default()
        },
        coefficients: SmcMaterial {
            kn: 128.,
            kt: 4096.,
            gn: 2.,
            gt: 1.,
            ..SmcMaterial::default()
        },
        ..SelfContact::default()
    };
    let mut mesh = Mesh::default();
    panel(&mut mesh, Vec3::ZERO);
    let mut world = System::new(Vec3::ZERO);
    // The closed-form checks use the analytic path; replay selects the Bullet path of the generator.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_smc(Some(settings.smc)));
    let mut body = Body::capsule(1., Vec3::Z * 0.25, 0.125, 0.25).unwrap();
    body.velocity = Vec3::new(0.25, 0., -0.125);
    body.inertia = Vec3::new(INERTIA, INERTIA, INERTIA);
    body.material.friction = Some(settings.friction);
    body.smc_material = settings.coefficients;
    world.add_body(body);
    (mesh, world, settings)
}

fn momentum(mesh: &Mesh, first: usize) -> Vec3 {
    (first..first + 3).fold(Vec3::ZERO, |p, i| {
        let n = mesh.node(i).unwrap();
        p + n.velocity * n.mass
    })
}

fn replay(csv: &str, horizontal: bool) {
    let (mut mesh, mut world, settings) = scene();
    // shell-rigid-mesh.sh runs ChSystemSMC with the Bullet collision system in both cases.
    world.mesh_contact_mode = MeshContactMode::Scalar;
    if horizontal {
        let body = world.body_mut(0).unwrap();
        body.position.z = 0.125;
        body.orientation = Quat::from_axis_angle(Vec3::X, -std::f64::consts::FRAC_PI_2);
    }
    // Both cases replay the Bullet path of the generator to 1e-10. The scalar algorithm
    // rounds the two witnesses independently to f32 (measured gap error 4.2e-9 upright).
    let replay_tolerance = 1e-10;
    let gap_tolerance = 7e-9;
    assert_eq!(csv.lines().count(), 256);
    let mut active = 0;
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), if horizontal { 39 } else { 36 });
        assert_eq!(row[0], step as f64);
        let p = momentum(&mesh, 0);
        let body = world.body(0).unwrap();
        let (velocity, spin) = (body.velocity, body.angular_velocity);
        let hits = mesh.capsule_contacts(&world, DT, settings).unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        for hit in &hits {
            assert_eq!((hit.face, hit.body), (0, 0));
            assert_eq!(hit.effective_radius, 0.1);
            assert!((hit.normal.norm() - 1.).abs() < 1e-12);
            let gap = (hit.point_b - hit.point_a).dot(hit.normal);
            assert!(hit.depth < 0. && (gap - hit.depth).abs() < gap_tolerance);
            if horizontal {
                assert_eq!(hit.force == Vec3::ZERO, (160..168).contains(&step));
            }
            force += hit.force;
            torque += (hit.point_b - body.position).cross(hit.force);
        }
        if step == 0 {
            assert_eq!(hits[0].normal, Vec3::Z);
            assert_eq!(hits[0].depth, -D);
            assert_eq!(hits[0].point_a, Vec3::Z * D);
            assert_eq!(hits[0].point_b, Vec3::ZERO);
            assert_eq!(force, Vec3::new(-1.125, 0., 4.125));
            let arm = if horizontal { 0.125 } else { 0.25 };
            assert_eq!(torque, Vec3::Y * (arm * 1.125));
        }
        let count = mesh
            .step_with_rigid_bodies(&mut world, DT, settings, false)
            .unwrap();
        assert_eq!(count, hits.len());
        active += count;
        assert_eq!(world.time(), (step + 1) as f64 * DT);
        assert_eq!(mesh.time(), world.time());
        let body = world.body(0).unwrap();
        assert!((momentum(&mesh, 0) - p + force * DT).norm() < 1e-12);
        assert!((body.velocity - velocity - force * DT).norm() < 1e-12);
        assert!(((body.angular_velocity - spin) * INERTIA - torque * DT).norm() < 1e-12);
        let compare = |column: usize, v: Vec3| {
            let tolerance = replay_tolerance;
            for (j, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                let expected = row[column + j];
                assert!(
                    (x - expected).abs() <= tolerance,
                    "step {step}, field {}, {x} vs {expected}",
                    column + j
                );
            }
        };
        for id in 0..3 {
            let n = mesh.node(id).unwrap();
            compare(2 + 6 * id, n.position);
            compare(5 + 6 * id, n.velocity);
        }
        compare(20, body.position);
        compare(23, body.velocity);
        compare(26, body.angular_velocity);
        let q = body.orientation;
        for (j, x) in [q.w, q.x, q.y, q.z].into_iter().enumerate() {
            assert!(
                (x - row[29 + j]).abs() <= replay_tolerance,
                "step {step}, quaternion {j}"
            );
        }
        compare(33, force);
        if horizontal {
            compare(36, hits.first().map_or(Vec3::ZERO, |hit| hit.point_b));
        }
    }
    assert_eq!(active, if horizontal { 168 } else { 167 });
}

#[test]
fn sliding_capsule_matches_chrono_and_transfers_both_impulses() {
    replay(include_str!("shell-capsule.csv"), false);
}

#[test]
fn scalar_horizontal_capsule_preserves_witnesses_during_unloading() {
    replay(include_str!("shell-horizontal.csv"), true);
}

#[test]
fn tilted_cap_preserves_face_and_body_ids_and_applies_the_offset_moment() {
    let (mut mesh, mut world, settings) = scene();
    // A second panel and a third body disambiguate face and rigid IDs.
    panel(&mut mesh, Vec3::X * 4.);
    world.add_body(Body::new(1., Vec3::Y * 4.).unwrap());
    let mut tilted = world.body(0).unwrap().clone();
    tilted.position = Vec3::new(4., 0., 0.225);
    tilted.orientation = Quat::from_axis_angle(Vec3::Y, 0.8_f64.acos());
    assert_eq!(world.add_body(tilted), 2);
    let hits = mesh.capsule_contacts(&world, DT, settings).unwrap();
    assert_eq!(hits.len(), 2);
    let hit = hits.iter().find(|h| h.body == 2).unwrap();
    assert_eq!(hit.face, 1);
    // Axis (0.6,0,0.8) puts the lower hemisphere center 0.075 m left of the COM.
    assert!((hit.point_a - Vec3::new(3.925, 0., D)).norm() < 1e-12);
    assert!((hit.point_b - Vec3::new(3.925, 0., 0.)).norm() < 1e-12);
    assert!((hit.normal - Vec3::Z).norm() < 1e-12);
    assert!((hit.depth + D).abs() < 1e-12);
    assert!((hit.force - Vec3::new(-1.125, 0., 4.125)).norm() < 1e-12);
    let mut meshes = [Mesh::default(), mesh];
    let count = Mesh::step_group_with_rigid_bodies(
        &mut meshes,
        &mut world,
        DT,
        &[settings; 2],
        &[false; 2],
    )
    .unwrap();
    assert_eq!(count, 2);
    let spin = world.body(2).unwrap().angular_velocity;
    assert!((spin * INERTIA - Vec3::Y * (0.5625 * DT)).norm() < 1e-12);
    assert!((momentum(&meshes[1], 3) + hit.force * DT).norm() < 1e-12);
}

#[test]
fn masks_gate_capsules_and_sphere_only_contact_excludes_them() {
    let (mut mesh, mut world, settings) = scene();
    let velocity = world.body(0).unwrap().velocity;
    assert!(mesh
        .sphere_contacts(&world, DT, settings)
        .unwrap()
        .is_empty());
    assert_eq!(mesh.step_with_spheres(&mut world, DT, settings).unwrap(), 0);
    world.body_mut(0).unwrap().family = 15;
    mesh.set_collision_filter(1, 0x7fff).unwrap();
    assert!(mesh
        .capsule_contacts(&world, DT, settings)
        .unwrap()
        .is_empty());
    mesh.set_collision_filter(1, u16::MAX).unwrap();
    world.body_mut(0).unwrap().mask = 0xfffd;
    assert_eq!(
        mesh.step_with_rigid_bodies(&mut world, DT, settings, false)
            .unwrap(),
        0
    );
    assert_eq!(world.body(0).unwrap().velocity, velocity);
    world.body_mut(0).unwrap().mask = 1 << 1;
    assert_eq!(
        mesh.capsule_contacts(&world, DT, settings).unwrap().len(),
        1
    );
}

#[test]
fn last_shell_failure_rolls_back_the_capsule() {
    let (mesh, mut world, settings) = scene();
    let mut shells = [mesh, Mesh::default()];
    shells[1].add_node(Vec3::Z, false).unwrap();
    let checkpoint = world.checkpoint().unwrap();
    assert_eq!(
        Mesh::step_group_with_rigid_bodies(
            &mut shells,
            &mut world,
            DT,
            &[settings; 2],
            &[false; 2]
        ),
        Err(Error::MasslessNode)
    );
    assert_eq!(world.checkpoint().unwrap(), checkpoint);
    assert!(shells.iter().all(|m| m.time() == 0.));
    assert_eq!(momentum(&shells[0], 0), Vec3::ZERO);
}

#[test]
fn zero_length_capsule_and_sphere_share_geometry_but_keep_distinct_reports() {
    let (mut shell, mut world, settings) = scene();
    let offset = Vec3::X * 4.;
    panel(&mut shell, offset);
    let cap = world.body_mut(0).unwrap();
    cap.capsule = Some(chrono_rs::geometry::Capsule::new(0.25, 0.).unwrap());
    let mut ball = cap.clone();
    ball.capsule = None;
    ball.radius = 0.25;
    ball.position += offset;
    world.add_body(ball);
    let caps = shell.capsule_contacts(&world, DT, settings).unwrap();
    let balls = shell.sphere_contacts(&world, DT, settings).unwrap();
    assert_eq!((caps.len(), balls.len()), (1, 1));
    assert_eq!((caps[0].face, caps[0].body), (0, 0));
    assert_eq!((balls[0].face, balls[0].body), (1, 1));
    assert_eq!(caps[0].force, balls[0].force);
    assert_eq!(caps[0].point_b + offset, balls[0].point_b);
    assert_eq!(
        shell
            .step_with_rigid_bodies(&mut world, DT, settings, false)
            .unwrap(),
        2
    );
    assert_eq!(
        world.body(0).unwrap().velocity,
        world.body(1).unwrap().velocity
    );
    assert_eq!(momentum(&shell, 0), momentum(&shell, 3));
}
