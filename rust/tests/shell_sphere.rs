//! Coupled sliding sphere and swept BST triangle from shell-sphere.sh.
use chrono_rs::{
    math::Vec3,
    physics::{Body, MeshContactMode, Smc, SmcMaterial, SmcModel, System},
    shell::{Error, Mesh, SelfContact, SphereContact},
    shell_material::Material,
};

const DT: f64 = 1. / 1024.;
const SWEEP: f64 = 1. / 32.;
const RADIUS: f64 = 0.25;
const INERTIA: f64 = 0.025;

fn scene() -> (Mesh, System, SelfContact) {
    let settings = SelfContact {
        sweep_radius: SWEEP,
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
    let ids =
        [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y].map(|p| mesh.add_node(p, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_smc(Some(settings.smc)));
    let mut sphere = Body::new(1., Vec3::Z * RADIUS).unwrap();
    sphere.radius = RADIUS;
    sphere.inertia = Vec3::new(INERTIA, INERTIA, INERTIA);
    sphere.velocity = Vec3::new(0.25, 0., -0.125);
    sphere.material.friction = Some(settings.friction);
    sphere.smc_material = settings.coefficients;
    assert_eq!(world.add_body(sphere), 0);
    (mesh, world, settings)
}

fn add_tip(mesh: &mut Mesh) {
    let ids = [
        Vec3::new(-0.375, -0.25, SWEEP),
        Vec3::new(-0.625, -0.25, SWEEP + 0.5),
        Vec3::new(-0.375, -0.5, SWEEP + 0.5),
    ]
    .map(|p| mesh.add_node(p, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
}

fn momentum(mesh: &Mesh, first: usize) -> Vec3 {
    (first..mesh.node_count()).fold(Vec3::ZERO, |p, i| {
        let node = mesh.node(i).unwrap();
        p + node.velocity * node.mass
    })
}

fn check_hit(hit: &SphereContact, mode: MeshContactMode) {
    assert_eq!(hit.effective_radius, 0.1);
    assert!((hit.normal.norm() - 1.).abs() < 1e-12);
    let gap = (hit.point_b - hit.point_a).dot(hit.normal);
    // Bullet rounds the scalar depth and the two witnesses separately.
    let tolerance = if mode == MeshContactMode::Scalar {
        5e-9
    } else {
        1e-12
    };
    assert!(hit.depth < 0. && (gap - hit.depth).abs() < tolerance);
}

fn compare_row(row: &[f64], step: usize, mode: MeshContactMode) -> impl FnMut(Vec3, f64) + '_ {
    let mut column = 2;
    move |v, geometric| {
        let tolerance = if mode == MeshContactMode::Scalar {
            1e-11
        } else {
            geometric
        };
        for actual in [v.x, v.y, v.z] {
            let expected = row[column];
            assert!(
                (actual - expected).abs() <= tolerance,
                "step {step}, field {column}, {actual} vs {expected}"
            );
            column += 1;
        }
    }
}

fn check_trajectory(mixed: bool, mode: MeshContactMode) -> usize {
    let (mut mesh, mut world, settings) = scene();
    world.mesh_contact_mode = mode;
    let csv = if mixed {
        add_tip(&mut mesh);
        mesh.set_scalar_contacts(mode == MeshContactMode::Scalar);
        include_str!("shell-mixed.csv")
    } else {
        include_str!("shell-sphere.csv")
    };
    assert_eq!(csv.lines().count(), 256);
    let mut active = 0;
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), if mixed { 54 } else { 29 });
        assert_eq!(row[0], step as f64);
        let before = momentum(&mesh, 0);
        let tip_before = momentum(&mesh, 3);
        let body = world.body(0).unwrap();
        let (velocity, spin) = (body.velocity, body.angular_velocity);
        let hits = mesh.sphere_contacts(&world, DT, settings).unwrap();
        let internal = mesh.self_contacts(DT, settings).unwrap();
        let total = hits.len() + internal.len();
        assert_eq!(total as f64, row[1], "step {step}");
        let mut tip_force = Vec3::ZERO;
        for hit in &internal {
            assert_eq!(hit.faces, [0, 1]);
            tip_force += hit.force;
        }
        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        for hit in &hits {
            assert_eq!((hit.face, hit.body), (0, 0));
            check_hit(hit, mode);
            force += hit.force;
            torque += (hit.point_b - body.position).cross(hit.force);
        }
        if step == 0 {
            let hit = &hits[0];
            assert_eq!(hit.normal, Vec3::Z);
            assert_eq!(hit.depth, -SWEEP);
            assert_eq!(hit.point_a, Vec3::Z * SWEEP);
            assert_eq!(hit.point_b, Vec3::ZERO);
            // Reduced mass 1/2, tangential trial below the friction cap.
            assert_eq!(force, Vec3::new(-1.125, 0., 4.125));
            assert_eq!(torque, Vec3::Y * 0.28125);
            if mixed {
                assert_eq!(tip_force, Vec3::Z * 4.);
            }
        }
        let count = if mixed {
            mesh.step_with_spheres_and_self_contact(&mut world, DT, settings)
        } else {
            mesh.step_with_spheres(&mut world, DT, settings)
        }
        .unwrap();
        assert_eq!(count, total);
        active += count;
        assert_eq!(mesh.time(), (step + 1) as f64 * DT);
        assert_eq!(world.time(), mesh.time());
        let sphere = world.body(0).unwrap();
        assert!((momentum(&mesh, 0) - before + force * DT).norm() < 1e-12);
        assert!((momentum(&mesh, 3) - tip_before - tip_force * DT).norm() < 1e-12);
        assert!(((sphere.velocity - velocity) * sphere.mass() - force * DT).norm() < 1e-12);
        assert!(((sphere.angular_velocity - spin) * INERTIA - torque * DT).norm() < 1e-12);

        let mut compare = compare_row(&row, step, mode);
        for id in 0..mesh.node_count() {
            let node = mesh.node(id).unwrap();
            compare(node.position, 1e-8);
            compare(node.velocity, 1e-7);
        }
        compare(sphere.position, 1e-8);
        compare(sphere.velocity, 1e-7);
        compare(sphere.angular_velocity, 1e-7);
        if mixed {
            compare(force, 1e-5);
            compare(tip_force, 1e-5);
            let mask = u8::from(!hits.is_empty()) | (u8::from(!internal.is_empty()) << 1);
            assert_eq!(mask as f64, row[53], "step {step}");
        }
    }
    active
}

#[test]
fn sliding_sphere_matches_chrono_and_transfers_contact_impulses() {
    assert_eq!(check_trajectory(false, MeshContactMode::Auto), 168);
}

#[test]
fn scalar_sliding_sphere_matches_chrono() {
    assert_eq!(check_trajectory(false, MeshContactMode::Scalar), 168);
}

#[test]
fn simultaneous_sphere_and_self_contact_match_chrono() {
    assert_eq!(check_trajectory(true, MeshContactMode::Auto), 232);
}

#[test]
fn scalar_sphere_and_self_contact_match_chrono() {
    assert_eq!(check_trajectory(true, MeshContactMode::Scalar), 232);
}

#[test]
fn sphere_step_excludes_the_disconnected_tip_by_default() {
    let (mut mesh, mut world, settings) = scene();
    add_tip(&mut mesh);
    assert_eq!(mesh.self_contacts(DT, settings).unwrap().len(), 1);
    assert_eq!(mesh.step_with_spheres(&mut world, DT, settings).unwrap(), 1);
    assert!(momentum(&mesh, 3).norm() < 1e-12);
    assert!(momentum(&mesh, 0).norm() > 0.);
}

#[test]
fn both_masks_must_permit_the_pair() {
    for (shell_mask, sphere_mask) in [(0x7fff, 0xffff), (0xffff, 0xfffd)] {
        let (mut mesh, mut world, settings) = scene();
        mesh.set_collision_filter(1, shell_mask).unwrap();
        let body = world.body_mut(0).unwrap();
        body.family = 15;
        body.mask = sphere_mask;
        let velocity = body.velocity;
        assert!(mesh
            .sphere_contacts(&world, DT, settings)
            .unwrap()
            .is_empty());
        assert_eq!(mesh.step_with_spheres(&mut world, DT, settings).unwrap(), 0);
        assert_eq!(world.body(0).unwrap().velocity, velocity);
        assert_eq!(momentum(&mesh, 0), Vec3::ZERO);
        mesh.set_collision_filter(1, 1 << 15).unwrap();
        world.body_mut(0).unwrap().mask = 1 << 1;
        assert_eq!(mesh.sphere_contacts(&world, DT, settings).unwrap().len(), 1);
        // A second body on the same face distinguishes the two ID spaces.
        let mut other = world.body(0).unwrap().clone();
        other.position = Vec3::new(-0.5, -0.5, RADIUS);
        let id = world.add_body(other);
        let hits = mesh.sphere_contacts(&world, DT, settings).unwrap();
        assert_eq!(hits.len(), 2);
        assert!(hits.iter().any(|h| h.body == id && h.face == 0));
    }
}

fn unchanged(mesh: &Mesh, prior: &Mesh, world: &System, checkpoint: &[u8]) {
    assert_eq!(world.checkpoint().unwrap(), checkpoint);
    assert_eq!(mesh.time(), prior.time());
    for id in 0..mesh.node_count() {
        let (a, b) = (mesh.node(id).unwrap(), prior.node(id).unwrap());
        assert_eq!(a.position, b.position);
        assert_eq!(a.velocity, b.velocity);
        assert_eq!(a.load, b.load);
    }
}

#[test]
fn massless_shell_node_rolls_back_both_participants() {
    let (mut mesh, mut world, settings) = scene();
    add_tip(&mut mesh);
    mesh.add_node(Vec3::Z, false).unwrap();
    mesh.set_load(1, Vec3::X).unwrap();
    world.body_mut(0).unwrap().apply_force(Vec3::Y);
    let prior = mesh.clone();
    let checkpoint = world.checkpoint().unwrap();
    assert_eq!(mesh.sphere_contacts(&world, DT, settings).unwrap().len(), 1);
    assert_eq!(mesh.self_contacts(DT, settings).unwrap().len(), 1);
    unchanged(&mesh, &prior, &world, &checkpoint);
    assert_eq!(
        mesh.step_with_spheres(&mut world, DT, settings),
        Err(Error::MasslessNode)
    );
    unchanged(&mesh, &prior, &world, &checkpoint);
    assert_eq!(
        mesh.step_with_spheres_and_self_contact(&mut world, DT, settings),
        Err(Error::MasslessNode)
    );
    unchanged(&mesh, &prior, &world, &checkpoint);
}

#[test]
fn inconsistent_contact_laws_and_clocks_do_not_advance() {
    let (mut mesh, mut world, settings) = scene();
    for smc in [None, Some(Smc::default()), Some(settings.smc)] {
        assert!(world.set_smc(smc));
        if smc == Some(settings.smc) {
            mesh.step(DT).unwrap();
        }
        let prior = mesh.clone();
        let checkpoint = world.checkpoint().unwrap();
        assert!(mesh.sphere_contacts(&world, DT, settings).is_err());
        assert!(mesh.step_with_spheres(&mut world, DT, settings).is_err());
        unchanged(&mesh, &prior, &world, &checkpoint);
    }
}

#[test]
fn sliding_over_a_shared_edge_preserves_both_face_contacts() {
    check_seam(MeshContactMode::Auto);
}

#[test]
fn scalar_shared_edge_preserves_both_face_contacts() {
    check_seam(MeshContactMode::Scalar);
}

fn check_seam(mode: MeshContactMode) {
    let (_, mut world, settings) = scene();
    world.mesh_contact_mode = mode;
    let mut mesh = Mesh::default();
    mesh.set_bending_model(chrono_rs::shell::BendingModel::Chrono);
    let [a, b, c, d] = [
        -Vec3::X - Vec3::Y,
        Vec3::X - Vec3::Y,
        Vec3::Y - Vec3::X,
        Vec3::X + Vec3::Y,
    ]
    .map(|p| mesh.add_node(p, false).unwrap());
    for ids in [[a, b, c], [b, d, c]] {
        mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
            .unwrap();
    }
    let csv = include_str!("shell-seam.csv");
    assert_eq!(csv.lines().count(), 256);
    let mut total = 0;
    let mut unloaded = 0;
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 42);
        assert_eq!(row[0], step as f64);
        let hits = mesh.sphere_contacts(&world, DT, settings).unwrap();
        assert_eq!(hits.len() as f64, row[1], "step {step}");
        let mut forces = [Vec3::ZERO; 2];
        let mut mask = 0u8;
        for hit in &hits {
            assert_eq!(hit.body, 0);
            check_hit(hit, mode);
            assert_eq!(mask & (1 << hit.face), 0);
            mask |= 1 << hit.face;
            forces[hit.face] = hit.force;
            unloaded += usize::from(hit.force == Vec3::ZERO);
        }
        assert_eq!(mask as f64, row[41], "step {step}");
        assert_eq!(
            mesh.step_with_spheres(&mut world, DT, settings).unwrap(),
            hits.len()
        );
        total += hits.len();
        let mut compare = compare_row(&row, step, mode);
        for i in 0..4 {
            let node = mesh.node(i).unwrap();
            compare(node.position, 1e-8);
            compare(node.velocity, 1e-7);
        }
        let body = world.body(0).unwrap();
        compare(body.position, 1e-8);
        compare(body.velocity, 1e-7);
        compare(body.angular_velocity, 2e-7);
        for force in forces {
            compare(force, 1e-5);
        }
    }
    assert_eq!((total, unloaded), (231, 16));
}

#[test]
fn failed_rigid_step_discards_prepared_shell_loads() {
    let (mut mesh, mut world, settings) = scene();
    add_tip(&mut mesh);
    mesh.set_load(1, Vec3::X).unwrap();
    world.body_mut(0).unwrap().apply_force(Vec3::Y);
    let prior = mesh.clone();
    let checkpoint = world.checkpoint().unwrap();
    world.gravity.x = f64::NAN;
    assert_eq!(
        mesh.step_with_spheres_and_self_contact(&mut world, DT, settings),
        Err(Error::Rigid(chrono_rs::physics::Error::InvalidEnvironment))
    );
    world.gravity = Vec3::ZERO;
    unchanged(&mesh, &prior, &world, &checkpoint);
    assert_eq!(
        mesh.step_with_spheres_and_self_contact(&mut world, DT, settings)
            .unwrap(),
        2
    );
    assert!((momentum(&mesh, 0) - Vec3::new(2.125, 0., -4.125) * DT).norm() < 1e-12);
}
