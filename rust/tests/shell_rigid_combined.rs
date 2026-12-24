//! Simultaneous rigid mesh and sphere contact against a deformable shell.
use chrono_rs::{
    geometry::CollisionMesh,
    math::Vec3,
    physics::{Body, Smc, SmcMaterial, SmcModel, System},
    shell::{Error, Mesh, SelfContact},
    shell_material::Material,
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;
const D: f64 = 1. / 32.;
const INERTIA: f64 = 0.025;
const VELOCITY: Vec3 = Vec3::new(0.25, 0., -0.125);

fn panel(offset: Vec3) -> Mesh {
    let mut mesh = Mesh::default();
    let ids = [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y]
        .map(|p| mesh.add_node(p + offset, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
    mesh
}

fn scene(with_mesh: bool) -> (System, SelfContact) {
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
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_smc(Some(settings.smc)));
    let body = |position| {
        let mut b = Body::new(1., position).unwrap();
        b.inertia = Vec3::new(INERTIA, INERTIA, INERTIA);
        b.velocity = VELOCITY;
        b.material.friction = Some(settings.friction);
        b.smc_material = settings.coefficients;
        b
    };
    if with_mesh {
        let mut rigid = body(Vec3::new(-0.5, -0.375, 0.25 + D));
        let tip = vec![
            Vec3::new(0.125, 0.125, -0.25),
            Vec3::new(-0.125, 0.125, 0.25),
            Vec3::new(0.125, -0.125, 0.25),
        ];
        rigid.mesh =
            Some(CollisionMesh::new(TriangleMesh::new(tip, vec![[0, 1, 2]]).unwrap()).unwrap());
        rigid.mesh_sweep_radius = D;
        world.add_body(rigid);
    }
    let mut ball = body(Vec3::new(0.375, -0.25, 0.25));
    ball.radius = 0.25;
    world.add_body(ball);
    (world, settings)
}

fn momentum(mesh: &Mesh) -> Vec3 {
    (0..mesh.node_count()).fold(Vec3::ZERO, |p, i| {
        let n = mesh.node(i).unwrap();
        p + n.velocity * n.mass
    })
}

fn same(a: &Mesh, b: &Mesh) {
    assert_eq!(a.time(), b.time());
    assert_eq!(a.node_count(), b.node_count());
    for i in 0..a.node_count() {
        let (p, q) = (a.node(i).unwrap(), b.node(i).unwrap());
        assert_eq!(p.position, q.position);
        assert_eq!(p.velocity, q.velocity);
        assert_eq!(p.load, q.load);
    }
}

fn replay(grouped: bool, scalar: bool) {
    let (mut world, settings) = scene(true);
    if scalar {
        world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Scalar;
    }
    let tolerance = |geometric| if scalar { 1e-11 } else { geometric };
    // Use a nonzero shell index for the panel receiving both reactions.
    let mut panels = [panel(Vec3::X * 4.), panel(Vec3::ZERO)];
    let csv = include_str!("shell-rigid-combined.csv");
    assert_eq!(csv.lines().count(), 256);
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 53);
        assert_eq!(row[0], step as f64);
        let before = momentum(&panels[1]);
        let rates = [0, 1].map(|i| {
            let b = world.body(i).unwrap();
            (b.velocity, b.angular_velocity)
        });
        let rigid = panels[1].rigid_mesh_contacts(&world, DT, settings).unwrap();
        let spheres = panels[1].sphere_contacts(&world, DT, settings).unwrap();
        assert!(rigid.len() <= 1 && spheres.len() <= 1);
        let mask = u8::from(!rigid.is_empty()) | (u8::from(!spheres.is_empty()) << 1);
        assert_eq!(mask as f64, row[52], "step {step}");
        let mut forces = [Vec3::ZERO; 2];
        let mut torques = [Vec3::ZERO; 2];
        if let Some(h) = rigid.first() {
            assert_eq!((h.body, h.contact.faces), (0, [0, 0]));
            forces[0] = h.contact.force;
            torques[0] = (h.contact.point_b - world.body(0).unwrap().position).cross(forces[0]);
        }
        if let Some(h) = spheres.first() {
            assert_eq!((h.body, h.face), (1, 0));
            forces[1] = h.force;
            torques[1] = (h.point_b - world.body(1).unwrap().position).cross(forces[1]);
        }
        if step == 0 {
            assert_eq!(forces, [Vec3::new(-1.125, 0., 4.125); 2]);
            assert_eq!(torques[0], Vec3::new(0.515625, -0.19921875, 0.140625));
            assert_eq!(torques[1], Vec3::Y * 0.28125);
        }
        let count = if grouped {
            Mesh::step_group_with_rigid_bodies(
                &mut panels,
                &mut world,
                DT,
                &[settings; 2],
                &[false; 2],
            )
        } else {
            panels[1].step_with_rigid_bodies(&mut world, DT, settings, false)
        }
        .unwrap();
        assert_eq!(count, rigid.len() + spheres.len());
        assert_eq!(count as f64, row[1], "step {step}");
        assert_eq!(world.time(), (step + 1) as f64 * DT);
        assert_eq!(panels[1].time(), world.time());
        assert!((momentum(&panels[1]) - before + (forces[0] + forces[1]) * DT).norm() < 1e-12);
        if grouped {
            assert_eq!(panels[0].time(), world.time());
            assert!(momentum(&panels[0]).norm() < 1e-12);
        }
        let compare = |column: usize, v: Vec3, geometric: f64| {
            for (i, actual) in [v.x, v.y, v.z].into_iter().enumerate() {
                let expected = row[column + i];
                assert!(
                    (actual - expected).abs() <= tolerance(geometric),
                    "step {step}, field {}, {actual} vs {expected}",
                    column + i
                );
            }
        };
        for i in 0..3 {
            let node = panels[1].node(i).unwrap();
            compare(2 + 6 * i, node.position, 1e-8);
            compare(5 + 6 * i, node.velocity, 1e-7);
        }
        for i in 0..2 {
            let b = world.body(i).unwrap();
            let (v, w) = rates[i];
            assert!((b.velocity - v - forces[i] * DT).norm() < 1e-12);
            assert!(((b.angular_velocity - w) * INERTIA - torques[i] * DT).norm() < 1e-12);
            let offset = 20 + 16 * i;
            compare(offset, b.position, 1e-8);
            compare(offset + 3, b.velocity, 1e-7);
            compare(offset + 6, b.angular_velocity, 2e-7);
            let q = b.orientation;
            for (j, x) in [q.w, q.x, q.y, q.z].into_iter().enumerate() {
                assert!(
                    (x - row[offset + 9 + j]).abs() <= tolerance(2e-8),
                    "step {step}, body {i}, quaternion {j}"
                );
            }
            compare(offset + 13, forces[i], 1e-5);
        }
    }
}

#[test]
fn combined_reactions_match_chrono_for_single_and_group_steps() {
    replay(false, false);
    replay(true, false);
}

#[test]
fn scalar_combined_reactions_match_chrono_for_single_and_group_steps() {
    replay(false, true);
    replay(true, true);
}

#[test]
fn sphere_only_world_matches_the_sphere_step_exactly() {
    let (mut world, s) = scene(false);
    let mut reference = world.clone();
    let mut shell = panel(Vec3::ZERO);
    let mut other = shell.clone();
    for _ in 0..32 {
        let count = other.step_with_spheres(&mut reference, DT, s).unwrap();
        assert_eq!(
            shell
                .step_with_rigid_bodies(&mut world, DT, s, false)
                .unwrap(),
            count
        );
        same(&shell, &other);
        assert_eq!(world.checkpoint().unwrap(), reference.checkpoint().unwrap());
    }
}

#[test]
fn existing_sphere_step_ignores_mesh_even_when_both_are_present() {
    let (mut world, s) = scene(true);
    let mut shell = panel(Vec3::ZERO);
    assert_eq!(shell.step_with_spheres(&mut world, DT, s).unwrap(), 1);
    assert_eq!(world.body(0).unwrap().velocity, VELOCITY);
    assert_eq!(
        world.body(1).unwrap().velocity,
        VELOCITY + Vec3::new(-1.125, 0., 4.125) * DT
    );
}

#[test]
fn failure_on_last_shell_rolls_back_both_rigid_contacts() {
    let (mut world, s) = scene(true);
    let mut panels = [panel(Vec3::ZERO), panel(Vec3::X * 4.)];
    panels[0].set_load(0, Vec3::Y).unwrap();
    panels[1].add_node(Vec3::Z, false).unwrap();
    world.body_mut(0).unwrap().apply_torque(Vec3::X);
    let checkpoint = world.checkpoint().unwrap();
    let before = panels.clone();
    assert_eq!(
        Mesh::step_group_with_rigid_bodies(&mut panels, &mut world, DT, &[s; 2], &[false; 2]),
        Err(Error::MasslessNode)
    );
    for (mesh, old) in panels.iter().zip(&before) {
        same(mesh, old);
    }
    assert_eq!(world.checkpoint().unwrap(), checkpoint);
}

#[test]
fn self_cross_and_both_rigid_loads_share_one_step() {
    let (mut world, settings) = scene(true);
    let mut panels = [panel(Vec3::ZERO), Mesh::default()];
    // Two stationary tips touch opposite ends of the base without touching
    // either rigid body. One belongs to the base mesh, one to a second mesh.
    for (mesh, y) in panels.iter_mut().zip([0.25, -0.625]) {
        let tip = Vec3::new(0., y, D);
        let ids = [
            tip,
            tip + Vec3::new(0.125, 0., 0.5),
            tip + Vec3::new(0., 0.125, 0.5),
        ]
        .map(|p| mesh.add_node(p, false).unwrap());
        mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
            .unwrap();
    }
    let flags = [true, false];
    let shell_hits = Mesh::group_contacts(&panels, DT, &[settings; 2], &flags).unwrap();
    assert_eq!(shell_hits.len(), 2);
    let count =
        Mesh::step_group_with_rigid_bodies(&mut panels, &mut world, DT, &[settings; 2], &flags)
            .unwrap();
    assert_eq!(count, 4);
    let impulse = |mesh: &Mesh, start: usize| {
        (start..start + 3).fold(Vec3::ZERO, |sum, i| {
            let n = mesh.node(i).unwrap();
            sum + n.velocity * n.mass
        })
    };
    let tip_load = Vec3::Z * 4.;
    let rigid_load = Vec3::new(-1.125, 0., 4.125);
    assert!((impulse(&panels[0], 3) - tip_load * DT).norm() < 1e-12);
    assert!((impulse(&panels[1], 0) - tip_load * DT).norm() < 1e-12);
    assert!((impulse(&panels[0], 0) + (tip_load + rigid_load) * (2. * DT)).norm() < 1e-12);
}
