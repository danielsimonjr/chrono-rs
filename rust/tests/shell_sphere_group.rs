//! Two independent shell meshes coupled to one rigid sphere.
use chrono_rs::{
    math::Vec3,
    physics::{Body, MeshContactMode, Smc, SmcMaterial, SmcModel, System},
    shell::{Error, Mesh, SelfContact},
    shell_material::Material,
};

const DT: f64 = 1. / 1024.;
const D: f64 = 1. / 32.;
const INERTIA: f64 = 0.025;
const BASE: [Vec3; 3] = [Vec3::new(-1., -1., 0.), Vec3::new(1., -1., 0.), Vec3::Y];
const UPPER: [Vec3; 3] = [
    Vec3::new(-1., -1., 0.5),
    Vec3::new(0., 1., 0.5),
    Vec3::new(1., -1., 0.5),
];
const TIP: [Vec3; 3] = [
    Vec3::new(-0.375, -0.25, D),
    Vec3::new(-0.625, -0.25, D + 0.5),
    Vec3::new(-0.375, -0.5, D + 0.5),
];

fn panel(mesh: &mut Mesh, points: [Vec3; 3]) {
    let ids = points.map(|p| mesh.add_node(p, false).unwrap());
    mesh.add_triangle(ids, Material::isotropic(1000., 0.).unwrap(), 60., 0.1)
        .unwrap();
}

fn scene(second: [Vec3; 3]) -> ([Mesh; 2], System, [SelfContact; 2]) {
    let surface = SelfContact {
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
    let meshes = [BASE, second].map(|points| {
        let mut mesh = Mesh::default();
        panel(&mut mesh, points);
        mesh
    });
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_smc(Some(surface.smc)));
    let mut ball = Body::new(1., Vec3::Z * 0.25).unwrap();
    ball.radius = 0.25;
    ball.inertia = Vec3::new(INERTIA, INERTIA, INERTIA);
    ball.velocity = Vec3::new(0.25, 0., -0.125);
    ball.material.friction = Some(surface.friction);
    ball.smc_material = surface.coefficients;
    world.add_body(ball);
    (meshes, world, [surface; 2])
}

fn momentum(mesh: &Mesh) -> Vec3 {
    (0..mesh.node_count()).fold(Vec3::ZERO, |p, i| {
        let node = mesh.node(i).unwrap();
        p + node.velocity * node.mass
    })
}

fn replay(csv: &str, mixed: bool, mode: MeshContactMode) {
    let (mut meshes, mut world, settings) = scene(if mixed { TIP } else { UPPER });
    world.mesh_contact_mode = mode;
    let scalar = mode == MeshContactMode::Scalar;
    for mesh in &mut meshes {
        mesh.set_scalar_contacts(scalar);
    }
    let flags = [false; 2];
    assert_eq!(csv.lines().count(), 256);
    for (step, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 54);
        assert_eq!(row[0], step as f64);
        let before = meshes.each_ref().map(momentum);
        let ball = world.body(0).unwrap();
        let (velocity, spin) = (ball.velocity, ball.angular_velocity);
        let mut reactions = [Vec3::ZERO; 2];
        let mut torque = Vec3::ZERO;
        let mut mask = 0u8;
        for (i, mesh) in meshes.iter().enumerate() {
            let hits = mesh.sphere_contacts(&world, DT, settings[i]).unwrap();
            assert!(hits.len() <= 1 && (!mixed || i == 0 || hits.is_empty()));
            for hit in hits {
                assert_eq!((hit.face, hit.body), (0, 0));
                assert_eq!(hit.effective_radius, 0.1);
                mask |= 1 << i;
                reactions[i] = hit.force;
                torque += (hit.point_b - ball.position).cross(hit.force);
            }
        }
        let cross = Mesh::group_contacts(&meshes, DT, &settings, &flags).unwrap();
        assert!(cross.len() <= usize::from(mixed));
        let mut tip_force = Vec3::ZERO;
        if let Some(hit) = cross.first() {
            assert_eq!(hit.meshes, [0, 1]);
            assert_eq!(hit.contact.faces, [0, 0]);
            mask |= 2;
            tip_force = hit.contact.force;
        }
        assert_eq!(mask as f64, row[53], "step {step}");
        if step == 0 {
            assert_eq!(reactions[0], Vec3::new(-1.125, 0., 4.125));
            if mixed {
                assert_eq!(tip_force, Vec3::Z * 4.);
            } else {
                // The upper sphere witness is separating at 0.125 m/s.
                assert_eq!(reactions[1], Vec3::new(-1.125, 0., -3.875));
            }
        }
        let count =
            Mesh::step_group_with_spheres(&mut meshes, &mut world, DT, &settings, &flags).unwrap();
        assert_eq!(count as f64, row[1], "step {step}");
        assert_eq!(count, mask.count_ones() as usize);
        assert_eq!(world.time(), (step + 1) as f64 * DT);
        let ball = world.body(0).unwrap();
        let force = reactions[0] + reactions[1];
        assert!((ball.velocity - velocity - force * DT).norm() < 1e-12);
        assert!(((ball.angular_velocity - spin) * INERTIA - torque * DT).norm() < 1e-12);
        let mut column = 2;
        let mut compare = |v: Vec3, geometric: f64| {
            let tol = if scalar { 1e-11 } else { geometric };
            for x in [v.x, v.y, v.z] {
                assert!(
                    (x - row[column]).abs() <= tol,
                    "step {step}, column {column}, {x} vs {}",
                    row[column]
                );
                column += 1;
            }
        };
        for (i, mesh) in meshes.iter().enumerate() {
            assert_eq!(mesh.time(), world.time());
            let net = [-tip_force, tip_force][i] - reactions[i];
            assert!((momentum(mesh) - before[i] - net * DT).norm() < 1e-12);
            for j in 0..3 {
                let n = mesh.node(j).unwrap();
                compare(n.position, 1e-8);
                compare(n.velocity, 1e-7);
            }
        }
        compare(ball.position, 1e-8);
        compare(ball.velocity, 1e-7);
        compare(ball.angular_velocity, 1e-7);
        compare(reactions[0], 1e-5);
        if mixed {
            compare(tip_force, 1e-5);
        } else {
            compare(reactions[1], 1.5e-5);
        }
    }
}

#[test]
fn opposing_shells_act_on_the_same_sphere_in_one_step() {
    replay(
        include_str!("shell-sphere-group.csv"),
        false,
        MeshContactMode::Auto,
    );
}

#[test]
fn splitting_the_tip_into_a_separate_mesh_preserves_the_mixed_trajectory() {
    replay(include_str!("shell-mixed.csv"), true, MeshContactMode::Auto);
}

#[test]
fn scalar_opposing_shells_match_chrono() {
    replay(
        include_str!("shell-sphere-group.csv"),
        false,
        MeshContactMode::Scalar,
    );
}

#[test]
fn scalar_split_tip_and_sphere_match_chrono() {
    replay(
        include_str!("shell-mixed.csv"),
        true,
        MeshContactMode::Scalar,
    );
}

#[test]
fn masks_can_exclude_either_pair_independently() {
    for block_tip in [true, false] {
        let (mut meshes, mut world, settings) = scene(TIP);
        meshes[0]
            .set_collision_filter(1, if block_tip { 1 << 15 } else { u16::MAX })
            .unwrap();
        meshes[1].set_collision_filter(2, u16::MAX).unwrap();
        let body = world.body_mut(0).unwrap();
        body.family = 15;
        body.mask = if block_tip { u16::MAX } else { 0xfffd };
        let velocity = body.velocity;
        assert_eq!(
            Mesh::step_group_with_spheres(&mut meshes, &mut world, DT, &settings, &[false; 2])
                .unwrap(),
            1
        );
        let tip = if block_tip { Vec3::ZERO } else { Vec3::Z * 4. };
        let ball = if block_tip {
            Vec3::new(-1.125, 0., 4.125)
        } else {
            Vec3::ZERO
        };
        assert!((momentum(&meshes[0]) + (tip + ball) * DT).norm() < 1e-12);
        assert!((momentum(&meshes[1]) - tip * DT).norm() < 1e-12);
        assert!((world.body(0).unwrap().velocity - velocity - ball * DT).norm() < 1e-12);
    }
}

#[test]
fn self_contact_flag_is_independent_of_rigid_contact() {
    for enabled in [false, true] {
        let (mut meshes, mut world, settings) = scene(UPPER);
        panel(&mut meshes[0], TIP);
        let count = Mesh::step_group_with_spheres(
            &mut meshes[..1],
            &mut world,
            DT,
            &settings[..1],
            &[enabled],
        )
        .unwrap();
        assert_eq!(count, 1 + usize::from(enabled));
    }
}

#[test]
fn last_mesh_failure_leaves_previous_shell_and_rigid_state_untouched() {
    let (mut meshes, mut world, settings) = scene(UPPER);
    meshes[0].set_load(0, Vec3::X).unwrap();
    meshes[1].add_node(Vec3::Z, false).unwrap();
    world.body_mut(0).unwrap().apply_force(Vec3::Y);
    let before = meshes.clone();
    let rigid = world.checkpoint().unwrap();
    assert_eq!(
        Mesh::step_group_with_spheres(&mut meshes, &mut world, DT, &settings, &[false; 2]),
        Err(Error::MasslessNode)
    );
    assert_eq!(world.checkpoint().unwrap(), rigid);
    for (mesh, old) in meshes.iter().zip(&before) {
        assert_eq!(mesh.time(), old.time());
        for i in 0..mesh.node_count() {
            let (a, b) = (mesh.node(i).unwrap(), old.node(i).unwrap());
            assert_eq!(a.position, b.position);
            assert_eq!(a.velocity, b.velocity);
            assert_eq!(a.load, b.load);
        }
    }
}
