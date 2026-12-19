//! Select mesh contact grouping independently of the force or constraint law.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, HertzMaterial, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};
use MeshContactMode::{Auto, Patch, PerTriangle};

const SWEEP: f64 = 1. / 16.;
const DEPTH: f64 = 1. / 32.;
const MODES: [MeshContactMode; 3] = [Auto, Patch, PerTriangle];
const SOLVERS: [Solver; 3] = [
    Solver::Psor,
    Solver::BarzilaiBorwein,
    Solver::BarzilaiBorweinContact,
];

fn sheet() -> Body {
    let surface =
        TriangleMesh::from_obj("v -4 -4 0\nv 4 -4 0\nv 4 4 0\nv -4 4 0\nf 1 2 3 4").unwrap();
    let mut plate = Body::new(1., Vec3::ZERO).unwrap();
    plate.mesh = Some(CollisionMesh::new(surface).unwrap());
    plate.mesh_sweep_radius = SWEEP;
    plate.fixed = true;
    plate
}

fn sphere(center: Vec3) -> Body {
    let mut ball = Body::new(2., center).unwrap();
    ball.radius = 0.5;
    ball
}

#[test]
fn grouping_on_a_shared_diagonal_tracks_mode_and_active_solver() {
    let center = (0.5 + SWEEP - DEPTH) * Vec3::Z;
    // The physical shapes are clear of the bare sheet by 1/32 m.
    // Each face contributes one independent contact in PerTriangle mode.
    for (probe, patch_count) in [
        (sphere(center), 1),
        (Body::capsule(2., center, 0.25, 0.5).unwrap(), 1),
        (
            Body::cuboid(2., center, Vec3::new(0.5, 0.5, 1.)).unwrap(),
            4,
        ),
        (Body::cylinder(2., center, 0.25, 1.).unwrap(), 4),
    ] {
        for reverse in [false, true] {
            let mut world = System::default();
            assert_eq!(world.mesh_contact_mode, Auto);
            let (plate, body) = if reverse {
                let id = world.add_body(probe.clone());
                (world.add_body(sheet()), id)
            } else {
                (world.add_body(sheet()), world.add_body(probe.clone()))
            };
            for solver in SOLVERS {
                world.joint_solver = solver;
                for nsc in [false, true] {
                    assert!(world.set_nsc(nsc.then(Nsc::default)));
                    for mode in MODES {
                        world.mesh_contact_mode = mode;
                        let triangles = mode == PerTriangle
                            || mode == Auto && nsc && solver == Solver::BarzilaiBorweinContact;
                        let hits = world.contacts().unwrap();
                        assert_eq!(
                            hits.len(),
                            if triangles { 2 } else { patch_count },
                            "{solver:?} {mode:?} nsc={nsc} {probe:?}"
                        );
                        for hit in hits {
                            assert_eq!((hit.a, hit.b), (plate, body));
                            let c = hit.contact;
                            assert!((c.depth + DEPTH).abs() < 1e-7, "{c:?}");
                            assert!((c.normal - Vec3::Z).norm() < 1e-7, "{c:?}");
                            if triangles {
                                assert_eq!(c.effective_radius, 0.1);
                            }
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn hertz_uses_each_selected_radius_and_replays_the_seam_force() {
    let dt = 1. / 1024.;
    for mode in MODES {
        let mut world = System::default();
        // Choosing the coupled solver alone must leave Auto in patch mode.
        world.joint_solver = Solver::BarzilaiBorweinContact;
        world.mesh_contact_mode = mode;
        assert!(world.set_hertz(true));
        let plate = world.add_body(sheet());
        let ball = world.add_body(sphere((0.5 + SWEEP - DEPTH) * Vec3::Z));
        for id in [plate, ball] {
            world.body_mut(id).unwrap().hertz_material = HertzMaterial {
                young: 32768.,
                poisson: 0.,
            };
        }
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        assert_eq!(replay.mesh_contact_mode, mode);
        let (count, radius) = if mode == PerTriangle {
            (2, 0.1)
        } else {
            (1, 0.5)
        };
        // Equal materials and zero Poisson ratio give E* = E/2. Both
        // bodies start at rest, so the full load is elastic.
        let force = count as f64 * (4. / 3.) * 16384. * (radius * DEPTH).sqrt() * DEPTH;
        for system in [&mut world, &mut replay] {
            let hits = system.contacts().unwrap();
            assert_eq!(hits.len(), count);
            for hit in hits {
                assert_eq!(hit.contact.effective_radius, radius);
            }
            system.step(dt).unwrap();
            let load = system.contact_load(ball).unwrap();
            assert!((load.force - force * Vec3::Z).norm() < 1e-10);
            assert_eq!(load.torque, Vec3::ZERO);
            assert_eq!(system.contact_load(plate).unwrap().force, -load.force);
            assert!((system.body(ball).unwrap().velocity.z - dt * force / 2.).abs() < 1e-12);
        }
        assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
    }
}

#[test]
fn tangency_and_nearby_separated_witnesses_are_reserved_for_nsc() {
    let mut world = System::default();
    world.add_body(sheet());
    let ball = world.add_body(sphere((0.5 + SWEEP) * Vec3::Z));
    world.mesh_contact_mode = PerTriangle;
    for solver in SOLVERS {
        world.joint_solver = solver;
        assert!(world.set_nsc(Some(Nsc::default())));
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 2);
        assert!(hits.iter().all(|h| h.contact.depth == 0.));
        world.mesh_contact_mode = Patch;
        assert!(world.contacts().unwrap().is_empty());
        world.mesh_contact_mode = PerTriangle;
        assert!(world.set_nsc(None));
        assert!(world.contacts().unwrap().is_empty());
    }
    // The ball penetrates one face. The other face's closest point lies
    // on the diagonal, just inside Bullet's extra breaking distance.
    world.body_mut(ball).unwrap().position = Vec3::new(9. / 64., -9. / 64., 0.5 + SWEEP - DEPTH);
    assert!(world.set_nsc(Some(Nsc::default())));
    let hits = world.contacts().unwrap();
    assert_eq!(hits.len(), 2);
    assert!(hits.iter().any(|h| h.contact.depth > 0.));
    assert!(world.set_nsc(None));
    for hertz in [false, true] {
        assert!(world.set_hertz(hertz));
        let hits = world.contacts().unwrap();
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].contact.depth, -DEPTH);
    }
    // The approaching ball would generate a damping force at the
    // separated witness if the integrator kept it in the contact set.
    assert!(world.set_hertz(false));
    world.contact_stiffness = 1024.;
    world.contact_damping = 32.;
    world.body_mut(ball).unwrap().velocity = -Vec3::Z;
    world.step(0.001).unwrap();
    assert_eq!(world.contact_load(ball).unwrap().force, 64. * Vec3::Z);
}

#[test]
fn grouping_does_not_change_mesh_pairs_or_primitive_pairs() {
    let mut world = System::default();
    world.add_body(sheet());
    let face =
        TriangleMesh::from_obj("v 0 0 0\nv -0.25 0.25 0.5\nv 0.25 0.25 0.5\nf 1 2 3").unwrap();
    let mut tip = Body::new(2., DEPTH * Vec3::Z).unwrap();
    tip.mesh = Some(CollisionMesh::new(face).unwrap());
    world.add_body(tip);
    world.add_body(sphere(12. * Vec3::X));
    world.add_body(sphere(12.75 * Vec3::X));
    let contacts = |world: &mut System| {
        world
            .contacts()
            .unwrap()
            .iter()
            .map(|hit| (hit.a, hit.b, hit.contact))
            .collect::<Vec<_>>()
    };
    for nsc in [false, true] {
        world.joint_solver = Solver::BarzilaiBorweinContact;
        assert!(world.set_nsc(nsc.then(Nsc::default)));
        world.mesh_contact_mode = Auto;
        let original = contacts(&mut world);
        assert!(original.iter().any(|&(a, b, _)| a < 2 && b < 2));
        assert!(original.iter().any(|&(a, b, _)| a >= 2 && b >= 2));
        for mode in [Patch, PerTriangle] {
            world.mesh_contact_mode = mode;
            assert_eq!(contacts(&mut world), original);
        }
    }
}
